#!/usr/bin/env bash
#
# Starts /build for one ticket as a background session.
#
#   scripts/build-ticket.sh OPE-297
#   MAXIMUM_BUILDS=3 scripts/build-ticket.sh OPE-297
#
# The session runs in auto mode with .claude/build-settings.json, whose hook
# blocks pushing, pull requests, commits on main and closing tickets.

set -euo pipefail

ticket="${1:-}"
if [[ $# -ne 1 || ! "$ticket" =~ ^[Oo][Pp][Ee]-[0-9]+$ ]]; then
    echo "usage: $(basename "$0") OPE-<number>" >&2
    exit 2
fi
ticket="${ticket^^}"
sessionName="build-${ticket,,}"
MAXIMUM_BUILDS="${MAXIMUM_BUILDS:-2}"

# Sessions start in the main checkout; /build moves into its own worktree.
MAIN_CHECKOUT="$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")"
cd "$MAIN_CHECKOUT"
if [[ ! -f .claude/build-settings.json || ! -f .claude/skills/build/SKILL.md ]]; then
    echo "The main checkout has no /build skill. Update it to a commit that has it." >&2
    exit 1
fi

working="$(claude agents --json | python3 -c '
import json, sys
for session in json.load(sys.stdin):
    name = session.get("name", "")
    if name.startswith("build-ope-") and session.get("state") == "working":
        print(name)')"

if grep -qx "$sessionName" <<<"$working"; then
    echo "$ticket is already being built." >&2
    exit 1
fi
if [[ "$(grep -c . <<<"$working" || true)" -ge "$MAXIMUM_BUILDS" ]]; then
    echo "$MAXIMUM_BUILDS builds are already running:" $working >&2
    echo "$ticket stays in Ready to build; start it again when one has finished." >&2
    exit 1
fi

claude --bg --name "$sessionName" --permission-mode auto \
    --settings "$MAIN_CHECKOUT/.claude/build-settings.json" "/build $ticket"
