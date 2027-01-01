#!/usr/bin/env bash
#
# The tests for one ticket: if code changed, builds and runs the complete test
# suite and all goldens; otherwise only checks the documentation.
#
#   scripts/test-affected.sh
#   scripts/test-affected.sh --list    only print what would run
#
# The diff is everything since the merge base with origin/main, uncommitted and
# untracked files included.

set -euo pipefail

SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(git rev-parse --show-toplevel)"
JOBS="${JOBS:-5}"

listOnly=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --list) listOnly=true; shift ;;
        *) echo "usage: $(basename "$0") [--list]" >&2; exit 2 ;;
    esac
done

cd "$ROOT"
base="$(git merge-base origin/main HEAD)"
changedFiles="$( { git diff --name-only "$base"; git ls-files --others --exclude-standard; } | sort -u)"

codeChanged=false
while IFS= read -r file; do
    case "$file" in
        src/*|tests/*|CMakeLists.txt) codeChanged=true ;;
    esac
done <<<"$changedFiles"

if ! $codeChanged; then
    echo "test-affected: no code changed since ${base:0:9}; checking the documentation only."
    $listOnly || "$SCRIPTS/check-docs.sh"
    exit 0
fi

echo "test-affected: code changed since ${base:0:9}; running all tests and the full golden tier."
$listOnly && exit 0

"$SCRIPTS/worktree-build.sh"

failed=0
ctest --test-dir build/tests -j"$JOBS" --output-on-failure || failed=1
TIER=full ./scripts/refactor-check.sh || failed=1

if [[ $failed -eq 0 ]]; then
    echo "test-affected: PASSED"
else
    echo "test-affected: FAILED (see above)"
fi
exit $failed
