#!/usr/bin/env bash
#
# The test subset for one ticket: builds, then runs the fast tests, the slow
# tests the change can affect, and the goldens: all of them if library code
# changed, otherwise the fast tier.
#
#   scripts/test-affected.sh                     choose slow tests from the diff
#   scripts/test-affected.sh --also '<regex>'    add slow tests (ctest -R syntax)
#   scripts/test-affected.sh --list              only print what would run
#
# The diff is everything since the merge base with origin/main, uncommitted and
# untracked files included. The two longest tests (about 9 and 3 minutes) run
# only when --also names them; scripts/integrate.sh always runs them.

set -euo pipefail

SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(git rev-parse --show-toplevel)"
JOBS="${JOBS:-5}"
LONGEST_TESTS='StepRingNarrowerThanTessellationCell|SettlesAtMinimumSize'

also=""
listOnly=false
while [[ $# -gt 0 ]]; do
    case "$1" in
        --also) also="${2:?--also needs a regular expression}"; shift 2 ;;
        --list) listOnly=true; shift ;;
        *) echo "usage: $(basename "$0") [--also <regex>] [--list]" >&2; exit 2 ;;
    esac
done

cd "$ROOT"
base="$(git merge-base origin/main HEAD)"
changedFiles="$( { git diff --name-only "$base"; git ls-files --others --exclude-standard; } | sort -u)"

run2D=false
run3D=false
codeChanged=false
changedSuites=""
while IFS= read -r file; do
    case "$file" in
        src/Meshing/Core/2D/*|src/Topology2D/*|src/Geometry/2D/*|src/Readers/*2D*)
            run2D=true ;;
        src/Meshing/Core/3D/*|src/Geometry/3D/*|src/Topology/*|src/Readers/*)
            run3D=true ;;
        src/Examples/Shapes/*)
            run3D=true ;; # linked into the tests
        src/Examples/*)
            codeChanged=true ;; # the goldens run the examples
        src/*|CMakeLists.txt)
            run2D=true; run3D=true ;;
        tests/*.cpp)
            codeChanged=true
            if [[ -f "$file" ]]; then
                suites="$(sed -nE 's/^TEST(_[FP])?\(([A-Za-z0-9_]+),.*/\2/p' "$file" | sort -u)"
                changedSuites+="${suites:+$suites$'\n'}"
            fi ;;
        tests/*)
            codeChanged=true ;;
    esac
done <<<"$changedFiles"

if ! $run2D && ! $run3D && ! $codeChanged && [[ -z "$also" ]]; then
    echo "test-affected: no code changed since ${base:0:9}; checking the documentation only."
    $listOnly || "$SCRIPTS/check-docs.sh"
    exit 0
fi

# Every slow 2D test is a ShewchukRefiner2D test; every other slow test is 3D.
slowTests=()
$run2D && slowTests+=('^ShewchukRefiner2D')
$run3D && slowTests+=('^(RCDT|VolumeMesher3D|SizingFieldBuilder3D|Sliver|SurfaceMesher3D)')
while IFS= read -r suite; do
    [[ -n "$suite" ]] && slowTests+=("^$suite\\.")
done <<<"$changedSuites"

echo "test-affected: changes since ${base:0:9}"
echo "  fast tests:   all"
echo "  slow tests:   ${slowTests[*]:-none} (without the two longest)"
echo "  named tests:  ${also:-none}"
goldenTier=fast
if $run2D || $run3D; then goldenTier=full; fi
echo "  goldens:      $goldenTier tier"
$listOnly && exit 0

"$SCRIPTS/worktree-build.sh"

failed=0
ctest --test-dir build/tests -j"$JOBS" -LE slow --output-on-failure || failed=1
if [[ ${#slowTests[@]} -gt 0 ]]; then
    pattern="$(IFS='|'; echo "${slowTests[*]}")"
    ctest --test-dir build/tests -j"$JOBS" -L slow -R "$pattern" -E "$LONGEST_TESTS" --output-on-failure || failed=1
fi
if [[ -n "$also" ]]; then
    # A name that matches nothing is a mistake in the spec, not a pass.
    ctest --test-dir build/tests -j"$JOBS" -R "$also" --no-tests=error --output-on-failure || failed=1
fi
TIER="$goldenTier" ./scripts/refactor-check.sh || failed=1

if [[ $failed -eq 0 ]]; then
    echo "test-affected: PASSED"
else
    echo "test-affected: FAILED (see above)"
fi
exit $failed
