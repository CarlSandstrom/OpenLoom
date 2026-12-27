#!/usr/bin/env bash
#
# Merges finished ticket branches onto origin/main in a throwaway checkout and
# runs the complete test suite and all goldens on the result. When something
# fails, bisects over the merges to name the branch that broke it, drops that
# branch and tries again with the rest. Changes no branch and pushes nothing.
#
#   scripts/integrate.sh ope-297 ope-291
#   TIER=fast scripts/integrate.sh ope-297    fast tests and goldens only
#   BASE=<commit> scripts/integrate.sh ...    integrate onto another commit
#
# The last lines summarize, one line per branch:
#   PASSED ope-297 <commit>
#   CONFLICT-MAIN ope-1 <files>       conflicts with the base itself
#   CONFLICT-BRANCH ope-1 <files>     conflicts with a branch merged before it
#   BROKEN-ALONE ope-2 <tests>        fails on the base without the others
#   BROKEN-COMBINED ope-2 <tests>     fails only with the branches before it
#   UNRESOLVED <tests>                a failure that did not repeat when bisected
#   BASE-FAILS <tests>                fails on the base too; blamed on no branch
#
# Exit status: 0 if every branch passed and the base is clean, 1 otherwise.

set -euo pipefail

SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMMON_GIT_DIRECTORY="$(git rev-parse --path-format=absolute --git-common-dir)"
WORKTREE="$(dirname "$COMMON_GIT_DIRECTORY")/.claude/worktrees/integration"
TIER="${TIER:-full}"
BUILD_FAILURE="(build)"
GOLDEN_PREFIX="golden:" # followed by the model, or by "checks" for the script's own checks
export JOBS="${JOBS:-5}"

if [[ $# -eq 0 ]]; then
    echo "usage: $(basename "$0") <branch>...   (TIER=fast|full, BASE=<commit>)" >&2
    exit 2
fi

exec 9>"$COMMON_GIT_DIRECTORY/openloom-integrate.lock"
if ! flock -n 9; then
    echo "Another integration is running." >&2
    exit 2
fi

if [[ -z "${BASE:-}" ]]; then
    git fetch --quiet origin main
    BASE=origin/main
fi
baseCommit="$(git rev-parse --verify "$BASE^{commit}")"
# Fixed here, so that a commit added during the run is not reported as tested.
declare -A testedCommit
for branch in "$@"; do
    testedCommit[$branch]="$(git rev-parse --verify --quiet "$branch^{commit}")" || { echo "No branch $branch." >&2; exit 2; }
done

if [[ ! -d "$WORKTREE" ]]; then
    git worktree add --quiet --detach "$WORKTREE" "$baseCommit"
fi
cd "$WORKTREE"

checkoutCommit()
{
    git checkout --quiet --force --detach "$1"
    git clean --quiet -fd # ignored files, build/ among them, stay
}

# Prints the failing items, one per line: test names, or the markers above.
# With arguments, runs only those items; otherwise the whole suite.
failingItems()
{
    local log="$WORKTREE/build/integrate.log"
    mkdir -p "$WORKTREE/build"
    if ! "$SCRIPTS/worktree-build.sh" >"$log" 2>&1; then
        tail -30 "$log" >&2
        echo "$BUILD_FAILURE"
        return
    fi

    local selection=() names=() runTests=true runGoldens=true item
    if [[ $# -gt 0 ]]; then
        runTests=false
        runGoldens=false
        for item in "$@"; do
            case "$item" in
                "$BUILD_FAILURE") ;; # it built, so it passes
                "$GOLDEN_PREFIX"*) runGoldens=true ;;
                *) runTests=true; names+=("${item//./\\.}") ;;
            esac
        done
        selection=(-R "^($(IFS='|'; echo "${names[*]}"))\$")
    elif [[ "$TIER" != full ]]; then
        selection=(-LE slow)
    fi

    if $runTests; then
        # ctest leaves the previous run's list in place when nothing fails.
        local failedList="$WORKTREE/build/tests/Testing/Temporary/LastTestsFailed.log"
        rm -f "$failedList"
        if ! ctest --test-dir build/tests -j"$JOBS" "${selection[@]}" --output-on-failure >"$log" 2>&1; then
            tail -60 "$log" >&2
            if [[ -s "$failedList" ]]; then
                sed 's/^[0-9]*://' "$failedList"
            else
                echo "$BUILD_FAILURE" # the test program itself did not run
            fi
        fi
    fi
    if $runGoldens && ! TIER="$TIER" ./scripts/refactor-check.sh >"$log" 2>&1; then
        tail -60 "$log" >&2
        local models
        models="$(sed -nE \
            -e 's/^(CHANGED|NO GOLDEN|ORPHANED GOLDEN): ([^/]+)\/.*/\2/p' \
            -e 's/^(FAILED TO RUN|NO OUTPUT): ([A-Za-z0-9_]+).*/\2/p' "$log" | sort -u)"
        for item in ${models:-checks}; do
            # When re-running given items, other models are not of interest.
            if [[ $# -eq 0 || " $* " == *" $GOLDEN_PREFIX$item "* ]]; then
                echo "$GOLDEN_PREFIX$item"
            fi
        done
    fi
}

mergeBranch()
{
    git merge --quiet --no-ff --no-edit -m "Integrate $1" "${testedCommit[$1]}" >/dev/null 2>&1
}

# Leaves what failed in failuresAtCommit.
failsAt()
{
    local commit="$1"
    shift
    checkoutCommit "$commit"
    mapfile -t failuresAtCommit < <(failingItems "$@")
    [[ ${#failuresAtCommit[@]} -gt 0 ]]
}

isBaseFailure()
{
    local baseItem
    for baseItem in "${baseFailures[@]}"; do
        [[ "$1" == "$baseItem" ]] && return 0
    done
    return 1
}

joined()
{
    tr '\n' ' ' <<<"$*" | sed 's/ *$//'
}

remaining=("$@")
summary=()
status=0
baseFailures=()

while [[ ${#remaining[@]} -gt 0 ]]; do
    # Merge what is left; heads[i] is the result after the i-th merge.
    checkoutCommit "$baseCommit"
    merged=()
    heads=()
    for branch in "${remaining[@]}"; do
        if mergeBranch "$branch"; then
            merged+=("$branch")
            heads+=("$(git rev-parse HEAD)")
            continue
        fi
        conflicts="$(git diff --name-only --diff-filter=U)"
        git merge --abort || checkoutCommit "$(git rev-parse HEAD)"
        kind=CONFLICT-BRANCH
        git merge-tree --write-tree "$baseCommit" "${testedCommit[$branch]}" >/dev/null 2>&1 || kind=CONFLICT-MAIN
        summary+=("$kind $branch $(joined "$conflicts")")
        status=1
    done
    remaining=("${merged[@]}")
    [[ ${#remaining[@]} -gt 0 ]] || break

    echo "== Testing ${remaining[*]} on ${baseCommit:0:9} (tier $TIER)"
    mapfile -t failures < <(failingItems)
    newFailures=()
    for item in "${failures[@]}"; do
        isBaseFailure "$item" || newFailures+=("$item")
    done

    if [[ ${#newFailures[@]} -gt 0 ]]; then
        echo "== Failing: ${newFailures[*]}"
        checkoutCommit "$baseCommit"
        mapfile -t failingOnBase < <(failingItems "${newFailures[@]}")
        if [[ ${#failingOnBase[@]} -gt 0 ]]; then
            echo "== Fails without any ticket: ${failingOnBase[*]}"
            baseFailures+=("${failingOnBase[@]}")
            status=1
            # Nothing can be tested on a base that does not build.
            isBaseFailure "$BUILD_FAILURE" && break
            candidates=("${newFailures[@]}")
            newFailures=()
            for item in "${candidates[@]}"; do
                isBaseFailure "$item" || newFailures+=("$item")
            done
        fi
    fi

    if [[ ${#newFailures[@]} -eq 0 ]]; then
        for branch in "${merged[@]}"; do
            summary+=("PASSED $branch ${testedCommit[$branch]:0:9}")
        done
        break
    fi

    # The base passes these and the last merge does not: find the first that fails.
    low=0
    high=$((${#heads[@]} - 1))
    if ! failsAt "${heads[high]}" "${newFailures[@]}"; then
        summary+=("UNRESOLVED ${newFailures[*]}")
        status=1
        break
    fi
    offenderFailures=("${failuresAtCommit[@]}")
    while [[ $low -lt $high ]]; do
        middle=$(((low + high) / 2))
        echo "== Bisecting: with ${merged[*]:0:middle+1}"
        if failsAt "${heads[middle]}" "${newFailures[@]}"; then
            high=$middle
            offenderFailures=("${failuresAtCommit[@]}") # not those a later branch causes
        else
            low=$((middle + 1))
        fi
    done
    offender="${merged[low]}"

    kind=BROKEN-ALONE
    if [[ $low -gt 0 ]]; then
        checkoutCommit "$baseCommit"
        if mergeBranch "$offender"; then
            [[ -n "$(failingItems "${offenderFailures[@]}")" ]] || kind=BROKEN-COMBINED
        else
            git merge --abort
            kind=BROKEN-COMBINED
        fi
    fi
    echo "== $offender is the cause"
    summary+=("$kind $offender ${offenderFailures[*]}")
    status=1
    remaining=()
    for branch in "${merged[@]}"; do
        [[ "$branch" == "$offender" ]] || remaining+=("$branch")
    done
done

if [[ ${#baseFailures[@]} -gt 0 ]]; then
    summary+=("BASE-FAILS ${baseFailures[*]}")
fi

echo
echo "Integration summary (base ${baseCommit:0:9}, tier $TIER)"
printf '%s\n' "${summary[@]}"
exit $status
