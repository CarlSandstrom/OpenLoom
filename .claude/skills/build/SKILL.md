---
name: build
description: Implement one approved ticket unattended - own worktree and branch, tests, both reviews, at most two fix rounds, report on the ticket. Started by scripts/build-ticket.sh.
argument-hint: OPE-<number>
disable-model-invocation: true
---

# Build a ticket

Ticket: $ARGUMENTS

Nobody is watching this session. Everything the user needs to know goes on the Plane ticket. The spec on the ticket is the contract: if it is ambiguous, contradicts the code or turns out to be wrong, do not guess; go to **Needs me**. A detail the spec leaves open and that nobody would argue about is yours to decide; list it in the report.

These rules replace the ones in `CLAUDE.md` about asking before a commit or a branch: commit on the ticket branch as you go. Never push, never open a pull request, never commit on `main`, never set Done.

## 1. Check and claim

1. Read the ticket. **Unless its state is Ready to build and it has a Spec section, stop** and say why. Change nothing.
2. If a "blocked by" ticket is not Done, stop the same way.
3. `git fetch origin main`.
4. Enter a worktree named `ope-<number>` with EnterWorktree, or, if `.claude/worktrees/ope-<number>` exists, enter that one by path.
5. Claim the branch. Git lets only one worktree have it checked out, so this is the lock:
   - New: `git switch --no-track -c ope-<number> origin/main`.
   - The branch exists: `git switch ope-<number>`, then `git merge origin/main`. If the ticket has no earlier build report, the branch predates this workflow: go to Needs me and ask what to do with it.
   - Git says the branch is in use in another worktree: stop and change nothing.
6. Set the ticket to **Building**.

## 2. Implement

Follow the implementation steps of the spec, `CLAUDE.md` and the project skills. After each step: `scripts/worktree-build.sh`, the check the step names, and a commit with the ticket number in its message. Always build with this script rather than with `cmake -j$(nproc)`; other builds share the machine.

If the work turns out to need files well outside "Affected paths", that is a wrong spec: Needs me.

## 3. Test

Run `scripts/test-affected.sh --also '<Required tests from the spec>'` (leave `--also` out if it says "none"), then every acceptance criterion. It can take over ten minutes: run it in the background and wait for it.

- **Never weaken, skip, relabel or delete a test, raise a tolerance or a timeout, or change what a test asserts to get a pass.** If a test contradicts the spec, that is a question: Needs me. Changing a test that the spec names for change is fine.
- **Goldens.** Compare the models `refactor-check.sh` reports as CHANGED with the spec's "Goldens allowed to change". If all of them are allowed, run `TIER=<the tier test-affected used> ./scripts/refactor-check.sh --accept`, commit that alone, and describe the change in the report (node and cell counts before and after). If any other model moved, do not accept: fix the cause or go to Needs me.

## 4. Review

Launch two subagents with the Agent tool, in parallel, each fresh (not a fork). Give them the worktree path and the base commit `git merge-base origin/main HEAD`:

1. One runs the `/review-code` skill with no target and returns its report.
2. One runs the built-in `/code-review` skill with the arguments `high <base>...HEAD` and returns its findings. Do not tell it what you think of the code. It must not apply fixes or post comments.

If a review could not run, say so in the report; do not replace it with your own opinion.

Check each finding against the code. Fix the ones that are right, and note the ones you reject with a reason. Then repeat step 3 and review again. **At most two fix rounds.** After the second, test but do not fix further:

- tests fail, or a correctness finding you agree with is still open: Needs me
- only minor findings are left: list them in the report and go on

## 5. Finish

Commit everything, check that `git status` is clean, then run `git switch --detach` so that the branch is free for the next session.

Post one comment on the ticket, then set the state. The comment comes first, so that a state never lacks its explanation.

**Ready to merge** — comment headed "Build report", short:

- **Changes**: what and where, branch and commit
- **Tests**: the commands run and their results, as they were. Say what was not run, always including the two longest tests if they were left out
- **Goldens**: unchanged, or which models moved and how
- **Review**: findings fixed, rejected with the reason, left open
- **Uncertain**: remaining doubts and the decisions you took that the spec does not state

**Needs me** — comment headed "Needs me", with the question first, the options and your recommendation, then the same report for what is done so far.

If you cannot reach Plane at the end, write the report to `ope-<number>-report.md` in `$CLAUDE_JOB_DIR` and say so in your last message. End with one line naming the ticket and its final state.
