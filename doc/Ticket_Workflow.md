# Ticket workflow

You talk to one session, which writes specs. Everything after an approved spec runs unattended, in parallel.

## States

| State | Meaning | Set by |
|-------|---------|--------|
| Backlog | Not planned yet | you |
| Needs spec | Next up, no approved spec | you, `/spec` |
| Ready to build | You approved the spec | `/spec` |
| Building | A session is working on it | `/build` |
| Needs me | A question or a failure is waiting for you | `/build`, `/integrate` |
| Ready to merge | Built, tested and reviewed on branch `ope-<number>` | `/build` |
| Done, Cancelled | Closed | only you |

## Day to day

1. **`/spec`** suggests a ticket, or `/spec OPE-297` takes a given one. You settle the open questions, the spec goes onto the ticket, and when you approve it the build starts by itself.
2. **Carry on with the next `/spec`** while the build runs. If a build ends in Needs me, `/spec OPE-297` in the same session takes up its question; the next build continues on the same branch.
3. **Integrate** when a few tickets are Ready to merge (below).
4. **Merge.** Read the build report on the ticket and ask for the pull request ("open the PR for OPE-297"). You merge on GitHub and set Done.

After merging, update the main checkout (`git pull` on `main`) so that new sessions get the current skills.

## Two builds at once

An approved spec starts its build. To start builds by hand:

```bash
scripts/build-ticket.sh OPE-297
scripts/build-ticket.sh OPE-291
```

The ticket must be in Ready to build. A third build is refused while two are working (`MAXIMUM_BUILDS=3` overrides it; two keep 12 cores and 15 GB of memory comfortable).

```bash
claude agents                    # live list: Working, Needs input, Completed
claude logs <id>                 # recent output of one session
claude attach <id>               # open it; you can type to it
claude stop <id>                 # stop it
claude rm <id>                   # remove it and its worktree when finished with it
```

The sessions are named `build-ope-297`; the first column of `claude agents --json` output, `id`, is what the commands take. They survive closing the terminal, not shutting down the PC. After a shutdown the ticket is still in Building: `claude respawn <id>` continues the session, or set the ticket back to Ready to build and start it again.

"Needs input" in `claude agents` means a permission prompt; attach to answer it. A question about the ticket is in Plane, in state Needs me.

## Integration

Runs the complete test suite and all goldens on all Ready to merge tickets merged together. Start it during the day, before merging:

```bash
claude --bg --name integrate --permission-mode auto \
    --settings .claude/build-settings.json "/integrate"
```

It comments on each ticket. When something fails it bisects over the merges, moves the ticket that broke it to Needs me, and tests the rest again. It works in `.claude/worktrees/integration` and changes no branch. The script behind it runs on its own too: `scripts/integrate.sh ope-297 ope-291`, or `TIER=fast` for a quick look.

There is no schedule, because the PC is off at night. `/spec` reminds you when a ticket is Ready to merge and has not been through it.

## Tests

- **In `/build`**: `scripts/test-affected.sh` runs all fast tests, the goldens (all of them if library code changed), the slow tests of the area the diff touches (2D or 3D), the suites of changed test files, and the tests the spec names. `--list` shows the choice without running it.
- **In `/integrate`**: everything, including the two longest tests, which `/build` leaves out unless the spec names them.

`scripts/worktree-build.sh` builds a worktree with 5 jobs (`JOBS=8` changes it, for tests as well) and uses ccache if it is installed (`sudo dnf install ccache`). A worktree's `build/` is about 2.6 GB. Worktrees configured before ccache was installed do not use it until their `build/` is recreated.

## What unattended sessions may not do

`.claude/build-settings.json` adds a hook (`.claude/hooks/unattended_guard.py`) that blocks `git push`, `gh`, commits on `main`, and closing or deleting tickets. It reads the text of a command, so it stops mistakes rather than a determined bypass. Branch protection on GitHub is what actually keeps `main` safe.

They also may not weaken, skip or delete tests, and may re-bless goldens only for the models the spec names. Nothing enforces those two automatically: check the diff of `tests/` when you review.
