---
name: integrate
description: Test all Ready to merge tickets together with the full suite and report on each ticket. Finds the ticket that breaks something. Merges and pushes nothing.
argument-hint: "[OPE-<number> ...]"
disable-model-invocation: true
---

# Integration run

Tickets: $ARGUMENTS (none given: every OPE ticket in Ready to merge)

Nobody may be watching. Never push, never merge into `main`, never change code, never set Done.

1. Collect the tickets, highest priority first, then lowest number. A ticket goes after the tickets it is blocked by. Their branches are `ope-<number>`; a ticket whose branch does not exist locally gets a mention in the summary and is left out. If nothing is left, say so and stop.
2. Run `scripts/integrate.sh ope-<number> ...` in the background and wait for it. Most of the time goes to the build, and a failure adds a bisect, which builds again at each step.
3. Read the summary it prints; the header of the script explains each line. For each ticket post one comment headed "Integration", with the tested commit, the `main` commit and the tickets it was tested together with, then:
   - `PASSED`: leave it in Ready to merge.
   - `BROKEN-ALONE`, `BROKEN-COMBINED`: give the failing tests with the relevant output, and set **Needs me**. For `BROKEN-COMBINED` name the tickets merged before it. `golden:<model>` means that model's goldens moved: two tickets that each change the same golden on purpose are not a bug, but the second must be rebuilt after the first is merged.
   - `CONFLICT-MAIN`: give the files and set **Needs me**.
   - `CONFLICT-BRANCH`: give the files and the likely other ticket, and leave it in Ready to merge. It needs a rebuild after the other is merged.
4. `BASE-FAILS` and `UNRESOLVED` are no ticket's fault. Report them in your final message, not on the tickets.
5. End with one line per ticket.
