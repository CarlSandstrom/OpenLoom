---
name: spec
description: Pick a ticket, discuss it with me, and write an implementation spec onto the Plane ticket that an unattended /build can follow. With no argument it suggests the next ticket. Also use it for "what's next" and to answer a ticket in Needs me. Never implements anything.
argument-hint: "[OPE-<number>]"
---

# Write the spec for a ticket

Ticket: $ARGUMENTS

The spec goes to a session that has no other context and nobody to ask. Do not implement anything and do not touch files in the repository; the only thing this skill writes is the Plane ticket. The whole workflow is described in `doc/Ticket_Workflow.md`.

## 1. Look at the board

List the OPE tickets in Building, Needs me, Ready to build and Ready to merge, with their descriptions and "blocked by" relations.

- **Needs me:** say so first, with the question from the newest comment. These come before new work.
- **Ready to merge without a passing `/integrate` comment for its current commit:** remind me in one line. The command is in `doc/Ticket_Workflow.md`.
- **Ready to build but not running:** say so, and offer to start it.

**With no ticket given**, suggest one and one runner-up, each with a one-line reason, then wait for my choice. Take the candidates from Needs spec, then Backlog, by priority; ties go to the lower number unless the memory notes record an agreed order. Skip a ticket that

- is blocked by a ticket that is not Done, or
- would touch the same source paths as a ticket in Building, Needs me, Ready to build or Ready to merge. Compare with the "Affected paths" section of their specs. For the candidate, estimate its paths from the code.

If I name a ticket that overlaps with one in progress, tell me which paths and let me decide.

## 2. Read the code

Before you ask or write anything, read what the change touches: entry points, types and interfaces, existing tests, and whatever in `CLAUDE.md`, `doc/` or the memory notes applies (prior failed attempts matter here). Use the LSP for symbol work. Read `origin/main` where the checkout differs from it, because that is what the build starts from. If you need something the repository does not contain, say so rather than guessing.

## 3. Questions

- No more than 5 per round, the most important first.
- Only ask what reading the code cannot settle.
- Offer concrete options and mark a recommended default.
- Cover deliberately: edge cases, behaviour on failure, performance and memory limits, compatibility with existing behaviour (the goldens), and what is out of scope.
- Repeat until nothing is open. The build cannot ask, so a question left over here comes back as Needs me.

If the work is larger than one reviewable change, say so and propose separate tickets, linked with "blocked by". For a long staged task, `/spec-plan` writes the plan; each stage then becomes a ticket.

## 4. Write the spec onto the ticket

Keep the ticket's original text and add the spec below it as HTML, under `<h2>Spec</h2>`, with no whitespace between block tags anywhere in the description, the original text included (see `CLAUDE.md`, Version control). Drop the empty paragraphs and bullets that Plane made of such whitespace earlier. Replace an earlier spec section instead of adding a second one. Leave out anything a reader can see from the code. Use exactly these sections, as `<h3>`:

1. **Goal**: why the change is needed and what holds once it is finished.
2. **Scope**: what changes, and separately what is intentionally left alone.
3. **Affected paths**: a `<ul>` with one path under `src/`, `tests/`, `scripts/` or `doc/` per item, in `<code>`, files where known, otherwise directories. Later `/spec` runs compare these to avoid conflicts.
4. **Design**: current code that matters with real paths and symbols, signatures, data flow, invariants. Give the decisions and the reasons.
5. **Acceptance criteria**: executable checks only. Each is a command to run or a test to add, with the expected result.
6. **Required tests**: a `ctest -R` regular expression for the slow tests that must pass besides the ones `scripts/test-affected.sh` picks, or "none". Name `StepRingNarrowerThanTessellationCell` (9 min) or `SettlesAtMinimumSize` (3 min) only if the change is about what they check.
7. **Goldens allowed to change**: the models whose goldens may be re-blessed and why, or "none".
8. **Assumptions**: every decision you took that I did not state. "None" is rarely true.
9. **Implementation steps**: small, ordered, each committable alone, each with the check that shows it worked.

A refactor step must not carry a bug fix or a tolerance change. Never invent requirements, figures or decisions.

Record dependencies as Plane "blocked by" relations, not only in the text. Set the ticket to Needs spec if it is still in Backlog. Read the ticket back once to check that the HTML survived and has no whitespace between block tags.

## 5. Approval

Print Scope, Goldens allowed to change and Assumptions in chat with the ticket's link, and ask whether I approve. Discussing, or answering a question, is not approval.

**Only after I approve:**

1. If a "blocked by" ticket is not merged yet, set Ready to build but do not start the build; say what it waits for. Otherwise:
2. Set the state to **Ready to build**.
3. Run `scripts/build-ticket.sh OPE-<number>`. If it says that enough builds are running, tell me; the ticket stays in Ready to build.
4. Reply with the session name and `claude agents`.

## A ticket in Needs me

Read the newest build report, look at the branch `ope-<number>` (`git diff origin/main...ope-<number>`), and settle the question with me as above. Update the spec so that it holds the answer, not only a comment. Then ask for approval as usual: the next build continues on the same branch.

## Rules

- Never set Building, Ready to merge or Done from here.
- Never push or open a pull request unless I ask for it in this session. When I do ask for a ticket in Ready to merge: push `ope-<number>`, open the pull request with the build report as its text, and stop. I merge.
