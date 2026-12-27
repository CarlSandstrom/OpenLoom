---
name: review-code
description: Review OpenLoom code against the project's own standards - the coding standards file, separation of concerns and economy, and whether it reads without documentation - using a reviewer agent that sees only the code. With no argument it reviews the changes against main. Correctness bugs are /code-review's job, not this one's. Reports only; changes nothing.
---

# Review code against the OpenLoom standards

Usage: `/review-code [target]`. The target is a file, a directory or a class name. With no target, review the `.h`, `.cpp` and `.cc` files changed on this branch (`git diff $(git merge-base origin/main HEAD) --name-only`, plus untracked files).

This review checks what the built-in reviews do not: the house rules and readability. For correctness bugs, run `/code-review` as well.

## Steps

1. **Collect the files.** Resolve the target to a list of files. For a class, find it with the LSP (`goToDefinition`) and take its header and source. If the list is empty, say so and stop.
2. **Run the layer check**: `./scripts/check-layers.sh`. Keep its result for the report.
3. **Launch the reviewer** with the Agent tool, `subagent_type: "code-reviewer"`. Its prompt gives only:
   - the file list,
   - whether to review the whole files (a named target) or only the changes since the merge base (no target), and that commit,
   - nothing about what the code is meant to do, why it was written, or what the conversation decided. The reviewer has to judge whether the code explains itself, and anything you tell it spoils that.
4. **Check the findings.** Open each cited line and drop any finding that misreads the code or cites a rule the rules file does not contain. Do not add findings of your own to the reviewer's readability section: you know the intent, so you cannot judge it.
5. **Report**, grouped as the reviewer grouped them, most important first, plus the layer-check result. Keep each finding to one or two lines: `file:line`, the rule or the question, the suggested fix. End with a one-line verdict: clean, minor findings, or needs changes.

## Rules

- Change nothing. Fixing the findings is a separate step that the user asks for.
- Do not pad the report. If a section has no findings, say "none".
