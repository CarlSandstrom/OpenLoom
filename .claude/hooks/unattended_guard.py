"""PreToolUse hook for unattended sessions (/build and /integrate).

Blocks what only the user may do: pushing, pull requests, commits on main,
and closing or deleting tickets. It reads the command text, so it stops
mistakes, not a determined bypass; branch protection on main is the backstop.

Exit code 2 blocks the call and shows stderr to Claude.
"""

import json
import os
import re
import shlex
import subprocess
import sys

SHELLS = {"bash", "sh", "zsh", "dash"}
GIT_OPTIONS_WITH_VALUE = {"-C", "-c", "--git-dir", "--work-tree", "--namespace"}
COMMITTING = {"commit", "merge", "rebase", "cherry-pick", "revert", "am", "pull"}
CLOSED_STATES = {
    "done",
    "cancelled",
    "740cea96-2cc8-49c2-87c0-3a61f0d2e25d",
    "c8c2915b-b90c-42a2-9c8e-2387f26d046b",
}
PLANE_READS = {"list", "retrieve", "retrieve_by_identifier", "search", "count", "me"}


def block(reason):
    print(f"Blocked in unattended sessions: {reason}", file=sys.stderr)
    sys.exit(2)


def words_of(command):
    # A newline separates commands but shlex treats it as a space.
    lexer = shlex.shlex(command.replace("\\\n", " ").replace("\n", " ; "), posix=True, punctuation_chars=";&|()")
    lexer.whitespace_split = True
    lexer.commenters = ""
    return list(lexer)


def current_branch(directory):
    result = subprocess.run(
        ["git", "-C", directory, "branch", "--show-current"], capture_output=True, text=True, check=False
    )
    return result.stdout.strip()


class Shell:
    """What the command line has changed so far: directory and branch."""

    def __init__(self, directory):
        self.directory = directory
        self.switched_to = None

    def branch(self, directory):
        return self.switched_to or current_branch(directory)


def check_git(arguments, shell):
    directory = shell.directory
    index = 0
    while index < len(arguments) and arguments[index].startswith("-"):
        if arguments[index] == "-C" and index + 1 < len(arguments):
            directory = os.path.join(directory, arguments[index + 1])
        index += 2 if arguments[index] in GIT_OPTIONS_WITH_VALUE else 1
    if index >= len(arguments):
        return
    subcommand, rest = arguments[index], arguments[index + 1 :]
    if subcommand in {"push", "send-pack"}:
        block("git push. The user pushes, or asks for it, after reviewing.")
    if subcommand in COMMITTING and shell.branch(directory) == "main":
        block(f"git {subcommand} on main. Work on the ticket branch.")
    if subcommand in {"branch", "update-ref"} and any(word in {"main", "refs/heads/main"} for word in rest):
        block("changing the main branch.")
    if subcommand in {"checkout", "switch"} and any(word in {"-B", "-C"} for word in rest) and "main" in rest:
        block("changing the main branch.")
    if subcommand in {"checkout", "switch"} and "--" not in rest:
        names = [word for word in rest if not word.startswith("-")]
        if names:
            shell.switched_to = names[0]  # with -c or -b, the new branch


def check_command(command, shell):
    # Heredoc bodies are text, such as a commit message, not commands.
    command = re.sub(r"(<<-?\s*(['\"]?)(\w+)\2[^\n]*\n)(?:.*?\n)??\s*\3(?=\W|$)", r"\1", command, flags=re.DOTALL)
    try:
        words = words_of(command)
    except ValueError:
        if re.search(r"\b(git|gh)\b", command):
            block("a git command this check cannot parse. Run git on its own, with simple quoting.")
        return
    segment = []
    for word in words + [";"]:
        if set(word) <= set(";&|()"):
            check_segment(segment, shell)
            segment = []
        else:
            segment.append(word)


def check_segment(segment, shell):
    if len(segment) == 2 and segment[0] == "cd":
        shell.directory = os.path.join(shell.directory, os.path.expanduser(segment[1]))
        shell.switched_to = None
        return
    for index, word in enumerate(segment):
        program = word.rsplit("/", 1)[-1].lstrip("$`")
        if program == "git":
            check_git(segment[index + 1 :], shell)
            return
        if program == "gh":
            block("gh. Pull requests are opened after the user has approved.")
        if program in SHELLS or program == "eval":
            for argument in segment[index + 1 :]:
                if " " in argument:
                    check_command(argument, shell)
            return


def check_plane(tool, arguments):
    action = arguments.get("action", "")
    if action in PLANE_READS or action.startswith(("list", "get", "retrieve")):
        return
    if tool == "workitem":
        if action != "update":
            block(f"Plane workitem {action}. Only updates to the ticket are allowed.")
        if str(arguments.get("state", "")).lower() in CLOSED_STATES:
            block("closing a ticket. Only the user marks a ticket Done or Cancelled.")
    elif not (tool == "workitem_comment" and action == "create"):
        block(f"Plane {tool} {action}. Only comments and updates to the ticket are allowed.")


event = json.load(sys.stdin)
name = event.get("tool_name", "")
tool_input = event.get("tool_input", {})
if name == "Bash":
    check_command(tool_input.get("command", ""), Shell(event.get("cwd", ".")))
elif name.startswith("mcp__plane__"):
    check_plane(name.removeprefix("mcp__plane__"), tool_input)
