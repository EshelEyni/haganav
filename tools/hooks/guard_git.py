"""Claude Code PreToolUse hook: the merge gate for agents.

GitHub branch protection needs GitHub Pro for private repos. Until the repo
has it, this hook enforces the same rules on every agent shell command:

1. No `git push` to main (direct or forced). Work goes through PRs.
2. `gh pr merge N` only when:
   - every CI check on the PR passed, and the required jobs ran, and
   - the newest "REVIEW:" comment on the PR is "REVIEW: APPROVED <sha>",
     and <sha> is the PR's current head commit.
3. No `gh pr merge --admin` and no `gh pr merge -R/--repo`.

Exit code 2 blocks the command and shows the reason to the agent.

The hook is fail-closed. If it cannot tell whether a command is safe, it blocks it.
"""

from __future__ import annotations

import json
import os
import re
import shlex
import subprocess
import sys

REQUIRED_CHECKS = {"build-test", "asan", "lint", "python"}
PROTECTED_BRANCH = "main"

# A marker for "we no longer know the working folder", for example after `cd -`.
UNKNOWN_DIR = "<unknown>"

# Commands that change the working folder for the rest of the line.
CD_COMMANDS = {"cd", "chdir", "pushd", "set-location", "sl", "push-location"}

# Git options that come before the subcommand and take a value as the next token.
GIT_GLOBAL_OPTS_WITH_VALUE = {"-C", "-c", "--git-dir", "--work-tree", "--namespace", "--exec-path"}

APPROVAL_RE = re.compile(r"^REVIEW: APPROVED ([0-9a-fA-F]{7,40})$")


def block(reason: str) -> int:
    print(f"guard_git: BLOCKED. {reason}", file=sys.stderr)
    return 2


def split_commands(command: str) -> list[list[str]]:
    """Split a shell line on ;, &&, ||, |, and newlines into token lists."""
    parts = re.split(r"&&|\|\||;|\||\n", command)
    result = []
    for part in parts:
        # Subshells like `(cd x && git push)` still run the push in x.
        part = part.strip().lstrip("(").rstrip(")")
        # No escape character: keep backslashes, so Windows paths like
        # C:\dev\haganav survive. Quotes are still removed.
        lexer = shlex.shlex(part, posix=True)
        lexer.whitespace_split = True
        lexer.escape = ""
        lexer.commenters = ""
        try:
            tokens = list(lexer)
        except ValueError:
            tokens = part.split()
        if tokens:
            result.append(tokens)
    return result


def strip_prefix(tokens: list[str]) -> tuple[list[str], dict[str, str]]:
    """Drop `VAR=value` assignments and wrappers like `&` or `command` before a program.

    Returns the remaining tokens and the environment assignments.
    """
    env: dict[str, str] = {}
    i = 0
    while i < len(tokens):
        t = tokens[i]
        if t in ("&", "command", "env", "exec"):
            i += 1
        elif re.match(r"^[A-Za-z_][A-Za-z0-9_]*=", t):
            name, _, value = t.partition("=")
            env[name] = value
            i += 1
        else:
            break
    return tokens[i:], env


def program_name(token: str) -> str:
    """Turn `C:/Program Files/Git/cmd/git.exe` or `/usr/bin/git` into `git`."""
    name = re.split(r"[\\/]", token)[-1].lower()
    return name.removesuffix(".exe")


def windows_path(path: str) -> str:
    """Turn a Git Bash path like /c/dev into C:/dev on Windows."""
    if os.name == "nt":
        m = re.match(r"^/([A-Za-z])(/|$)(.*)$", path)
        if m:
            return f"{m.group(1).upper()}:/{m.group(3)}"
    return path


def resolve_dir(cwd: str, target: str | None) -> str:
    """Return the folder a `cd target` run in cwd moves to."""
    if cwd == UNKNOWN_DIR:
        return UNKNOWN_DIR
    if target is None or target == "~":
        return os.path.expanduser("~")
    if target == "-":
        return UNKNOWN_DIR
    target = windows_path(os.path.expanduser(target))
    return os.path.normpath(os.path.join(cwd, target))


def cd_target(tokens: list[str]) -> str | None:
    """Return the folder argument of a cd-like command, or None if it has none."""
    for t in tokens[1:]:
        if t.startswith("-") and t != "-":
            continue  # flags such as -Path, -LiteralPath, or -P
        return t
    return None


def run(args: list[str], cwd: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(args, capture_output=True, text=True, check=False, cwd=cwd)


def split_git(tokens: list[str], cwd: str) -> tuple[list[str], str, list[str], str]:
    """Split `git <global options> <subcommand> <args>`.

    Returns the global options (without -C), the subcommand, its arguments,
    and the folder git runs in. Each `-C dir` moves that folder, like a cd.
    """
    opts: list[str] = []
    i = 1
    while i < len(tokens):
        t = tokens[i]
        if t == "-C" and i + 1 < len(tokens):
            cwd = resolve_dir(cwd, tokens[i + 1])
            i += 2
        elif t in GIT_GLOBAL_OPTS_WITH_VALUE:
            opts += tokens[i : i + 2]
            i += 2
        elif t.startswith("-"):
            opts.append(t)
            i += 1
        else:
            return opts, t, tokens[i + 1 :], cwd
    return opts, "", [], cwd


def current_branch(global_opts: list[str], cwd: str) -> str:
    """Return the checked-out branch, or "" if we cannot tell."""
    if cwd == UNKNOWN_DIR:
        return ""
    out = run(["git", *global_opts, "rev-parse", "--abbrev-ref", "HEAD"], cwd)
    if out.returncode != 0:
        return ""
    return out.stdout.strip()


def check_push(global_opts: list[str], args: list[str], cwd: str) -> str | None:
    """Return a block reason for a git push to main, else None."""
    if any(t in ("--all", "--mirror") for t in args):
        return "git push --all/--mirror would also push main. Push one feature branch."
    positional = [t for t in args if not t.startswith("-")]
    refspecs = positional[1:]  # positional[0] is the remote

    def branch_is_main() -> str | None:
        branch = current_branch(global_opts, cwd)
        if not branch:
            return "Could not tell the current branch. Push with an explicit branch name."
        if branch == PROTECTED_BRANCH:
            return "Do not push to main. Open a PR from a feature branch."
        return None

    if not refspecs:
        # A bare `git push` pushes the current branch.
        return branch_is_main()
    for spec in refspecs:
        target = spec.split(":")[-1].removeprefix("+").removeprefix("refs/heads/")
        if target == PROTECTED_BRANCH:
            return "Do not push to main. Open a PR from a feature branch."
        if target in ("HEAD", "@"):
            reason = branch_is_main()
            if reason:
                return reason
    return None


def _pr_argument(args: list[str]) -> str:
    """Return the first positional argument of `gh pr merge ...`, skipping flag values."""
    flags_with_value = {
        "-t", "--subject", "-b", "--body", "-F", "--body-file",
        "-A", "--author-email", "--match-head-commit",
    }
    skip_next = False
    for t in args:
        if skip_next:
            skip_next = False
            continue
        if t in flags_with_value:
            skip_next = True
            continue
        if t.startswith("-"):
            continue
        return t
    return ""


def check_merge(args: list[str], env: dict[str, str], cwd: str) -> str | None:
    """Return a block reason if the PR is not ready to merge, else None.

    args are the tokens after `gh pr merge`.
    """
    if "--admin" in args:
        return "--admin bypasses the merge rules. Not allowed."
    if "GH_REPO" in env or any(t == "-R" or t.startswith(("--repo", "-R")) for t in args):
        # The hook checks the repo in the working folder. Another repo would skip the gate.
        return "-R/--repo is not allowed. Run gh pr merge inside the repo's folder."
    if cwd == UNKNOWN_DIR:
        return "Could not tell the working folder. Run gh pr merge from the repo's folder."
    pr = _pr_argument(args)
    if not pr.isdigit():
        # A branch name, #N, or no argument could make us check a different PR
        # than the one gh merges. Only a plain number is safe.
        return "Name the PR by number: gh pr merge N --squash --delete-branch."
    # CI is always checked, also with --auto: without branch protection,
    # GitHub has no required checks to wait for.
    return _check_ci(pr, cwd) or _check_review(pr, cwd)


def _check_ci(pr: str, cwd: str) -> str | None:
    checks = run(["gh", "pr", "checks", pr, "--json", "name,bucket"], cwd)
    try:
        rows = json.loads(checks.stdout or "[]")
    except json.JSONDecodeError:
        return f"Could not read CI checks: {checks.stderr.strip()}"
    names = {r["name"] for r in rows}
    missing = REQUIRED_CHECKS - names
    if missing:
        return f"Required CI checks have not run: {sorted(missing)}."
    not_passing = [
        f"{r['name']}={r['bucket']}" for r in rows if r["bucket"] not in ("pass", "skipping")
    ]
    if not_passing:
        return f"CI is not green: {not_passing}. Wait or fix it."
    return None


def _check_review(pr: str, cwd: str) -> str | None:
    view = run(["gh", "pr", "view", pr, "--json", "headRefOid,comments"], cwd)
    try:
        data = json.loads(view.stdout or "{}")
    except json.JSONDecodeError:
        return f"Could not read the PR: {view.stderr.strip()}"
    head = (data.get("headRefOid") or "").lower()
    if not head:
        return f"Could not read the PR head commit: {view.stderr.strip()}"
    reviews = [
        c for c in data.get("comments", []) if c.get("body", "").strip().startswith("REVIEW:")
    ]
    if not reviews:
        return "No reviewer verdict yet. Ask the reviewer agent to review the PR."
    verdict = reviews[-1]["body"].strip().splitlines()[0].strip()
    match = APPROVAL_RE.match(verdict)
    if not match:
        return (
            f"The latest review is '{verdict}'. It must be 'REVIEW: APPROVED <head sha>'. "
            "Fix the findings and get a new review."
        )
    # The approval must name the exact code that will be merged.
    if not head.startswith(match.group(1).lower()):
        return (
            f"The approval is for {match.group(1)}, but the PR head is {head[:12]}. "
            "Ask the reviewer for a new review."
        )
    return None


def check_command(command: str, start_dir: str) -> str | None:
    """Return a block reason for the first unsafe part of a shell line, else None."""
    cwd = start_dir
    for raw in split_commands(command):
        tokens, env = strip_prefix(raw)
        if not tokens:
            continue
        prog = program_name(tokens[0])
        if prog in CD_COMMANDS:
            cwd = resolve_dir(cwd, cd_target(tokens))
        elif prog == "git":
            global_opts, sub, args, git_cwd = split_git(tokens, cwd)
            if sub == "push":
                reason = check_push(global_opts, args, git_cwd)
                if reason:
                    return reason
        elif prog == "gh" and tokens[1:3] == ["pr", "merge"]:
            reason = check_merge(tokens[3:], env, cwd)
            if reason:
                return reason
    return None


def main() -> int:
    try:
        payload = json.load(sys.stdin)
        command = (payload.get("tool_input") or {}).get("command") or ""
        start_dir = payload.get("cwd") or os.getcwd()
        reason = check_command(command, start_dir)
    except Exception as err:  # noqa: BLE001 - any crash must block, not allow
        # Claude Code treats a crash (exit 1) as "allow". Exit 2 keeps the gate closed.
        return block(f"The hook failed: {err!r}")
    return block(reason) if reason else 0


if __name__ == "__main__":
    sys.exit(main())
