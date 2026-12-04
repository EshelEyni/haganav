"""Claude Code PreToolUse hook: the merge gate for agents.

The repo is public, so GitHub branch protection is free for it. Protection is
not turned on yet. This hook enforces the merge rules on every agent shell
command. Keep the hook after protection is on. It also checks the review
comment, and branch protection cannot do that here. The rules:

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


# Split on &&, ||, ;, |, a single & (background or the PowerShell call operator),
# and newlines. The lookarounds keep redirections like 2>&1, >&2, and &> whole.
SEPARATORS = re.compile(r"&&|\|\||;|\||(?<![<>0-9])&(?!>)|\n")

# Wrappers that run the next word as the program.
WRAPPERS = {"&", "command", "env", "exec"}


def tokenize(part: str) -> list[str]:
    """Split one command into words. Quotes are removed."""
    # No escape character: keep backslashes, so Windows paths like
    # C:\dev\haganav survive.
    lexer = shlex.shlex(part, posix=True)
    lexer.whitespace_split = True
    lexer.escape = ""
    lexer.commenters = ""
    try:
        return list(lexer)
    except ValueError:
        return part.split()


def split_commands(command: str) -> list[list[str]]:
    """Split a shell line into commands, each a list of words."""
    # Join line continuations first: bash `\` + newline and PowerShell backtick + newline.
    # Otherwise `git push \<newline>origin main` looks like two harmless commands.
    command = re.sub(r"[\\`]\r?\n", " ", command)
    result = []
    for part in SEPARATORS.split(command):
        tokens = tokenize(part)
        if tokens:
            result.append(tokens)
    return result


def command_start(tokens: list[str]) -> int:
    """Return the index of the program word, after `VAR=value` and wrappers like `&`."""
    i = 0
    while i < len(tokens) and (
        tokens[i] in WRAPPERS or re.match(r"^[A-Za-z_][A-Za-z0-9_]*=", tokens[i])
    ):
        i += 1
    return i


def normalize(token: str) -> str:
    """Strip subshell and command substitution marks: `$(git` -> `git`, `main)` -> `main`."""
    return token.lstrip("$(`").rstrip(")`")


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
    # gh and git print UTF-8. Without an explicit encoding, Python on Windows
    # decodes with the console code page (for example cp1255), and a PR
    # comment with Hebrew text crashes the reader. errors="replace" keeps one
    # odd byte from failing the whole check.
    return subprocess.run(
        args, capture_output=True, text=True, encoding="utf-8", errors="replace",
        check=False, cwd=cwd,
    )


def read_payload() -> dict:
    """Read the hook's JSON input as UTF-8, whatever the console code page is.

    "utf-8-sig" also drops a byte-order mark (BOM) at the start. Some Windows
    tools write one. json.loads() rejects it, and a crash here blocks every
    command, so the mark must go.
    """
    raw = getattr(sys.stdin, "buffer", None)
    text = raw.read().decode("utf-8-sig") if raw is not None else sys.stdin.read()
    # A text stream (no .buffer) may still hold the mark as one character.
    return json.loads(text.removeprefix("\ufeff"))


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


def check_merge(args: list[str], sets_gh_repo: bool, cwd: str) -> str | None:
    """Return a block reason if the PR is not ready to merge, else None.

    args are the tokens after `gh pr merge`. sets_gh_repo is True if the
    command line mentions GH_REPO anywhere (prefix, export, or $env:GH_REPO).
    """
    if "--admin" in args:
        return "--admin bypasses the merge rules. Not allowed."
    if sets_gh_repo or any(t == "-R" or t.startswith(("--repo", "-R")) for t in args):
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
    view = run(["gh", "pr", "view", pr, "--json", "headRefOid"], cwd)
    try:
        head = (json.loads(view.stdout or "{}").get("headRefOid") or "").lower()
    except json.JSONDecodeError:
        head = ""
    if not head:
        return f"Could not read the PR head commit: {view.stderr.strip()}"
    # `gh pr view --json comments` may stop at 100 comments. The REST API with
    # --paginate returns all of them, oldest first. Each body comes as one JSON string per line.
    listing = run(
        [
            "gh", "api", "--paginate", f"repos/{{owner}}/{{repo}}/issues/{pr}/comments",
            "--jq", ".[].body | @json",
        ],
        cwd,
    )
    if listing.returncode != 0:
        return f"Could not read the PR comments: {listing.stderr.strip()}"
    bodies = [json.loads(line) for line in listing.stdout.splitlines() if line.strip()]
    reviews = [b for b in bodies if (b or "").strip().startswith("REVIEW:")]
    if not reviews:
        return "No reviewer verdict yet. Ask the reviewer agent to review the PR."
    verdict = reviews[-1].strip().splitlines()[0].strip()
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


MAX_DEPTH = 3


def check_command(
    command: str, start_dir: str, depth: int = 0, gh_repo_seen: bool = False
) -> str | None:
    """Return a block reason for the first unsafe part of a shell line, else None.

    git and gh are found anywhere in a command, not only as the first word.
    So `timeout 60 git push origin main` and `echo $(git push origin main)` are checked.
    A quoted word with spaces, like the script in `bash -c '...'`, is checked as its own line.
    """
    if depth > MAX_DEPTH:
        if re.search(r"push|merge", command):
            return "The command is nested too deeply to check. Write it more simply."
        return None
    # GH_REPO can be set many ways: a prefix, `export`, or `$env:GH_REPO`. Any mention blocks a merge.
    sets_gh_repo = gh_repo_seen or "gh_repo" in command.lower()
    cwd = start_dir
    saved: list[str] = []  # folders to return to when a ( ... ) subshell ends
    for raw in split_commands(command):
        words = [normalize(t) for t in raw]
        start = command_start(raw)
        for i, (token, word) in enumerate(zip(raw, words)):
            opens = token.startswith(("(", "$("))
            if opens:
                # A cd inside ( ... ) or $( ... ) ends with the subshell.
                saved.append(cwd)
            prog = program_name(word)
            if prog in CD_COMMANDS and (i == start or opens):
                cwd = resolve_dir(cwd, cd_target(words[i:]))
            elif prog == "git":
                global_opts, sub, args, git_cwd = split_git(words[i:], cwd)
                if sub == "push":
                    reason = check_push(global_opts, args, git_cwd)
                    if reason:
                        return reason
            elif prog == "gh" and words[i + 1 : i + 3] == ["pr", "merge"]:
                reason = check_merge(words[i + 3 :], sets_gh_repo, cwd)
                if reason:
                    return reason
            elif re.search(r"\s", token) and re.search(r"\b(git|gh)\b", token):
                reason = check_command(token, cwd, depth + 1, sets_gh_repo)
                if reason:
                    return reason
            if token.endswith(")") and saved:
                cwd = saved.pop()
    return None


def main() -> int:
    try:
        payload = read_payload()
        command = (payload.get("tool_input") or {}).get("command") or ""
        start_dir = payload.get("cwd") or os.getcwd()
        reason = check_command(command, start_dir)
    except Exception as err:  # noqa: BLE001 - any crash must block, not allow
        # Claude Code treats a crash (exit 1) as "allow". Exit 2 keeps the gate closed.
        return block(f"The hook failed: {err!r}")
    return block(reason) if reason else 0


if __name__ == "__main__":
    sys.exit(main())
