"""Claude Code PreToolUse hook: the merge gate for agents.

GitHub branch protection needs GitHub Pro for private repos. Until the repo
has it, this hook enforces the same rules on every agent shell command:

1. No `git push` to main (direct or forced). Work goes through PRs.
2. `gh pr merge N` only when:
   - every CI check on the PR passed, and the required jobs ran, and
   - the newest "REVIEW:" comment on the PR is "REVIEW: APPROVED".

Exit code 2 blocks the command and shows the reason to the agent.
"""

from __future__ import annotations

import json
import re
import shlex
import subprocess
import sys

REQUIRED_CHECKS = {"build-test", "asan", "lint"}
PROTECTED_BRANCH = "main"


def block(reason: str) -> int:
    print(f"guard_git: BLOCKED. {reason}", file=sys.stderr)
    return 2


def split_commands(command: str) -> list[list[str]]:
    """Split a shell line on ;, &&, ||, and | into token lists."""
    parts = re.split(r"&&|\|\||;|\||\n", command)
    result = []
    for part in parts:
        try:
            tokens = shlex.split(part, posix=True)
        except ValueError:
            tokens = part.split()
        if tokens:
            result.append(tokens)
    return result


def current_branch() -> str:
    out = subprocess.run(
        ["git", "rev-parse", "--abbrev-ref", "HEAD"], capture_output=True, text=True, check=False
    )
    return out.stdout.strip()


def check_push(tokens: list[str]) -> str | None:
    """Return a block reason for a git push to main, else None."""
    if any(t in ("--all", "--mirror") for t in tokens):
        return "git push --all/--mirror would also push main. Push one feature branch."
    args = [t for t in tokens[2:] if not t.startswith("-")]
    refspecs = args[1:]  # args[0] is the remote
    if not refspecs:
        # A bare `git push` pushes the current branch.
        if current_branch() == PROTECTED_BRANCH:
            return "Do not push to main. Open a PR from a feature branch."
        return None
    for spec in refspecs:
        target = spec.split(":")[-1].removeprefix("+").removeprefix("refs/heads/")
        if target == PROTECTED_BRANCH or (target == "HEAD" and current_branch() == PROTECTED_BRANCH):
            return "Do not push to main. Open a PR from a feature branch."
    return None


def _pr_argument(tokens: list[str]) -> str:
    """Return the first positional argument of `gh pr merge ...`, skipping flag values."""
    flags_with_value = {
        "-t", "--subject", "-b", "--body", "-F", "--body-file",
        "-A", "--author-email", "--match-head-commit", "-R", "--repo",
    }
    skip_next = False
    for t in tokens[3:]:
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


def check_merge(tokens: list[str]) -> str | None:
    """Return a block reason if the PR is not ready to merge, else None."""
    if "--admin" in tokens:
        return "--admin bypasses the merge rules. Not allowed."
    pr = _pr_argument(tokens)
    if not pr.isdigit():
        # A branch name, #N, or no argument could make us check a different PR
        # than the one gh merges. Only a plain number is safe.
        return "Name the PR by number: gh pr merge N --squash --delete-branch."
    # CI is always checked, also with --auto: without branch protection,
    # GitHub has no required checks to wait for.
    return _check_ci(pr) or _check_review(pr)


def _check_ci(pr: str) -> str | None:
    checks = subprocess.run(
        ["gh", "pr", "checks", *([pr] if pr else []), "--json", "name,bucket"],
        capture_output=True,
        text=True,
        check=False,
    )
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


def _check_review(pr: str) -> str | None:
    view = subprocess.run(
        ["gh", "pr", "view", *([pr] if pr else []), "--json", "comments,commits"],
        capture_output=True,
        text=True,
        check=False,
    )
    try:
        data = json.loads(view.stdout or "{}")
    except json.JSONDecodeError:
        return f"Could not read the PR: {view.stderr.strip()}"
    reviews = [
        c for c in data.get("comments", []) if c.get("body", "").strip().startswith("REVIEW:")
    ]
    if not reviews:
        return "No reviewer verdict yet. Ask the reviewer agent to review the PR."
    latest = reviews[-1]
    verdict = latest["body"].strip().splitlines()[0].strip()
    if verdict != "REVIEW: APPROVED":
        return f"The latest review is '{verdict}'. Fix the findings and get a new review."
    # The approval must cover the newest code. ISO 8601 UTC strings sort by time.
    commit_dates = [c.get("committedDate", "") for c in data.get("commits", [])]
    if commit_dates and max(commit_dates) > latest.get("createdAt", ""):
        return "There are commits after the approval. Ask the reviewer for a new review."
    return None


def main() -> int:
    try:
        payload = json.load(sys.stdin)
    except (json.JSONDecodeError, ValueError):
        return 0
    command = (payload.get("tool_input") or {}).get("command") or ""
    for tokens in split_commands(command):
        if len(tokens) >= 2 and tokens[0] == "git" and tokens[1] == "push":
            reason = check_push(tokens)
            if reason:
                return block(reason)
        if len(tokens) >= 3 and tokens[0] == "gh" and tokens[1] == "pr" and tokens[2] == "merge":
            reason = check_merge(tokens)
            if reason:
                return block(reason)
    return 0


if __name__ == "__main__":
    sys.exit(main())
