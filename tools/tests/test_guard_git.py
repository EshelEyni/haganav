"""Unit tests for tools/hooks/guard_git.py, the merge gate hook.

subprocess.run is replaced with a fake, so the tests need no network,
no real gh, and no real git state.
"""

from __future__ import annotations

import io
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "hooks"))

import guard_git  # noqa: E402

HEAD_SHA = "a1b2c3d4e5f60718293a4b5c6d7e8f9012345678"
OLD_SHA = "0123456789abcdef0123456789abcdef01234567"
START_DIR = os.path.normpath("/work/feature")
MAIN_DIR = os.path.normpath("/work/main-checkout")
GREEN_CHECKS = [{"name": n, "bucket": "pass"} for n in sorted(guard_git.REQUIRED_CHECKS)]


class FakeRun:
    """Stands in for subprocess.run. Answers git and gh calls from fixed data."""

    def __init__(self, checks=None, comments=None, head=HEAD_SHA, branches=None):
        self.checks = GREEN_CHECKS if checks is None else checks
        self.comments = comments or []
        self.head = head
        # Folder -> branch checked out there.
        self.branches = branches or {START_DIR: "18-harden-merge-gate", MAIN_DIR: "main"}
        self.calls = []

    def __call__(self, args, **kwargs):
        self.calls.append((args, kwargs.get("cwd")))
        if args[0] == "git" and "rev-parse" in args:
            branch = self.branches.get(os.path.normpath(kwargs.get("cwd") or ""))
            if branch is None:
                return subprocess.CompletedProcess(args, 128, "", "not a git repository")
            return subprocess.CompletedProcess(args, 0, branch + "\n", "")
        if args[:3] == ["gh", "pr", "checks"]:
            return subprocess.CompletedProcess(args, 0, json.dumps(self.checks), "")
        if args[:3] == ["gh", "pr", "view"]:
            return subprocess.CompletedProcess(args, 0, json.dumps({"headRefOid": self.head}), "")
        if args[:3] == ["gh", "api", "--paginate"]:
            # Like `--jq '.[].body | @json'`: one JSON string per line, oldest first.
            lines = "".join(json.dumps(c["body"]) + "\n" for c in self.comments)
            return subprocess.CompletedProcess(args, 0, lines, "")
        raise AssertionError(f"unexpected command: {args}")


def run_hook(monkeypatch, command, fake=None, cwd=START_DIR):
    fake = fake or FakeRun()
    monkeypatch.setattr(guard_git.subprocess, "run", fake)
    payload = {"tool_input": {"command": command}, "cwd": cwd}
    monkeypatch.setattr(sys, "stdin", io.StringIO(json.dumps(payload)))
    return guard_git.main()


def review(body):
    return {"body": body, "createdAt": "2026-12-01T00:00:00Z"}


# --- git push ---------------------------------------------------------------


@pytest.mark.parametrize(
    "command",
    [
        "git push origin main",
        "git push -f origin HEAD:main",
        "git push origin feature:refs/heads/main",
        "git push origin --delete main",
    ],
)
def test_push_to_main_is_blocked(monkeypatch, command):
    assert run_hook(monkeypatch, command) == 2


@pytest.mark.parametrize("command", ["git push --all origin", "git push --mirror origin"])
def test_push_all_is_blocked(monkeypatch, command):
    assert run_hook(monkeypatch, command) == 2


@pytest.mark.parametrize(
    "command",
    [
        "git push -u origin 18-harden-merge-gate",
        "git push",
        "git push origin HEAD",
    ],
)
def test_feature_push_is_allowed(monkeypatch, command):
    assert run_hook(monkeypatch, command) == 0


@pytest.mark.parametrize("push", ["git push", "git push origin HEAD"])
def test_cd_into_main_checkout_then_bare_push_is_blocked(monkeypatch, push):
    assert run_hook(monkeypatch, f'cd "{MAIN_DIR}" && {push}') == 2


def test_relative_cd_is_followed(monkeypatch):
    assert run_hook(monkeypatch, "cd ../main-checkout; git push") == 2


def test_unquoted_windows_path_is_followed(monkeypatch):
    fake = FakeRun(branches={START_DIR: "feature", os.path.normpath("C:/dev/main"): "main"})
    assert run_hook(monkeypatch, r"Set-Location C:\dev\main; git push", fake) == 2


def test_git_dash_c_into_main_checkout_is_blocked(monkeypatch):
    assert run_hook(monkeypatch, f'git -C "{MAIN_DIR}" push') == 2


def test_bare_push_from_payload_cwd_on_main_is_blocked(monkeypatch):
    assert run_hook(monkeypatch, "git push", cwd=MAIN_DIR) == 2


@pytest.mark.parametrize(
    "command",
    [
        "git push \\\n  origin main",  # bash line continuation
        "git push \\\r\n  origin main",  # bash continuation with a Windows line end
        "git push `\norigin main",  # PowerShell backtick continuation
        "true & git push origin main",  # single & runs both commands
        "timeout 60 git push origin main",  # git is not the first word
        "bash -c 'git push origin main'",  # git inside a quoted script
        'powershell -Command "git push origin main"',
        "echo $(git push origin main)",  # command substitution
        "echo `git push origin main`",  # old-style command substitution
        "& 'C:\\Program Files\\Git\\cmd\\git.exe' push origin main",  # PowerShell call operator
    ],
)
def test_hidden_push_to_main_is_blocked(monkeypatch, command):
    assert run_hook(monkeypatch, command) == 2


def test_redirections_are_not_split(monkeypatch):
    # 2>&1 and &> must stay redirections, not become separate commands.
    assert run_hook(monkeypatch, "git push origin feature 2>&1 &> log.txt") == 0


def test_cd_in_subshell_ends_with_the_subshell(monkeypatch):
    # The bare push runs in the starting folder, a feature branch.
    assert run_hook(monkeypatch, f'(cd "{MAIN_DIR}" && true); git push') == 0


def test_cd_in_subshell_does_not_hide_main(monkeypatch):
    # Started in the main checkout. The cd only lasts inside ( ... ).
    command = f'(cd "{START_DIR}"); git push'
    assert run_hook(monkeypatch, command, cwd=MAIN_DIR) == 2


def test_push_inside_subshell_uses_its_cd(monkeypatch):
    assert run_hook(monkeypatch, f'(cd "{MAIN_DIR}" && git push)') == 2


def test_bare_push_with_unknown_branch_is_blocked(monkeypatch):
    assert run_hook(monkeypatch, "cd /nowhere && git push") == 2


# --- gh pr merge ------------------------------------------------------------


def approved(sha=HEAD_SHA):
    return [review(f"REVIEW: APPROVED {sha}\n\nLooks good.")]


def test_merge_allowed_with_green_ci_and_head_approval(monkeypatch):
    fake = FakeRun(comments=approved())
    assert run_hook(monkeypatch, "gh pr merge 20 --squash --delete-branch", fake) == 0


def test_merge_allowed_with_short_sha_approval(monkeypatch):
    fake = FakeRun(comments=approved(HEAD_SHA[:7]))
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 0


def test_merge_blocked_by_red_ci(monkeypatch):
    checks = [dict(c) for c in GREEN_CHECKS]
    checks[0]["bucket"] = "fail"
    fake = FakeRun(checks=checks, comments=approved())
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 2


def test_merge_blocked_by_missing_check(monkeypatch):
    checks = [c for c in GREEN_CHECKS if c["name"] != "python"]
    fake = FakeRun(checks=checks, comments=approved())
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 2


def test_merge_blocked_by_changes_requested(monkeypatch):
    comments = approved() + [review("REVIEW: CHANGES REQUESTED\n\n- fix it")]
    fake = FakeRun(comments=comments)
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 2


def test_merge_blocked_by_approval_for_old_sha(monkeypatch):
    fake = FakeRun(comments=approved(OLD_SHA))
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 2


def test_merge_blocked_by_approval_without_sha(monkeypatch):
    fake = FakeRun(comments=[review("REVIEW: APPROVED")])
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 2


def test_merge_blocked_without_review(monkeypatch):
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", FakeRun()) == 2


@pytest.mark.parametrize(
    "command",
    [
        "gh pr merge 20 -R other/repo --squash",
        "gh pr merge 20 --repo other/repo",
        "gh pr merge 20 --repo=other/repo",
        "GH_REPO=other/repo gh pr merge 20",
        "export GH_REPO=other/repo; gh pr merge 20",
        "$env:GH_REPO='other/repo'; gh pr merge 20",
        "export GH_REPO=other/repo; bash -c 'gh pr merge 20'",
    ],
)
def test_merge_blocked_by_repo_flag(monkeypatch, command):
    fake = FakeRun(comments=approved())
    assert run_hook(monkeypatch, command, fake) == 2


def test_merge_reads_comments_past_the_first_100(monkeypatch):
    # An old approval names the head, but the newest of 150 comments requests changes.
    comments = approved() + [review(f"note {n}") for n in range(148)]
    comments.append(review("REVIEW: CHANGES REQUESTED"))
    fake = FakeRun(comments=comments)
    assert run_hook(monkeypatch, "gh pr merge 20 --squash", fake) == 2


@pytest.mark.parametrize(
    "command",
    [
        "timeout 60 gh pr merge 20 --admin",
        "bash -c 'gh pr merge 20 --admin'",
        "true & gh pr merge 20 \\\n --admin",
    ],
)
def test_hidden_merge_is_checked(monkeypatch, command):
    fake = FakeRun(comments=approved())
    assert run_hook(monkeypatch, command, fake) == 2


def test_merge_blocked_by_admin(monkeypatch):
    fake = FakeRun(comments=approved())
    assert run_hook(monkeypatch, "gh pr merge 20 --squash --admin", fake) == 2


def test_merge_blocked_without_pr_number(monkeypatch):
    fake = FakeRun(comments=approved())
    assert run_hook(monkeypatch, "gh pr merge --squash", fake) == 2


def test_merge_checks_run_in_the_cd_folder(monkeypatch):
    fake = FakeRun(comments=approved())
    assert run_hook(monkeypatch, f'cd "{MAIN_DIR}" && gh pr merge 20 --squash', fake) == 0
    assert all(cwd == MAIN_DIR for _, cwd in fake.calls)


# --- fail-closed ------------------------------------------------------------


def test_hook_crash_blocks(monkeypatch):
    def broken_run(*_args, **_kwargs):
        raise FileNotFoundError("gh")

    assert run_hook(monkeypatch, "gh pr merge 20 --squash", broken_run) == 2


def test_other_commands_are_allowed(monkeypatch):
    assert run_hook(monkeypatch, "git status && gh pr view 20") == 0


def test_run_decodes_utf8_output_whatever_the_code_page():
    # A real child process prints Hebrew and a copyright sign as UTF-8 bytes,
    # like gh does for PR comments. The hook must read them, not crash.
    script = r"import sys; sys.stdout.buffer.write('REVIEW: \u05e9\u05dc\u05d5\u05dd \u00a9'.encode('utf-8'))"
    result = guard_git.run([sys.executable, "-c", script], cwd=os.getcwd())
    assert result.stdout == "REVIEW: שלום ©"


def test_run_replaces_bytes_that_are_not_utf8():
    script = r"import sys; sys.stdout.buffer.write(b'ok \x90 ok')"
    result = guard_git.run([sys.executable, "-c", script], cwd=os.getcwd())
    assert result.stdout == "ok � ok"


def test_payload_is_read_as_utf8_bytes(monkeypatch):
    payload = {"tool_input": {"command": "echo שלום"}, "cwd": START_DIR}
    raw = io.BytesIO(json.dumps(payload, ensure_ascii=False).encode("utf-8"))
    monkeypatch.setattr(sys, "stdin", io.TextIOWrapper(raw, encoding="cp1255"))
    assert guard_git.read_payload() == payload


def test_payload_with_a_byte_order_mark_is_read(monkeypatch):
    # Some Windows tools put a UTF-8 byte-order mark (EF BB BF) first.
    payload = {"tool_input": {"command": "echo שלום"}, "cwd": START_DIR}
    data = b"\xef\xbb\xbf" + json.dumps(payload, ensure_ascii=False).encode("utf-8")
    monkeypatch.setattr(sys, "stdin", io.TextIOWrapper(io.BytesIO(data), encoding="cp1255"))
    assert guard_git.read_payload() == payload


def test_payload_text_stream_with_a_byte_order_mark_is_read(monkeypatch):
    # A stream with no byte buffer behind it hands over text, mark included.
    payload = {"tool_input": {"command": "git status"}, "cwd": START_DIR}
    monkeypatch.setattr(sys, "stdin", io.StringIO("\ufeff" + json.dumps(payload)))
    assert guard_git.read_payload() == payload


def test_hook_with_a_byte_order_mark_checks_the_command(monkeypatch, capsys):
    payload = {"tool_input": {"command": "git push origin main"}, "cwd": START_DIR}
    data = b"\xef\xbb\xbf" + json.dumps(payload).encode("utf-8")
    monkeypatch.setattr(guard_git.subprocess, "run", FakeRun())
    monkeypatch.setattr(sys, "stdin", io.TextIOWrapper(io.BytesIO(data), encoding="utf-8"))
    assert guard_git.main() == 2
    # A crash also blocks (exit 2). The message proves the push rule ran.
    err = capsys.readouterr().err
    assert "Do not push to main" in err
    assert "The hook failed" not in err


def test_hook_with_a_byte_order_mark_allows_a_safe_command(monkeypatch):
    # Before the fix, the mark crashed the hook, so even this was blocked.
    payload = {"tool_input": {"command": "git status"}, "cwd": START_DIR}
    data = b"\xef\xbb\xbf" + json.dumps(payload).encode("utf-8")
    monkeypatch.setattr(guard_git.subprocess, "run", FakeRun())
    monkeypatch.setattr(sys, "stdin", io.TextIOWrapper(io.BytesIO(data), encoding="utf-8"))
    assert guard_git.main() == 0
