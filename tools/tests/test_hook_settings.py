"""Tests for the hook commands in .claude/settings.json.

guard_git.py can only block a command if the hook manages to start Python.
Many Macs have `python3` but no `python`. The hook then failed to start, and
Claude Code treats that as "allow". So these tests run the real command line.

They need a POSIX shell, so they do not run on Windows. CI runs only on
Windows, so CI skips them. Run them on a Mac after a change to the hooks.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
SH = "/bin/sh"

pytestmark = pytest.mark.skipif(os.name == "nt", reason="needs a POSIX shell and symlinks")


def guard_command() -> str:
    settings = json.loads((REPO_ROOT / ".claude" / "settings.json").read_text(encoding="utf-8"))
    return settings["hooks"]["PreToolUse"][0]["hooks"][0]["command"]


def run_guard(bin_dir: Path, command: str) -> subprocess.CompletedProcess[str]:
    """Run the guard hook as Claude Code does, with only bin_dir on PATH."""
    payload = {"tool_input": {"command": command}, "cwd": str(REPO_ROOT)}
    return subprocess.run(
        [SH, "-c", guard_command()], input=json.dumps(payload), capture_output=True, text=True,
        check=False, env={"PATH": str(bin_dir), "CLAUDE_PROJECT_DIR": str(REPO_ROOT)},
    )


@pytest.mark.parametrize("name", ["python", "python3"])
def test_guard_runs_with_either_python_name(tmp_path, name):
    (tmp_path / name).symlink_to(sys.executable)
    blocked = run_guard(tmp_path, "git push origin main")
    assert blocked.returncode == 2
    assert "Do not push to main" in blocked.stderr
    assert run_guard(tmp_path, "git status").returncode == 0


def test_guard_blocks_when_there_is_no_python(tmp_path):
    result = run_guard(tmp_path, "git status")
    assert result.returncode == 2
    assert "Python was not found" in result.stderr


@pytest.mark.parametrize("code", [1, 127])
def test_guard_blocks_when_python_does_not_start(tmp_path, code):
    # Some machines have a `python` that only prints an install hint and fails.
    fake = tmp_path / "python"
    fake.write_text(f"#!/bin/sh\nexit {code}\n", encoding="utf-8")
    fake.chmod(0o755)
    assert run_guard(tmp_path, "git status").returncode == 2
