"""Find clang-format and clang-tidy on this machine.

The LLVM tools that ship with Visual Studio are only on PATH inside the
VS developer shell. This helper also looks in the usual install folders,
so scripts and hooks work from a plain shell too.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

CPP_EXTENSIONS = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".inl"}

# Folders that hold our own C and C++ code. Third-party code is never formatted.
SOURCE_DIRS = ("src", "tests")


def _vs_llvm_dirs() -> list[Path]:
    """Return LLVM bin folders from Visual Studio installs, newest first."""
    dirs: list[Path] = []
    vswhere = (
        Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)"))
        / "Microsoft Visual Studio"
        / "Installer"
        / "vswhere.exe"
    )
    if vswhere.exists():
        try:
            out = subprocess.run(
                [str(vswhere), "-all", "-prerelease", "-property", "installationPath"],
                capture_output=True,
                text=True,
                check=False,
            ).stdout
            for line in out.splitlines():
                if line.strip():
                    dirs.append(Path(line.strip()) / "VC" / "Tools" / "Llvm" / "x64" / "bin")
        except OSError:
            pass
    program_files = Path(os.environ.get("ProgramFiles", r"C:\Program Files"))
    for version in ("18", "2022"):
        for edition in ("Community", "Professional", "Enterprise", "BuildTools"):
            dirs.append(
                program_files / "Microsoft Visual Studio" / version / edition
                / "VC" / "Tools" / "Llvm" / "x64" / "bin"
            )
    dirs.append(program_files / "LLVM" / "bin")
    return dirs


def find_tool(name: str) -> str | None:
    """Return the full path of an LLVM tool such as 'clang-format', or None."""
    env_override = os.environ.get(name.upper().replace("-", "_"))
    if env_override and Path(env_override).exists():
        return env_override
    # The repo's own virtual environment holds the pinned versions, if someone
    # installed them there (see the macOS steps in README.md). A git worktree
    # has no .venv of its own. So also look next to the Python that runs this.
    venv = REPO_ROOT / ".venv"
    for folder in (venv / "bin", venv / "Scripts", Path(sys.executable).parent):
        in_venv = shutil.which(name, path=str(folder))
        if in_venv:
            return in_venv
    on_path = shutil.which(name)
    if on_path:
        return on_path
    for folder in _vs_llvm_dirs():
        candidate = folder / f"{name}.exe"
        if candidate.exists():
            return str(candidate)
    return None


def list_sources(dirs: tuple[str, ...] = SOURCE_DIRS) -> list[Path]:
    """Return all C and C++ files under the given repo folders, sorted."""
    files: list[Path] = []
    for d in dirs:
        root = REPO_ROOT / d
        if root.exists():
            files.extend(p for p in root.rglob("*") if p.suffix.lower() in CPP_EXTENSIONS)
    return sorted(files)
