"""Run clang-tidy on every C++ file in src/.

It needs a compile_commands.json, so configure a CMake preset first.

Usage:
    python tools/run_clang_tidy.py --build-dir build/debug [--jobs 4]
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from llvm_tools import REPO_ROOT, find_tool, list_sources

# Headers are checked through the .cpp files that include them.
TRANSLATION_UNIT_EXTENSIONS = {".c", ".cc", ".cpp", ".cxx"}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", default="build/debug")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    args = parser.parse_args()

    clang_tidy = find_tool("clang-tidy")
    if clang_tidy is None:
        print("error: clang-tidy not found", file=sys.stderr)
        return 2
    build_dir = (REPO_ROOT / args.build_dir).resolve()
    if not (build_dir / "compile_commands.json").exists():
        print(f"error: no compile_commands.json in {build_dir}", file=sys.stderr)
        return 2

    files = [p for p in list_sources(("src",)) if p.suffix in TRANSLATION_UNIT_EXTENSIONS]
    print(subprocess.run([clang_tidy, "--version"], capture_output=True, text=True).stdout)

    def run(path: Path) -> tuple[Path, int, str]:
        proc = subprocess.run(
            [clang_tidy, "-p", str(build_dir), "--quiet", str(path)],
            capture_output=True,
            text=True,
            check=False,
        )
        return path, proc.returncode, proc.stdout + proc.stderr

    failed = 0
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for path, code, output in pool.map(run, files):
            rel = path.relative_to(REPO_ROOT)
            if code != 0:
                failed += 1
                print(f"FAIL {rel}\n{output}")
            else:
                print(f"ok   {rel}")
    print(f"\n{len(files) - failed}/{len(files)} files clean")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
