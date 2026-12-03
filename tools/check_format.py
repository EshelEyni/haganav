"""Check (or fix) clang-format on all C and C++ files in src/ and tests/.

Usage:
    python tools/check_format.py          # check only, exit 1 on any diff
    python tools/check_format.py --fix    # format files in place
"""

from __future__ import annotations

import argparse
import subprocess
import sys

from llvm_tools import REPO_ROOT, find_tool, list_sources


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fix", action="store_true", help="format files in place")
    args = parser.parse_args()

    clang_format = find_tool("clang-format")
    if clang_format is None:
        print("error: clang-format not found", file=sys.stderr)
        return 2
    version = subprocess.run([clang_format, "--version"], capture_output=True, text=True)
    print(version.stdout.strip())

    files = [str(p) for p in list_sources()]
    if not files:
        print("no source files found")
        return 0
    if args.fix:
        cmd = [clang_format, "-i", "--style=file", *files]
    else:
        cmd = [clang_format, "--dry-run", "--Werror", "--style=file", *files]
    result = subprocess.run(cmd, cwd=REPO_ROOT, check=False)
    if result.returncode != 0 and not args.fix:
        print("\nFormatting problems found. Run: python tools/check_format.py --fix")
    return result.returncode


if __name__ == "__main__":
    sys.exit(main())
