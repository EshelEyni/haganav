"""Claude Code PostToolUse hook: run clang-format on an edited C or C++ file.

Claude Code sends the tool call as JSON on stdin. We read the edited file
path from it. If the file is C or C++ inside the repo, we format it in place.
The hook never blocks the agent. If clang-format is missing, it prints a
warning and exits 0.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from llvm_tools import CPP_EXTENSIONS, REPO_ROOT, find_tool  # noqa: E402


def main() -> int:
    try:
        payload = json.load(sys.stdin)
    except (json.JSONDecodeError, ValueError):
        return 0
    file_path = (payload.get("tool_input") or {}).get("file_path")
    if not file_path:
        return 0
    path = Path(file_path).resolve()
    if path.suffix.lower() not in CPP_EXTENSIONS or not path.exists():
        return 0
    # Only format our own code, never fetched third-party sources.
    try:
        rel = path.relative_to(REPO_ROOT)
    except ValueError:
        rel = None
    if rel is not None and rel.parts and rel.parts[0] in ("build", "out"):
        return 0
    clang_format = find_tool("clang-format")
    if clang_format is None:
        print("format_cpp hook: clang-format not found, skipping", file=sys.stderr)
        return 0
    subprocess.run([clang_format, "-i", "--style=file", str(path)], check=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
