# Tools

Python 3.12 tools for Haganav.

| Script | What it does |
| --- | --- |
| `check_format.py` | Checks (or fixes with `--fix`) clang-format on `src/` and `tests/`. |
| `run_clang_tidy.py` | Runs clang-tidy on `src/`. Needs a configured build folder. |
| `llvm_tools.py` | Finds clang-format and clang-tidy, also outside the VS dev shell. |
| `hooks/format_cpp.py` | Claude Code hook. Formats each C/C++ file an agent edits. |
| `hooks/guard_git.py` | Claude Code hook. Blocks pushes to `main` and merges without green CI and a reviewer approval of the head commit. |
| `tests/` | pytest tests for the tools. Run `python -m pytest tools -q`. |

The OpenStreetMap map pipeline arrives in milestone 2. It must work for any city, not only Rosh HaAyin.
