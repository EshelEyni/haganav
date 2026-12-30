# Tools

Python 3.12 tools for Haganav.

| Script | What it does |
| --- | --- |
| `check_format.py` | Checks (or fixes with `--fix`) clang-format on `src/` and `tests/`. |
| `run_clang_tidy.py` | Runs clang-tidy on `src/`. Needs a configured build folder. |
| `llvm_tools.py` | Finds clang-format and clang-tidy, also outside the VS dev shell. |
| `compare_shots.py` | Compares two game screenshots pixel by pixel, for example a release and a debug build. |
| `hooks/format_cpp.py` | Claude Code hook. Formats each C/C++ file an agent edits. |
| `hooks/guard_git.py` | Claude Code hook. Blocks pushes to `main` and merges without green CI and a reviewer approval of the head commit. |
| `tests/` | pytest tests for the tools. Run `python -m pytest tools -q`. |

## Map pipeline (`mapgen`)

Turns OpenStreetMap data into a Haganav map file. It works for any city in `mapgen/cities.toml`.

```powershell
cd tools
python -m mapgen --city rosh-haayin            # download (or reuse the cache)
python -m mapgen --city rosh-haayin --refresh  # download again
python -m mapgen --city rosh-haayin --places-only  # change only the clinics, hospitals and police stations
```

- Raw Overpass data is cached in `tools/.cache/<city>-<hash>.json` (git-ignored). The hash comes from the query, so a new query gets a new file. You can delete that folder at any time.
- A download tells the Overpass server only a generic client name, never the name of this project. Keep it so.
- To add a city, add an entry to `mapgen/cities.toml`. No code changes are needed.
- Map data © OpenStreetMap contributors, ODbL.

## Python tests

The system Python may be managed by uv and refuse `pip install`. Use a project venv (git-ignored):

```powershell
python -m venv .venv
.venv\Scripts\python -m pip install pytest
.venv\Scripts\python -m pytest tools -q
```

The tests never use the network. They use saved samples in `mapgen/tests/data/`.
