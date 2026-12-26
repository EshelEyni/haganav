# Haganav

Haganav ("the thief" in Hebrew) is an original top-down open-city game.
You walk and drive the streets, steal cars, use weapons, and run from the police.

The first city is a real-world copy of **Rosh HaAyin, Israel**, built from OpenStreetMap data.
More Israeli cities will follow.

The game is written in C++20 with [raylib](https://www.raylib.com/) and [Box2D](https://box2d.org/).
It is built by a team of AI agents. See [`CLAUDE.md`](CLAUDE.md) for the rules they follow.

## Status

The game loads Rosh HaAyin from OpenStreetMap data and draws it.
You walk the streets on foot, get into any parked car, and drive it anywhere in the city.
Buildings, garden walls, tree trunks, and lamp poles block your way. A car drives through trunks and poles.
AI cars drive the streets around you, and people walk the sidewalks.
A car can knock a person down. They get up again unhurt.
Milestone 5 (traffic and pedestrians) is in progress.
See the [GitHub milestones](https://github.com/EshelEyni/haganav/milestones) for the plan.

## Build on Windows

You need:

- Visual Studio 2022 or newer with the "Desktop development with C++" workload.
  It includes MSVC, CMake, Ninja, and the Clang tools.
- Python 3.12 (for the lint scripts and the map tools).
- Git.

Open a **Developer PowerShell for VS** (or run `vcvars64.bat`). Then, from the repo folder:

```powershell
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

The first configure downloads raylib, Box2D, and doctest. It takes a few minutes.

Run the game:

```powershell
build\debug\haganav.exe
```

## Build on macOS

You need the Xcode Command Line Tools (`xcode-select --install`), [Homebrew](https://brew.sh/) and Git.
Then, from the repo folder:

```bash
brew install cmake ninja
cmake --preset mac-debug
cmake --build --preset mac-debug
ctest --preset mac-debug
```

Run the game:

```bash
build/mac-debug/haganav
```

The debug tests take about 5 minutes. The `mac-release` preset runs them in about 30 s.
On a Mac, the program options below are the same. Only the path changes: `build/mac-debug/haganav`.

### Controls

| Key | What it does |
| --- | --- |
| `W` `A` `S` `D` or the arrow keys | Walk |
| Hold Left `Shift` | Run |
| `E` | Get into a car next to you, if no AI drives it. In a car, get out (only when the car is slower than 2 m/s) |
| `W` or `Up` (in a car) | Gas |
| `S` or `Down` (in a car) | Brake. When the car has stopped, reverse |
| `A` `D` or `Left` `Right` (in a car) | Steer |
| Hold `Space` (in a car) | Handbrake. In a fast turn the rear slides out, and the car drifts |
| Mouse wheel | Zoom in and out |
| `F2` | Turn the color grade on or off |
| `F3` | Turn the debug view on or off: the free camera, and the debug text (the frame rate, the tick count and a list of keys) |
| `Esc` | Quit |

The camera follows the player.
In the debug view, `WASD` and the arrow keys pan the camera, and the player stands still.
Press `F3` again, and the camera glides back to the player.

To start the player somewhere else, give a ground point in map meters (x east, y north).
If that spot is inside a building or another solid, the player starts at the closest free spot.

```powershell
build\debug\haganav.exe --player-at -156.8,134.7
```

Run without a window (used by tests and CI). The player follows a fixed script: they walk, run, take a parked car, and drive.
After every step, the game checks its rules. For example, nobody ends up inside a building, and no two AI cars crash.

```powershell
build\debug\haganav.exe --headless --frames 600
```

## Lint

```powershell
python tools/check_format.py                              # check formatting
python tools/check_format.py --fix                        # fix formatting
python tools/run_clang_tidy.py --build-dir build/debug    # static checks
```

On a Mac, put Python and the pinned tools in a virtual environment once.
This uses [uv](https://docs.astral.sh/uv/). The scripts and hooks then find the tools in `.venv` on their own.

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python clang-format==22.1.3 clang-tidy==22.1.8 pytest
.venv/bin/python tools/check_format.py
.venv/bin/python tools/run_clang_tidy.py --build-dir build/mac-debug
.venv/bin/python -m pytest tools -q
```

On a Mac, clang-tidy still reports 21 problems in 6 files that CI on Windows does not report.
It reads Apple's standard library there, not Microsoft's. CI decides.

## Map data and attribution

City maps are made from [OpenStreetMap](https://www.openstreetmap.org/) data.

**Map data © OpenStreetMap contributors.** The data is available under the
[Open Database License (ODbL)](https://opendatacommons.org/licenses/odbl/).
See <https://www.openstreetmap.org/copyright>.

The game shows this attribution in its credits too.

## Third-party code

| Library | License |
| --- | --- |
| [raylib](https://github.com/raysan5/raylib) | zlib |
| [Box2D](https://github.com/erincatto/box2d) | MIT |
| [doctest](https://github.com/doctest/doctest) (tests only) | MIT |

## Originality

Haganav is in the same genre as classic top-down car-crime games.
It does not copy any of them. All names, art, sounds, and UI are its own.
