# Haganav

Haganav ("the thief" in Hebrew) is an original top-down open-city game.
You walk and drive the streets, steal cars, use weapons, and run from the police.

The first city is a real-world copy of **Rosh HaAyin, Israel**, built from OpenStreetMap data.
More Israeli cities will follow.

The game is written in C++20 with [raylib](https://www.raylib.com/) and [Box2D](https://box2d.org/).
It is built by a team of AI agents. See [`CLAUDE.md`](CLAUDE.md) for the rules they follow.

## Status

Milestone 1 (skeleton) is in progress. See the
[GitHub milestones](https://github.com/EshelEyni/haganav/milestones) for the plan.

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

Controls: `WASD` or arrow keys walk. Hold Left `Shift` to run. The camera follows the player.
The mouse wheel zooms. `F3` switches to a free camera for debugging: `WASD` then pans the camera,
and the player stands still. Press `F3` again and the camera glides back to the player. `Esc` quits.

Run without a window (used by tests and CI):

```powershell
build\debug\haganav.exe --headless --frames 600
```

## Lint

```powershell
python tools/check_format.py                              # check formatting
python tools/check_format.py --fix                        # fix formatting
python tools/run_clang_tidy.py --build-dir build/debug    # static checks
```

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
