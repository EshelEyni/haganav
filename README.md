# Haganav

Haganav ("the thief" in Hebrew) is an original top-down open-city game.
You walk and drive the streets, steal cars, use weapons, and run from the police.

The first city is a real-world copy of **Rosh HaAyin, Israel**, built from OpenStreetMap data.
More Israeli cities will follow.

The game is written in C++20 with [raylib](https://www.raylib.com/) and [Box2D](https://box2d.org/).
It is built by a team of AI agents. See [`CLAUDE.md`](CLAUDE.md) for the rules they follow.

## Status

The game loads Rosh HaAyin from OpenStreetMap data and draws it.
You walk the streets on foot.
Buildings, garden walls, tree trunks, and lamp poles block your way.
Milestone 4 (cars and driving) is in progress.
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
| `F3` | Turn the free camera on or off (for debugging) |
| `Esc` | Quit |

The camera follows the player.
In the free camera, `WASD` and the arrow keys pan the camera, and the player stands still.
Press `F3` again, and the camera glides back to the player.

To start the player somewhere else, give a ground point in map meters (x east, y north).
If that spot is inside a building or another solid, the player starts at the closest free spot.

```powershell
build\debug\haganav.exe --player-at -156.8,134.7
```

Run without a window (used by tests and CI). The player walks a fixed route.
The game checks that the player never ends up inside a solid and never moves faster than a run.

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
