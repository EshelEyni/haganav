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

You start with ₪200. At a weapon spot on the sidewalk you buy a submachine gun and ammo.
Three bullets kill a person, and people nearby run away. A car that hits a person faster than 10 m/s (36 km/h) kills them too.
A slower car only pushes them or knocks them down, and they get up again unhurt.
A dead person drops ₪10 to ₪40. The cash lies next to their feet for 60 s.
Fast cars and hard crashes hurt you too. At a weapon spot you can also buy body armor. It takes damage before your health does.
With no health left, you wake up at the closest clinic, without the gun and with 20% less cash.

Milestone 6 (weapons, health and cash) is in progress. There are no police yet. They come in milestone 7.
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

The debug tests take about 6 minutes. The `mac-release` preset runs them in about 30 s.
Add `--parallel 4` to `ctest` to run four test files at once. Then the debug tests take about 100 s, and the release tests about 10 s.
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
| Left mouse button (on foot, with the gun) | Shoot at the mouse cursor. Hold it to keep firing |
| `F` (on foot, with the gun) | Shoot the way the player faces, for example on a trackpad. Hold it to keep firing |
| `B` (on foot, at a weapon spot) | Buy the gun with 60 shots for ₪100. With the gun, buy 60 more shots for ₪40. The gun holds 300 shots, and a pack must fit as a whole. So with more than 240 shots, `B` sells nothing |
| `V` (on foot, at a weapon spot) | Buy body armor for ₪150. It always fills up to 100, for the full price. With full armor, `V` sells nothing |
| Mouse wheel | Zoom in and out |
| `F2` | Turn the color grade on or off |
| `F3` | Turn the debug view on or off: the free camera, and the debug text (the frame rate, the tick count and a list of keys) |
| `Esc` | Quit |

The camera follows the player.
In the debug view, `WASD` and the arrow keys pan the camera, and the player stands still.
`E`, `B`, `V` and the gun do nothing there.
Press `F3` again, and the camera glides back to the player.

Weapon spots are gold squares on the minimap, and clinics are white dots. One weapon spot is close to the start.
To pick up cash, walk over it. It needs no key, and it does not work from a car.

To start the player somewhere else, give a ground point in map meters (x east, y north).
If that spot is inside a building or another solid, the player starts at the closest free spot.

```powershell
build\debug\haganav.exe --player-at -156.8,134.7
```

For now, you start with the gun and full ammo (300 shots). To start without the gun and buy it, add `--unarmed`:

```powershell
build\debug\haganav.exe --unarmed
```

`--headless` and `--screenshot` runs start without the gun. Add `--armed` to give it to the player there too.

To start a chase at once, add `--wanted N` with a level from 1 to 5. The police then search for the player at the start.
It works with a window and with `--headless`. A level of 0 does nothing.
The chase lights at the bottom left show the level. They dim and brighten while the police search.

```powershell
build\debug\haganav.exe --wanted 3
```

To take a picture of a later moment, add `--warmup N` to `--screenshot`.
The game then runs N steps (0 to 36000) before it draws its first frame. 60 steps are one second of game time.
The player stands still, and `--bench` does not time these steps.
The game prints one line about the end of the warmup: the steps, the wanted level, the number of active AI cars and people,
and the player's place. The same options always give the same line.

```powershell
build\release\haganav.exe --wanted 3 --warmup 1200 --screenshot shot.png
```

`--help` lists all the options.

Run without a window (used by tests and CI). The player follows a fixed script: they walk, run, take a parked car, drive, and shoot.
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

On a Mac, clang-tidy still reports 20 problems in 5 files that CI on Windows does not report.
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
