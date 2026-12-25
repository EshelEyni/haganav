# Haganav — rulebook for agents

Haganav ("the thief" in Hebrew) is an original top-down open-city game.
The player walks and drives the streets. They steal cars, use weapons, and run from the police.
There is no story yet.

The first map is a real-world copy of Rosh HaAyin, Israel. It comes from OpenStreetMap data.
Other Israeli cities come later.

Every agent in this repo follows this file. Read it fully before you start work.

## Who works here

- The user is the only human. They do **not** review PRs.
- Agents have full autonomy. They plan, write code, review, and merge.
- The user is learning C++ and C through this project. Write code a learner can read.
  Every PR ends with a short "C++ lesson" (see [PR rules](#pr-rules)).

## Originality rules (hard rules)

- Haganav is in the same genre as classic top-down car-crime games. It is **not** a copy of any of them.
- Never use another game's name, art, characters, sounds, UI, fonts, or look.
- Never use assets you did not make or that lack a clear free license. Record the source and license of every asset in `assets/CREDITS.md`.
- Map data comes from OpenStreetMap (ODbL). The README and the in-game credits must keep the attribution: "Map data © OpenStreetMap contributors, ODbL".

## Stack

- C++20, compiled with MSVC on Windows and with Apple clang on macOS. CI builds on Windows only.
- [raylib](https://www.raylib.com/) for the window, input, audio, and 3D drawing.
- [Box2D v3](https://box2d.org/) for 2D physics (top-down, so there is no gravity).
- CMake + Ninja. Dependencies come from `FetchContent`, pinned to release tags in `cmake/Dependencies.cmake`.
- doctest for unit tests.
- clang-format and clang-tidy for style and static checks.
- Python 3.12 for tools in `tools/` (the OpenStreetMap map pipeline lives there from milestone 2).

## Layout

| Folder | What goes there |
| --- | --- |
| `src/core/` | Pure game logic. **No raylib.** Box2D is allowed. Everything here is unit-testable. |
| `src/game/` | The raylib layer: window, input, drawing. Keep it thin. |
| `src/main.cpp` | Entry point. Parses options, then runs windowed or headless. |
| `tests/` | doctest unit tests for `src/core/`. |
| `tools/` | Python tools: map pipeline, format and tidy scripts, hooks. |
| `assets/` | Art, sounds, fonts. Each file is listed in `assets/CREDITS.md`. |
| `data/` | Generated game data, such as city map files. |
| `.claude/agents/` | Agent role definitions. |

Rule of thumb: if logic can live in `src/core/`, put it there and test it.
The raylib layer should only read input and draw.

## Build and test commands

The MSVC tools are only on PATH inside the Visual Studio developer shell.
From PowerShell, run each command through `vcvars64.bat`:

```powershell
cmd /c '"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" >nul && cmake --preset debug && cmake --build --preset debug && ctest --preset debug'
```

The same steps one at a time (inside a VS dev shell):

```
cmake --preset debug             # configure (first run downloads raylib, Box2D, doctest)
cmake --build --preset debug     # build the game and the tests
ctest --preset debug             # run unit tests
build\debug\haganav.exe          # open the game window
build\debug\haganav.exe --headless --frames 600   # run 600 sim frames, no window
```

On macOS, use the `mac-` presets in any shell (see README.md for the setup):

```
cmake --preset mac-debug
cmake --build --preset mac-debug
ctest --preset mac-debug         # about 100 s; mac-release takes about 10 s
build/mac-debug/haganav --headless --frames 600
```

The same run ends a little differently on Windows and on a Mac. The likely cause is rounding in their math libraries.
A debug and a release build on a Mac also differ. So compare "before" and "after" runs only on one machine and one preset.
A bug that shows at frame N on Windows may come at another frame on a Mac, or not at all.

Game controls (keep this list in step with `src/game/window_app.cpp` and the README):

- `WASD` or the arrow keys walk. Hold Left `Shift` to run.
- `E` gets into a car next to the player, but never into a car that an AI drives. In a car, `E` gets out, but only below 2 m/s.
- In a car, `W` or `Up` is the gas. `S` or `Down` brakes, and then reverses. `A`/`D` or `Left`/`Right` steer.
- In a car, hold `Space` for the handbrake. In a fast turn the rear slides out, and the car drifts. Let go, and the tires grip again.
- The mouse wheel zooms.
- `F2` turns the color grade on or off.
- `F3` turns the free camera on or off. In the free camera, `WASD` and the arrows pan the camera, and the player stands still. `E` does nothing, and a car gets no gas, steering or handbrake.
- `Esc` quits.

Agents place the player, take screenshots, and measure frame times with these options:

- `--player-at X,Y` starts the player at a ground point, in map meters (x east, y north).
  If that spot is inside a solid, the player starts at the closest free spot, and the game prints a note.
  Without it, a city starts the player on a sidewalk near its center.
- `--screenshot PATH` opens a hidden, unfocused window, saves one frame as a PNG, and quits.
- `--look-at X,Y` starts in the free camera, over a ground point in map meters. The camera does not follow the player then.
- `--camera-height H` starts the camera H meters up. The zoom limits (45 to 1500 m) clamp it.
- `--bench N` needs `--screenshot`. It turns vsync off and times N frames before the shot.
  Each timed frame waits for the GPU to finish, so the time covers CPU and GPU work.
  It prints one line: `BENCH_RESULT`, then JSON with `frames`, `median_ms`, `p95_ms` and `max_ms`.
  Use a `release` build for frame times. Debug builds are much slower.
  A bench shot is frame 30 + N, and the film grain follows the frame number.
  So a bench shot never matches a plain shot. Compare release and debug only with shots taken without `--bench`.

This example shoots the Jabotinsky / Zayit junction in Rosh HaAyin (the place in `docs/art-direction.md`):

```
build\release\haganav.exe --map data\rosh-haayin.json --look-at -156.8,134.7 --screenshot shot.png --bench 600
```

These examples start the player at the same junction. The first shoots the player. The second runs the headless checks from there:

```
build\debug\haganav.exe --map data\rosh-haayin.json --player-at -156.8,134.7 --screenshot player.png
build\debug\haganav.exe --map data\rosh-haayin.json --player-at -156.8,134.7 --headless --frames 600
```

Presets (see `CMakePresets.json`):

- `debug` — normal development build. Also writes `compile_commands.json` for clang-tidy.
- `release` — optimized build. CI uses it.
- `asan` — tests only, built with AddressSanitizer (`/fsanitize=address`).
- `mac-debug`, `mac-release`, `mac-asan` — the same three for macOS, with Apple clang.

Lint commands:

```
python tools/check_format.py          # check formatting (CI runs this)
python tools/check_format.py --fix    # fix formatting
python tools/run_clang_tidy.py --build-dir build/debug   # clang-tidy on src/ (CI runs this)
```

On a Mac, run them with `.venv/bin/python` and `--build-dir build/mac-debug`. clang-tidy reports 21 problems
there that CI does not, because it reads Apple's standard library. Do not add new ones.

A Claude Code hook (`.claude/settings.json`) runs clang-format on every C/C++ file an agent edits.
CI still checks format, so run the check before you push.

A harmless "'vswhere.exe' is not recognized" line appears when `vcvars64.bat` runs. Ignore it.

## Code conventions

### Safety first

- Modern, safe C++. Use RAII for every resource: windows, physics worlds, files, GPU data.
- No raw owning pointers. No `new` or `delete`. Use values, `std::unique_ptr`, or standard containers.
- Raw pointers and references are fine for *non-owning* access.
- Wrap C library handles (raylib, Box2D) in small RAII classes. Delete copy operations when copying would double-free.
- Use `std::span`, `std::string_view`, and `std::optional` where they make intent clear.
- Use `std::array` or `std::vector`, not C arrays.
- No exceptions across module boundaries for normal control flow. Return `std::optional` or a result struct for errors you expect.
- No global mutable state.
- All `src/` code must pass clang-tidy with zero warnings, and the build uses `/W4 /WX` on our targets.

### Naming

| Thing | Style | Example |
| --- | --- | --- |
| Types (class, struct, enum) | `CamelCase` | `FixedTimestep` |
| Functions and methods | `camelBack` | `advanceFrame()` |
| Variables and parameters | `camelBack` | `frameSeconds` |
| Private members | `camelBack_` | `accumulator_` |
| Constants (`constexpr`, global `const`) | `kCamelCase` | `kSimHz` |
| Namespaces | `lower_case` | `haganav::core` |
| Files | `snake_case` | `fixed_timestep.cpp` |

- All code lives in `namespace haganav` (logic in `haganav::core`, raylib layer in `haganav::game`).
- Headers use `#pragma once` and the `.hpp` extension.
- Include our headers with quotes, relative to `src/`: `#include "core/world.hpp"`.

### World units and axes

- Distances are in meters. Time is in seconds.
- Core logic is 2D on the ground plane: `x` points east, `y` points north.
- Height (up) only matters for drawing. The raylib layer maps core `(x, y)` to raylib `(x, height, -y)`.

### Simulation

- The simulation runs at a fixed 60 Hz (`kSimHz`). It is separate from rendering.
- Simulation code must be deterministic: no wall-clock time, no unseeded randomness.
- The renderer may interpolate between the previous and current sim state.
- Headless mode (`--headless --frames N`) runs N sim steps with no window. It must not call raylib.
  It checks world invariants and exits non-zero if any break.
  The player follows a fixed script, `scriptedInput(frame, world)`. One cycle (`kScriptCycleFrames`) is 41 s:
  - On foot, 22 s: walk a square, run a square, then run out one way and back.
    The run out often hits a wall. Each cycle runs out a different way.
  - Seek, 6 s: run straight at the nearest parked car (never an AI car), and press E once a car is within `kEnterRange` (1.5 m).
  - Drive, 10 s: full throttle, a hard right turn at speed (the car slides), 1 s more of that turn with the
    handbrake pulled (the car drifts), the brake (it stops, then reverses), and the gas with a hard left turn.
    The car often hits a wall. A player still on foot keeps seeking.
  - Stop, 3 s: both pedals, and E. The game lets the player out once the car is slower than `kMaxExitSpeed` (2 m/s).
  The script only reads the world (is the player in a car, where are the cars). So it stays deterministic.
  CI runs 3600 frames (60 s), so every CI run does one full cycle.
  After every step, headless mode checks the player on foot:
  - It is never inside a solid. The player may sink up to `kSolidOverlapTolerance` (5 cm) into a wall. Box2D sweeps the walking or running player along its path (`kPlayerSafetyFactor`), so it really stops about 5 mm in. Anything deeper fails.
  - It never moves faster than a run (`fasterThanRun()`), measured by the distance it moved in the last step.
    A moving body (a car or the crate) may push the player faster. After a push from a nearby moving body,
    the player may move at a run plus the push speed, for 1 s (`kPushMemorySteps`).
    A gap too narrow for the player once threw it out faster than a run (#266). Box2D pushed it out of both
    sides at once, and the pushes added up along the gap. So `makeCollisionMap()` fills every gap where two
    faces of buildings, garden walls or the city edge face each other, at most 30 degrees apart (`kNarrowGapCos`),
    closer than `kNarrowGapWidth` (0.92 m). The fill is solid for people and cars, and it is not drawn
    (`CollisionMap::closeNarrowGaps()`). Trunks and poles get no fill: a round solid cannot throw the player.
    A `--player-at` spot in such a gap is solid now, so the player starts at the closest free spot.
  - The player's controls never ask for more than a run ("player controls ask for more than a run").
    They get the same push allowance, because after a push they start from the pushed speed.
  - It stays inside the play area, and its walk cycle stays in range.
  While the player drives, the on-foot checks are skipped. The player's position is then the car's,
  and the car checks cover it. The player is on foot with its body on, or in exactly one existing car with its body off.
  After every step, headless mode also checks each active car. An inactive traffic car is out of the world, so it gets no checks:
  - It stays inside the play area, and its position and heading are finite.
  - It is never inside a solid. Its box, made `kSolidOverlapTolerance` smaller on every side, must not touch one.
    Only buildings, garden walls and the city edge count. Trunks and poles do not, because a car drives through them
    (`SolidFilter::CarBlockers`).
    Box2D sweeps a moving car along its path (`kCarSafetyFactor`). The sweep needs Box2D's contact recycling off,
    and the `PhysicsWorld` constructor turns it off.
  - It never moves faster than `kCarTopSpeed` + `kCarSpeedTolerance` (30 + 3.5 m/s), measured by the distance it moved in the last step.
  - It never sinks into the player on foot by more than `kCarOverlapTolerance` (5 cm) ("a car sinks into the player").
    `Cars::overlapDepth()` takes any circle, so pedestrians use the same check ("a car sinks into pedestrian N").
    Every car is a Box2D bullet, so Box2D sweeps a fast car against moving bodies too, such as a person.
    A car at top speed then stops at a person's side. Box2D does not sweep a bullet against another bullet, so car against car is not swept.
    A person is light. Box2D lets a light body squeezed between two heavy cars sink into one of them.
    So the player's car can push a person deep into another car, and the player started that pile-up.
    For `kPlayerHitExcuseSteps` (0.5 s) after the moving player's car touches a person, only the player's car counts for them.
    Any other car may sink into them then. The time is short, so an AI car that later presses a knocked-down person is still reported.
  In a city, headless mode also checks the AI cars:
  - At most `kMaxTrafficCars` (40) are active.
  - None is more than `kTrafficDespawnSlack` (30 m) past the despawn distance ("AI car N is past the despawn ring").
  - A car that is not stranded stays within `kMaxLaneError` (1.5 m) of its lane ("AI car N left its lane").
    A car that touched something in the last 2 s is excused until it is back on its lane.
    A car on a detour (`detour.hpp`) is measured from its detour. A detour takes a car around a car that stands still
    for good (a parked car, a car the player left, a stranded AI car, or a stuck AI car: one that stands behind a still car
    and finds no way around it), or brings a stranded car back onto its lane.
    A car that stands on its detour for 10 s (`kDetourGiveUpSteps`) gives it up. It backs up a little if it can,
    and it is stranded until it finds a new way. A car that waits that long for its turn to start a detour drops it too (#242).
    A car's lane is measured as its path. The path moves to the side where a building, a garden wall or the city edge
    comes closer than half a car plus `kSolidClearance` (0.3 m), by up to `kMaxSolidPush` (2 m), so cars do not scrape it
    (`clearOfSolids()` in `routes.hpp`, #260). The path's ends never move. To count the city's lane and turn paths that
    still come that close, run `haganav_tests --no-skip --test-case="*close to a building*"`.
    Two AI cars that block each other for good (a knot, `kKnotWaitSteps`) untie it: one backs up out of the other's way.
    A knot is two cars that wait for each other, or a car that waits in front of a stuck AI car.
    In the first kind, the car with the lower index tries first, then the other. In the second, the stuck car backs up.
    A car that waits behind a stuck car is not in a knot. It drives around the stuck car.
    A car that backs up stops if someone comes up behind it.
    Its center ends within `kYieldLaneError` (1 m) of its lane, or no farther off than it was.
  - No two AI cars that are not stranded touch ("AI cars N and M crashed").
    A car is excused for 3 s (`kCrashExcuseSteps`) after the player or the player's car touches it.
    An excused AI car passes its excuse to every AI car it touches, but only the time it has left.
    So every excuse in a pile-up ends at most 3 s after the player's last touch. Two excused cars that keep touching
    do not renew each other (#253). If they still touch then, it is a crash.
    But a touch that an excuse covers keeps that excuse while both cars stand still (#256). The player's car can shove
    a waiting queue together, or two cars head-on, and leave them pressed. The touch's time runs down only while
    one of the two cars moves: one step for each step faster than `kCarStopSpeed`, and one step for each 8.3 mm
    of a slower push. So a car that drives on and keeps pressing still crashes once that time runs out, even a slow one.
    A car that presses with the gas but cannot move the other car at all is not reported while the touch lasts.
    The time belongs to the touch, and no car passes it on.
    People on foot cannot push a car: not alone, not in a line or crowd (#237),
    and not the player through a pedestrian, or a pedestrian through the player (#239).
    But the player's car can squeeze a pedestrian into an AI car and shove it into the next one.
    So a pedestrian whom the moving player's car touched in the last 0.5 s (`kPlayerHitExcuseSteps`) counts as the player.
    Their touch excuses a car for 3 s too. A touch from any other pedestrian excuses nothing.
    The player's car can also shove a car that nobody drives (a parked car, or a car the player left) into an AI car (#258).
    So such a car counts as the player's car for 0.5 s (`kPlayerPushExcuseSteps`) after the moving player's car touches it.
    Its touch excuses an AI car for a fresh 3 s. An AI car never counts this way. The player's touch excuses it, and it passes on only the time it has left.
  - AI cars take turns at a sharp bend of a narrow street (#255). There the lanes lie closer than `kConflictGap` (2.4 m),
    so two cars have no room to pass. A bend that turns more than `kBendZoneDegrees` (20°) gets a bend zone (`junctions.hpp`),
    inside a lane or at a node with two arms. The junction rules make the cars take turns there.
    A car waits at its stop line, 12 m from the bend, while a car comes round the bend the other way.
    A bend zone acts like a junction zone in every other way too. No new AI car appears within 14.2 m of a bend's center.
    Rule 2 of `junctions.hpp` (the way out must be clear) holds a car at its stop line while any car slower than 2 m/s
    stands on its way through the bend, or up to 8 m past it. A parked car or a car the player left counts too.
  - A car that stands still for good near a junction or bend zone does not close its lane (#246).
    A detour (to pass a still car, or to bring a stranded car back) may run into the zones the car is about to cross.
    The car then waits where it stands and asks the junction rules with its detour's track.
    It drives only once the rules let it in, so no car that crosses its way is in the zone with it.
    A car on a detour counts as in the way of another car when their tracks come closer than `kDetourConflictGap` (2.9 m).
    Two cars on lanes need only `kConflictGap` (2.4 m).
    A held car may plan a detour too. A car that rule 2 holds because a still car stands on its way out drives around that car.
    A detour into a zone needs room on its way out (rule 2). If its way out fills while it waits, the car gives the detour up.
    Before a car starts a detour, a forecast of its whole way must fit past everything that stands still for good.
    The forecast may also stray at most `kMaxDetourSwing` (1.1 m) from the path. The real car swings a little wider.
  From the default start, a run of a full cycle must touch a wall on foot and drive a car.
  Otherwise it fails with "the player never touched a solid in a full script cycle"
  or "the player never drove in a full script cycle". In a city with AI lanes, it must also see an AI car,
  or it fails with "no traffic in a full script cycle". With `--player-at`, `main()` prints a note instead.
- Headless mode prints one line: `HEADLESS_RESULT`, then JSON. The JSON holds `ok`, the frame counts,
  `wall_contact_frames` (steps on foot that touch a solid), `drive_frames` (steps in a car),
  `pedestrians` and `traffic_cars` (active at the end) with their `peak_` counts,
  the final `"camera":[x,y]` and `"player":[x,y]`, the test-scene `"crate"` (or `null`), and the `violations`.

### Tests

- Every new piece of `src/core/` logic gets doctest tests in `tests/`.
- Tests must be fast (the whole suite under a few seconds) and need no window or GPU.
- Name test files after the code they test: `tests/test_fixed_timestep.cpp`.

### Comments

- Write comments for the reader who is learning C++. Explain *why*, not *what*.
- Short, plain English sentences.

## Writing style (docs, issues, PRs, commits)

- Short, simple, clear English sentences.
- One idea per sentence. Active voice.
- Use technical terms when needed. Explain unfamiliar ones briefly.

## Workflow

### Issues

- Work is tracked in GitHub Issues, grouped by GitHub Milestones (one per game milestone).
- The `planner` agent breaks a milestone into small issues. Each issue fits in one PR.
- Every issue has: a short goal, **acceptance criteria** as a checklist, and labels.

### Labels

| Label | Meaning |
| --- | --- |
| `type:feature` | New game behavior |
| `type:bug` | Something is broken |
| `type:infra` | Build, CI, tooling, agents |
| `type:tools` | Python tools and the map pipeline |
| `area:core` | `src/core/` logic |
| `area:render` | Drawing and camera |
| `area:physics` | Box2D and collision |
| `area:map` | City import and map data |
| `status:ready` | Planned and ready to pick up |
| `status:in-progress` | An implementer is on it |
| `status:blocked` | Waiting on another issue |
| `agent:planner`, `agent:implementer`, `agent:reviewer`, `agent:playtester` | Which agent made or owns it |

### Branches and PRs

- Never push directly to `main`. A hook blocks it (see [Merging](#merging)).
- One issue → one branch → one PR.
- Branch name: `<issue-number>-<short-slug>`, for example `12-fixed-timestep`.
- Use a git worktree per issue so agents can work in parallel: `git worktree add ../haganav-12 -b 12-fixed-timestep`.
- Keep PRs small. Under about 400 changed lines of code is a good target.
- Commit messages: imperative mood, short subject line ("Add fixed timestep loop").

### PR rules

Every PR description has these sections (the template is in `.github/pull_request_template.md`):

1. **What** — what the PR changes, in a few sentences.
2. **Why** — `Closes #N`.
3. **How it was tested** — commands run and their results.
4. **C++ lesson** — a short section. It explains *one* C++ (or C) concept this PR uses, in plain language, with a tiny example from the PR. The user is learning C++. Make it clear and friendly.

### Merging

The user does not review. A PR is merged when **both** hold:

1. CI is green (all required checks pass).
2. The `reviewer` agent approved it.

All agents share one GitHub account, so GitHub's own "Approve" button does not work for self-made PRs.
The reviewer instead posts a PR comment. Its first line is one of:

- `REVIEW: APPROVED <head-sha>`. The SHA is the PR's head commit when the reviewer approved it.
  Get it with `gh pr view <N> --json headRefOid --jq .headRefOid`. The full SHA or a prefix of at least 7 characters works.
- `REVIEW: CHANGES REQUESTED`

A plain `REVIEW: APPROVED` with no SHA does not count.
A new push changes the head SHA, so it needs a new approval.

The repo has been public since 2026-12-04. GitHub branch protection is not turned on yet.
So a Claude Code `PreToolUse` hook (`tools/hooks/guard_git.py`) enforces the rules for every agent:

- It blocks `git push` to `main`. For a bare `git push` or `git push origin HEAD`, it finds the
  current branch in the folder the command runs in. It follows `cd` and `git -C` on the same line.
- It blocks `gh pr merge` unless the `build-test`, `asan`, `lint`, and `python` checks all passed
  and the newest `REVIEW:` comment is `REVIEW: APPROVED <sha>` for the PR's current head commit.
- It blocks `gh pr merge --admin` and `gh pr merge -R/--repo`. Run the merge inside the repo's folder.
- It is fail-closed. If it cannot tell whether a command is safe, it blocks it.

Its tests are in `tools/tests/test_guard_git.py`. Run them with `python -m pytest tools -q`.

Never work around this hook. Public repos can use branch protection on the free plan.
When it is turned on for `main`, require the same four checks.
Require a pull request before merging, but with zero required approvals.
All agents share one GitHub account, so no agent could give that review.
Also turn on "Do not allow bypassing the above settings".
All agents use the owner's admin account, and admins can bypass protection by default.
Without this setting, the protection would not stop an agent.
Keep the hook too. It also checks the `REVIEW: APPROVED <sha>` comment.

Merge with a squash merge and delete the branch:

```
gh pr merge <N> --squash --delete-branch
```

If the reviewer requests changes, the implementer fixes them and asks for a new review.

### Definition of done for a milestone

- All issues in the GitHub Milestone are closed.
- `main` is green in CI.
- The `playtester` agent ran the game headless with no crashes or invariant failures.

## Milestones

- **M1. Skeleton** — CMake project, window, fixed-timestep loop, top-down 2.5D camera, test buildings, headless mode, CI.
- **M2. City import and render** — Python OpenStreetMap pipeline for Rosh HaAyin. Roads, buildings, land use, road graph, Hebrew street names. Load and draw the map.
- **M2.5. City look and feel** — make the city match the approved target in [`docs/art-direction.md`](docs/art-direction.md):
  a close straight-down camera, muted and gritty textures, roofs, sun shadows, trees and props, a color grade, and the street-name HUD with a minimap.
- **M3. Player on foot with collision** — the player walks and runs on foot and collides with buildings and props.
  The camera follows the player. `--player-at` and the headless player checks come with it.
- **M4. Cars** — cars and driving. Parked cars stand along the streets.
  The player walks up to one and gets in, which steals it. They drive anywhere in the city and get out.
  Cars hit buildings, garden walls, other cars and the player. Trunks and poles do not stop a car: it drives through
  trees, palms and street lamps. No cash and no police risk yet.
- **M5. Traffic and pedestrians** — AI cars on the road graph, people on sidewalks.
- **M6. Weapons, health and cash** — cash in shekels shows in the HUD. It moved here from M4.
- **M7. Wanted level and police chase**.
- **M8. Polish** — sound, day and night.

Every rendering change follows `docs/art-direction.md`.

## Map pipeline (milestone 2 onward)

- Lives in `tools/`. Written in Python 3.12.
- Must be **city-agnostic**. A city is a config entry (name, bounding box or OSM relation), not code.
- Steps: download OSM data from Overpass → project lat/lon to local meters → write a game map file to `data/`.
- The map file holds: roads with width by highway type, building footprints with estimated heights, land use, a road graph for AI traffic and police, and Hebrew street names.
- Cache raw downloads in `tools/.cache/` (git-ignored). Be polite to Overpass: one request per city, with a timeout.
