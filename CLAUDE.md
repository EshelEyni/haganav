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
| `src/core/` | Pure game logic. **No raylib.** Box2D is allowed. Everything here is unit-testable. `traffic/` holds the AI cars, `people/` the pedestrians, and `combat/` the rules for the gun, health, cash, weapon spots and clinics. The code of `World` that uses those rules is in `world_combat.cpp`. |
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
ctest --preset mac-debug --parallel 4   # about 100 s; mac-release takes about 10 s
build/mac-debug/haganav --headless --frames 600
```

Each test file is its own CTest entry, on every system. So `--parallel 4` runs four files at once.
Without it, `mac-debug` takes about 6 minutes, and `mac-release` about 30 s.
To run one file, name it: `ctest --preset mac-debug -R 'test_cash$'`. Without the `$`, it also runs `test_cash_spot`.
Three slow files are split into parts, by the `parts_of_` lists in `tests/CMakeLists.txt`.
Tests with the label `slow` read the whole city. The `debug` and `mac-debug` presets skip them.

The same run ends a little differently on Windows and on a Mac. The likely cause is rounding in their math libraries.
A debug and a release build on a Mac also differ. So compare "before" and "after" runs only on one machine and one preset.
A bug that shows at frame N on Windows may come at another frame on a Mac, or not at all.

Game controls (keep this list in step with `src/game/window_app.cpp` and the README):

- `WASD` or the arrow keys walk. Hold Left `Shift` to run.
- `E` gets into a car next to the player, but never into a car that an AI drives. In a car, `E` gets out, but only below 2 m/s.
- In a car, `W` or `Up` is the gas. `S` or `Down` brakes, and then reverses. `A`/`D` or `Left`/`Right` steer.
- In a car, hold `Space` for the handbrake. In a fast turn the rear slides out, and the car drifts. Let go, and the tires grip again.
- On foot with the gun, the left mouse button shoots at the cursor, and `F` shoots the way the player faces. Hold either one to keep firing.
  A quick click still counts for up to 0.5 s (`kClickMemorySteps`), while the player turns or the gun waits for its next shot.
  In a city, an aim ring replaces the arrow cursor while the player holds the gun on foot.
- On foot, `B` buys the gun or ammo at a weapon spot (within 1 m).
- To pick up cash, walk over it. It needs no key.
- The mouse wheel zooms.
- `F2` turns the color grade on or off.
- `F3` turns the debug view on or off. That is the free camera and the debug text together: the frame rate, the tick count and a list of keys.
  In the free camera, `WASD` and the arrows pan the camera, and the player stands still. `E`, `B` and the gun do nothing, and a car gets no gas, steering or handbrake.
- `Esc` quits.

Agents place the player, take screenshots, and measure frame times with these options:

- `--player-at X,Y` starts the player at a ground point, in map meters (x east, y north).
  If that spot is inside a solid, the player starts at the closest free spot, and the game prints a note.
  Without it, a city starts the player on a sidewalk near its center.
- `--armed` starts the player with the gun and full ammo (300 shots). Without it, the player must buy the gun.
- `--screenshot PATH` opens a hidden, unfocused window, saves one frame as a PNG, and quits.
  It never shows the debug text or the aim ring, not even with `--look-at`.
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

On a Mac, run them with `.venv/bin/python` and `--build-dir build/mac-debug`. clang-tidy reports 20 problems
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
- In a city, AI cars and pedestrians live in a ring around the camera focus (`spawn_ring.hpp`).
  At most `kMaxTrafficCars` (40) and `kMaxPedestrians` (60) are active. They appear out of view, and they leave far away.
  Only the first step, and the step in which the player wakes up at a clinic, also fill the streets in view (`refill()`).
  In the free camera, the wake-up fills nothing, because the camera stays where it is.
  The seeds are fixed (`kTrafficSeed`, `kPedestrianSeed`). The gun, the cash and the weapon spots have their own seeds
  (`kWeaponSeed`, `kCashSeed`, `kWeaponSpotSeed`). So a shot or a drop takes no random number from the people or the traffic.
  A run still changes once somebody runs away or dies.
- AI cars follow lanes through the road graph (`src/core/traffic/`):
  - Each car stops short of whatever is ahead of it (`gap.hpp`).
    A car that stood 15 s behind something that does not move leaves once it is out of view. So does a stranded car.
  - Cars take turns at junctions (`junctions.hpp`). A junction is a node where AI cars use three or more arms.
    An arm is a stretch of road between two nodes, with its lanes both ways. Two stretches that lead to the same next node
    are two arms (#286). Each junction has a zone. A car waits at its stop line, 4 m before the zone,
    until no car in the zone is in its way, and its way out has room. Main roads go first. Then it is first come, first served.
    A car from a minor road stops giving way to main roads after 8 s (`kJunctionWatchdogSteps`).
    A car that goes in commits: it never stops for these rules again. Another car goes in before a committed car
    that is still far only if it gets there 2.5 s earlier (`kFirstSeconds`, #276).
    A car does not wait for a committed car whose queue waits for it, if it can leave that car behind for good (#310).
    Otherwise both may stand for good. That is better than a crash. See "Queues" in `junctions.hpp`.
  - Cars take turns in the same way where two of them have no room to pass:
    - a bend of a narrow street: one corner of more than 15 degrees (`kBendZoneDegrees`), or a run of corners (#255, #274).
      For a run, 2 degrees are taken off for each meter of its length (`kBendEasyTurn`). So a run of 10 m must turn more than 35 degrees.
      At a node, only a bend that a car can turn through both ways counts.
    - a tight stretch, where two lanes lie closer than `kTightLaneGap` (2.2 m, #275).
    - two streets that cross on a bridge (#318). The map is flat, so those cars would meet.
    To list the last two kinds, run `haganav_tests --no-skip` with `--test-case="*close to the oncoming lane*"`
    or `--test-case="*lanes that cross on a bridge*"`.
    The rules are stricter in such a zone. See "Room to wait" and `JunctionZone::noPassing()` in `junctions.hpp`.
  - A detour (`detour.hpp`) takes a car around a car that stands still for good, or brings a stranded car back onto its lane.
    A car stands still for good if it is parked, if the player left it, if it is stranded,
    or if it stands behind such a car and finds no way around it.
    A detour through a zone waits for its turn there (#246). A car that waits for that turn, or stands on its detour,
    for 10 s (`kDetourGiveUpSteps`) gives it up (#242). If it was on its way, it is stranded until it finds a new way.
  - Two AI cars that block each other for good untie the knot: one of them backs up (`kKnotWaitSteps` in `traffic.hpp`).
  - Parked cars move the lanes of their street. So after a change to the map, to the parking rules or to `kCapSalt` in `parked_cars.cpp`,
    run `haganav_tests --no-skip` with `--test-case="*through a parked car*"` and with `--test-case="AI cars drive the whole city*"`.
- Pedestrians walk the sidewalks (`src/core/people/`). They wait at a crossing until no car is on it and none comes within 4 s.
  They dodge fast cars and the running player. A car that hits a person faster than `kCarKillSpeed` (10 m/s) kills them, whoever drives it.
  AI cars may kill people too. That is no fault, and no check reports it.
  From `kKnockSpeed` (3 m/s) to 10 m/s, the car knocks them down. They lie for 3 s and get up unhurt. A slower car only pushes.
  The player on foot never knocks anyone down, and never gets out of a car on top of a person.
- The gun (`src/core/combat/weapon.hpp`) fires 10 shots a second. A shot is a ray of 40 m (`kSmgRange`) from the player's center, not a flying bullet.
  Buildings, garden walls, trunks, poles, the city edge, cars and people stop it. It does nothing to a car.
  - The player turns to the aim first. A shot leaves only when they face it to within 0.2 radians (`kFireFacingSlack`).
    There are no shots in a car or in the free camera.
  - A person has 100 health, and a bullet takes 34 (`kBulletDamage`). So three bullets kill.
  - People within 30 m of the shooter, or within 10 m of the hit, run away along the sidewalks for 8 s (`kFleeSeconds`).
- A person with no health left dies at the end of the step (`World::removeDead()`):
  - Their slot is free again, and the ring fills it out of view. That happens after the traffic ran its rules.
    So an AI car still gets its excuse for a person whom the player's car threw into it, also if that person dies.
  - The dead person has no body in the physics world. Nothing bumps into them, and cars drive over the spot.
    They lie for 20 s, or until out of view. At most 20 lie there (`kMaxFallen`).
  - They drop ₪10 to ₪40, whoever killed them. The cash lies for 60 s, at most 30 drops at once (`kMaxCashDrops`).
    It lies 0.8 m from the feet (`kCashAside`), away from the body and never behind a wall. With no free spot, it lies at the feet.
    The player on foot picks it up within 1 m (`kCashReach`).
- The player starts with ₪200 (`kStartCash`). At a weapon spot, the gun with 60 shots costs ₪100, and 60 more shots cost ₪40.
  The gun holds at most 300 shots (`kMaxAmmo`), and only a whole pack is sold.
  There is about one spot for each 400 m square with sidewalks, and one is 10 to 30 m from the default start.
  Two spots are never closer than 200 m. A spot is not solid. The test scene has none.
- The player has 100 health. Only cars hurt the player:
  - On foot, a car that hits the player takes 5 points for each m/s above 3 m/s, at most once a second.
  - In a car, a crash takes 3 points for each m/s above 8 m/s (`crashDamage()`). A crash is measured by how much the car's velocity vector
    changes in one physics step. The pedals, the tires and the drag have done their part before that. So the brake never hurts.
  - After 10 s with no harm, 2 points a second come back.
- At 0 health the player lies down for 3 s (`kPlayerDownSteps`). Only the camera's controls work then. In a car, both pedals are down, so it stops.
  - Then, at the start of the next `update()`, the player wakes up at the closest clinic or hospital of the map (`World::wakeAtClinic()`).
    They have full health, no gun, and 20% less cash (rounded up). A car they sat in stays where it is.
    If the map has none, they wake up at the default start.
  - The view goes dark in the last 0.5 s before the move, and clears in the 1 s after it. A notice shows for 4 s.
    All of this counts simulation steps (`src/core/hud/clinic_notice.hpp`).
- Headless mode (`--headless --frames N`) runs N sim steps with no window. It must not call raylib.
  It checks world invariants and exits non-zero if any break.
  The player follows a fixed script, `scriptedInput(frame, world)`. One cycle (`kScriptCycleFrames`) is 47 s:
  - On foot, 22 s: walk a square, run a square, then run out one way and back.
    The run out often hits a wall. Each cycle runs out a different way.
  - Seek, 6 s: run to a parked car by the shortest free way, around solids and AI cars that stand still (`nextSeekPoint()`).
    With no free way within `kSeekReach` (150 m), run straight at the nearest parked car.
    Press E once a car is within `kEnterRange` (1.5 m).
  - Drive, 10 s: full throttle, a hard right turn at speed (the car slides), 1 s more of that turn with the
    handbrake pulled (the car drifts), the brake (it stops, then reverses), and the gas with a hard left turn.
    The car often hits a wall. A player still on foot keeps seeking.
  - Stop, 3 s: both pedals, and E. The game lets the player out once the car is slower than `kMaxExitSpeed` (2 m/s).
  - Shoot, 6 s: stand still, fire for 1 s, rest for 0.5 s, four times. Aim at the closest person within `kScriptAimReach` (35 m)
    with a free line. With nobody there, fire the way the player faces. A player still in the car does the same as in "Stop".
    The script never buys a gun. So when this part starts, `runHeadless()` gives the gun and 60 shots to a player with fewer than 60 shots.
  The script only reads the world (is the player in a car, where are the cars and the people, what is in the way). So it stays deterministic.
  CI runs 3600 frames (60 s), so every CI run does one full cycle.
  After every step, headless mode checks the player on foot:
  - It is never inside a solid. The player may sink up to `kSolidOverlapTolerance` (5 cm) into a wall. Box2D sweeps the walking or running player along its path (`kPlayerSafetyFactor`), so it really stops about 5 mm in. Anything deeper fails.
  - It never moves faster than a run (`fasterThanRun()`), measured by the distance it moved in the last step.
    A moving body (a car, a pedestrian or the crate) may push the player faster. After a push from a nearby moving body,
    the player may move at a run plus the push speed, for 1 s (`kPushMemorySteps`).
    A gap too narrow for the player once threw it out faster than a run (#266). So `CollisionMap::closeNarrowGaps()` fills
    each gap narrower than `kNarrowGapWidth` (0.92 m) between two nearly parallel faces. The fill is solid, and it is not drawn.
    With `--player-at` in such a gap, the player starts at the closest free spot.
  - The player's controls never ask for more than a run ("player controls ask for more than a run").
    They get the same push allowance, because after a push they start from the pushed speed.
  - It stays inside the play area, and its walk cycle stays in range.
  While the player drives, the on-foot checks are skipped. The player's position is then the car's,
  and the car checks cover it. The player is on foot with its body on, or in exactly one existing car with its body off.
  After every step, headless mode also checks each active car. An inactive traffic car is out of the world, and its body is off:
  - It stays inside the play area, and its position and heading are finite.
  - It is never inside a solid. Its box, made `kSolidOverlapTolerance` smaller on every side, must not touch one.
    Only buildings, garden walls and the city edge count. Trunks and poles do not, because a car drives through them
    (`SolidFilter::CarBlockers`).
    Box2D sweeps a moving car along its path (`kCarSafetyFactor`). The sweep needs Box2D's contact recycling off,
    and the `PhysicsWorld` constructor turns it off. The sweep misses a car that turns against a wall's corner,
    and a car that another car rams into a wall (#287). So after each step, `Cars::afterStep()` moves a car that is more than
    `kCarMaxSink` (1 cm) inside a solid back out, by at most `kCarMaxPushOut` (0.5 m).
  - It never moves faster than `kCarTopSpeed` + `kCarSpeedTolerance` (30 + 3.5 m/s), measured by the distance it moved in the last step.
  - It never sinks into a person by more than `kCarOverlapTolerance` (5 cm)
    ("a car sinks into the player", "a car sinks into pedestrian N").
    Every car is a Box2D bullet, so Box2D sweeps a fast car against moving bodies too. It stops at a person's side.
    Box2D does not sweep a bullet against another bullet, so car against car is not swept.
    The sweep misses a person who moves into the car's way in the same step (#294, #302). So `Cars::stopAtPeople()` then moves
    a car that ended more than `kPersonRestDepth` (2 cm) inside a person back along its path.
    The player's car can push a person deep into another car. So for `kPlayerHitExcuseSteps` (0.5 s) after the moving
    player's car touches a pedestrian, only the player's car counts for them.
    This check has a blind spot: it cannot see a hit that kills, because the person is gone before the check. Slower hits are still checked.
  In a city, headless mode also checks the AI cars:
  - At most `kMaxTrafficCars` are active.
  - None is more than `kTrafficDespawnSlack` (30 m) past the despawn distance ("AI car N is past the despawn ring").
  - A car that is not stranded stays within `kMaxLaneError` (1.5 m) of its lane ("AI car N left its lane").
    A car that touched something in its last 2 s of driving is excused until it is back on its lane. The 2 s only count
    while the car moves. So a car that is pushed while it waits is still excused when it drives off.
    A car on a detour is measured from its detour.
    A car's lane is measured as its path. The path moves to the side where a building, a garden wall or the city edge
    comes closer than half a car plus `kSolidClearance` (0.3 m), so cars do not scrape it (`clearOfSolids()` in `routes.hpp`, #260).
    It moves by up to `kMaxSolidPush` (3.5 m), but never off the street. The ends of a lane move too, together with
    the turns that meet there (#289). To count the city's lane and turn paths that still come that close,
    run `haganav_tests --no-skip --test-case="*close to a building*"`.
  - No two AI cars that are not stranded touch ("AI cars N and M crashed").
    Boxes within `kTrafficTouchMargin` (1 cm) count as touching.
    A crash that the player started is excused. `kCrashExcuseSteps` in `traffic.hpp` explains these rules:
    - A car is excused for 3 s (`kCrashExcuseSteps`) after the player or the player's car touches it.
      A pedestrian counts as the player for 0.5 s after the moving player's car touches them (`kPlayerHitExcuseSteps`).
      So does a car that nobody drives (`kPlayerPushExcuseSteps`, #258). A touch from any other pedestrian excuses nothing.
    - An excused AI car passes its excuse to every AI car it touches, but only the time it has left (#253).
      So every excuse in a pile-up ends at most 3 s after the player's last touch.
    - But a touch that an excuse covers keeps that excuse while both cars stand still (#256). Its time runs down only while
      one of the two cars moves. So a car that drives on and keeps pressing still crashes, even a slow one.
      A car that presses but cannot move the other car at all is not reported while the touch lasts.
    - A hit excuses a car, or passes an excuse on, even if Box2D parts the two again inside the same step (#283). A near miss does not.
    - People on foot cannot push a car, not even in a crowd or through each other (`Cars::limitApproaches()`, #237, #239).
  And it checks the pedestrians:
  - At most `kMaxPedestrians` are active. Each one stays inside the play area, and never inside a solid
    (the same 5 cm as for the player).
  - Their controls never ask for more than `kPedestrianRunSpeed` (4.5 m/s) ("controls ask for more than a run").
  - A person who walks, waits or crosses stays within `kSidewalkReach` (0.8 m) of the sidewalk lines and crossings
    ("pedestrian N left the sidewalk"). A person who was pushed in the last 2 s (`kPushedMemorySteps`) is excused.
  - None is more than `kDespawnSlack` (10 m) past the despawn distance ("pedestrian N is past the despawn ring").
  - An active person has health above 0 and at most 100 ("pedestrian N is dead but still walks").
  - At most 20 dead people lie on the street, all inside the play area
    ("too many fallen people", "a fallen person is outside the area or not finite").
  In a city and in the test scene, it checks the gun, the cash and the player's health:
  - Two shots are at least 6 steps apart (`kShotSteps`) ("the gun fires too fast").
  - Ammo is from 0 to 300, and there is none without a gun ("ammo is out of range").
  - At most 10 cm of a shot's path lies inside a solid (`kShotSolidTolerance`) ("a shot goes through a solid").
    Box2D stops the shot, but the `CollisionMap` measures it. So two separate systems must agree.
  - The cash is never below 0. It is the start cash, plus what was picked up, minus what was spent and what the clinic took
    ("the cash does not add up").
  - At most 30 drops of cash lie on the ground, and none has its center inside a solid or outside the play area ("dropped cash is out of reach").
  - The player's health is from 0 to 100 ("player health is out of range"),
    and the player lies down for at most 3 s ("the player lies down too long").
  - In the step of the move to a clinic, the player is clear of solids, cars and people ("player woke up in a solid").
  From the default start, a run of a full cycle must touch a wall on foot, drive a car and fire the gun. Otherwise it fails with
  "the player never touched a solid in a full script cycle", "the player never drove in a full script cycle"
  or "the player never fired in a full script cycle".
  In a city with sidewalks it must also see a pedestrian, and in a city with lanes for AI cars it must see an AI car.
  Otherwise it fails with "no pedestrians in a full script cycle" or "no traffic in a full script cycle".
  With `--player-at`, `main()` prints a note instead.
- Headless mode prints one line: `HEADLESS_RESULT`, then JSON. The JSON holds `ok`, the frame counts,
  `wall_contact_frames` (steps on foot that touch a solid), `drive_frames` (steps in a car),
  `pedestrians` and `traffic_cars` (active at the end) with their `peak_` counts,
  `knockdowns` (times a car knocked a person down, without the deaths), `traffic_contacts` (steps that end with two AI cars touching, excused or not),
  `junction_timeouts` (times the 8 s junction rule let a car in),
  `shots_fired`, `people_hit` (shots that hit a person), `kills` (everyone who died, by a shot or by a car),
  `kills_by_ai_cars` (it also counts an AI car that somebody shoved into a person. No check fails on it, but a jump is a sign that the traffic broke),
  `cash` and `player_health` (at the end), `clinic_visits` (times the player woke up at a clinic),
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
- **M6. Weapons, health and cash** — the user decided on 2026-12-26 (#334): people can die, and a small dark stain lies under a dead person.
  There is one weapon, a submachine gun. The player buys the gun and its ammo for shekels at marked spots. People who die drop cash.
  Every car kills above 10 m/s, and cars can hurt the player. With no health left, the player wakes up at a clinic.
  Cash in shekels shows in the HUD. It moved here from M4. There are no police yet.
- **M7. Wanted level and police chase**.
- **M8. Polish** — sound, day and night, and the rarer traffic bugs that M5 left open.

Every rendering change follows `docs/art-direction.md`.

## Map pipeline (milestone 2 onward)

- Lives in `tools/`. Written in Python 3.12.
- Must be **city-agnostic**. A city is a config entry (name, bounding box or OSM relation), not code.
- Steps: download OSM data from Overpass → project lat/lon to local meters → write a game map file to `data/`.
- The map file holds: roads with width by highway type, building footprints with estimated heights, land use, a road graph for AI traffic and police, Hebrew street names, and the clinics and hospitals (`places`).
- `python -m mapgen --city rosh-haayin --places-only` (run it in `tools/`) updates only the clinics and hospitals of an existing map file. The roads and buildings stay as they are.
  It uses the download in `tools/.cache/` again if there is one. Add `--refresh` to get new data.
- Cache raw downloads in `tools/.cache/` (git-ignored). Be polite to Overpass: one request per city, with a timeout.
