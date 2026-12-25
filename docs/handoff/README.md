# Handoff: work on Haganav moves to a MacBook

Written on 2026-12-25 by the Claude Code session on the Windows PC.
That session has stopped all its work. It will not push to this branch again.

This folder is temporary. Delete it (`git rm -r docs/handoff`) before you open the PR for #246.

Read `CLAUDE.md` first. Its rules all still apply. This file only adds what is not written there or in GitHub.

## What to do, in order

1. Check the two traps below.
2. Fix the GitHub issues listed below.
3. Make the game build on macOS.
4. Finish #246, which is this branch.
5. Go on with the other M5 issues.

## Two traps on a Mac

**The merge guard can turn off without a warning.**
`.claude/settings.json` runs its hooks with the command `python`. Many Macs only have `python3`.
Then the hook command fails, and Claude Code does not block anything.
`guard_git.py` would no longer stop a push to `main` or an unapproved merge.
Run `python --version` in the shell that starts Claude Code. It must print 3.12 or newer.
Then run `python -m pytest tools -q`. On Windows, 198 tests passed.

**The numbers from Windows may not match a Mac.**
The simulation gives the same result each time on one machine. Nobody has compared two platforms.
Another compiler and an ARM processor can round numbers in another way.
Then the traffic plays out differently, and a crash at "frame 155" may come at another frame or not at all.
Compare "before" and "after" runs only on the same machine.
Do not call a bug fixed because its Windows run passes on the Mac.

## GitHub issues to fix

Nothing was changed on GitHub for these three points. Please do them.

### 1. Reopen #269

GitHub closed #269 when PR #271 was merged. That was a mistake. The bug is not fixed.
PR #271 lists #269 as a closing issue, but its text says "#269 stays open".
The start -500,100 passes now only because the traffic plays out another way.
The lane and turn paths at that bend (-654.8, 116.1) did not change.

### 2. File a new issue: AI cars crash in the north-east

These are release runs of 36000 frames: `--player-at X,Y --headless --frames 36000`.
"Before" is main fa2dfad. "After" is PR #271, which is now main b08d173.

| Start | Before | After |
| --- | --- | --- |
| 1602,2436 | frame 155: AI cars 3011 and 3020 crashed | the same crash |
| 1325,1594 | frame 2261: AI cars 3010 and 3024 crashed | frame 2229: AI cars 3006 and 3009 crashed |
| 1252,2492 | frame 29213: AI cars 3032 and 3034 crashed | passes, with 7537 contact steps |
| 873,1832 | frame 1319: AI cars 3003 and 3022 crashed | passes |
| 1428,2414 | frame 5174: AI cars 3024 and 3036 crashed | passes, with 3824 contact steps |
| 1155,2491 | frame 2558: AI cars 3010 and 3022 crashed | passes, with 300 contact steps |
| 971,2546 | passes | passes |
| 659,2437 | passes | passes |

The two failures that remain were run again on main b08d173. Both failed again.
In both, neither car is stranded, on a detour or excused. Both crashes are outside every zone.

- **1602,2436:** the cars are at (1691.2, 2375.8) and (1687.5, 2378.6), on lanes 6254 and 6255 (road 2752, 6.5 m wide).
  PR #271 did not move the lanes there. They are 2.25 m apart. So this crash has another cause, still unknown.
- **1325,1594:** the cars are at (1328.7, 1609.7) and (1329.0, 1605.3), on lanes 5977 and 5978 (road 2664, 6.5 m wide).
  PR #271 moved a lane there. The gap between the two lanes fell from 2.25 m to 0.55 m. See point 3.
  But main crashed near this start before PR #271 too, at another frame and with other cars.

### 3. File a new issue: moved lanes come too close to the oncoming lane

`clearOfSolids()` (PR #271) moves a lane's path away from a building or a wall.
It does not check the oncoming lane. 65 lanes moved.
38 of them now pass closer than 1.8 m to the oncoming lane's path. A car is about that wide.
Before, the gap was at least 2.25 m. The worst gap is now 0.25 m (lanes 6164 and 6255).
Five of these spots lie in a junction or bend zone, where cars take turns.
The other 33 lie outside every zone, all in the north-east (y > 1500).

Acceptance: two cars that meet at such a spot never touch, with a test.
Ideas: a zone where cars take turns, or a smaller move that leaves room for the oncoming car.

### For all three

- Labels for a new issue: `type:bug`, `area:core`, `status:ready`. Milestone: "M5. Traffic and pedestrians".
- Add each new issue to the "Depends on" line in #201. #269 is already there.

## Make the game build on macOS

Nobody has built this project on a Mac yet. This needs its own issue, branch (from `main`) and PR.
CI must stay green, so the Windows presets must keep working as they are.

What I found by reading the code. None of it was tested on a Mac:

- `CMakePresets.json`: the hidden `base` preset sets the compiler to `cl`, which is Microsoft's compiler.
  Every preset inherits it. Add macOS presets that use Apple clang.
- `CMakeLists.txt`: `HAGANAV_ASAN` stops with an error on anything but MSVC. Clang uses `-fsanitize=address`.
- `cmake/Warnings.cmake`: it has a branch for other compilers (`-Wall -Wextra -Wpedantic -Werror`).
  Nobody has ever compiled our code with it. Expect new warnings, and they count as errors.
- `src/core/options.cpp`: `std::from_chars` reads a `float`. Older Apple standard libraries do not have that.
- `std::format` is used in four files. With numbers like 1.5, it may need a newer macOS deployment target.
- The shaders use `#version 330`. macOS should run them, but look at a screenshot to be sure.
- `tools/llvm_tools.py` looks for clang-format and clang-tidy on PATH, after the `CLANG_FORMAT` and `CLANG_TIDY`
  variables. CI pins them: `python -m pip install clang-format==22.1.3 clang-tidy==22.1.8`. Use the same versions.
- `README.md` and `CLAUDE.md` only have Windows commands. Add the macOS commands.

CI runs on Windows only. So every PR from the Mac is still built and tested with MSVC before a merge.

Done means: on the Mac the debug build works, all unit tests pass, `--headless --frames 3600` prints `"ok":true`,
a screenshot looks right, and all four CI checks are green.

## Finish #246 (this branch)

**Goal:** an AI car gets past a car that stands still for good, even close to a junction or a bend.

**State:** the code, new tests and the `CLAUDE.md` text are written (commit db056c1).
There is no PR and no review yet. Main b08d173 is merged in (commit 28c2b51).

**Tested on db056c1, before main was merged in:**

- The unit tests passed in the debug build.
- All 13 long runs passed. This table shows AI-car stands of over 60 s.
  "Before" is main fa2dfad.

| Start | Before: stands, seconds | After: stands, seconds |
| --- | --- | --- |
| 400,100 | 5, 514.5 | 0, 0 |
| -600,100 | 24, 2981.4 | 30, 3275.9 |
| 100,-300 | 29, 5654.1 | 37, 6842.2 |
| 250,0 | 4, 672.6 | 7, 795.9 |
| -300,0 | 5, 869.4 | 5, 869.4 |
| 150,300 | 2, 172.9 | 2, 172.9 |
| -500,100 | crash at frame 32600 (#269) | 5, 479.8 |

The other six starts had no long stands: default, -156.8,134.7, 0,0, 100,0, -400,300 and 110.2,-57.0.

So the fix clears 400,100, the start that #246 blocked in the triage. But three starts got worse.
Nobody has checked why. It may be other known bugs in a new course of traffic, or a side effect of this fix.
Find out before you ask for a review.

**Not tested:** the merged commit 28c2b51. Its release build worked. Its debug build was cut off,
and no tests and no long runs were done on it.

**Left to do:**

1. Merge the macOS build PR into this branch once it is on `main`.
2. Run the unit tests, the format check and clang-tidy.
3. Run the 13 starts on `main` and on this branch, both on the Mac. Explain the starts that got worse.
4. Delete this folder, open the PR, and get a review.

**The stand counter:** `stand-counter.patch` makes headless mode print each stand of over 60 s and a total.
Apply it with `git apply docs/handoff/stand-counter.patch`. It changes `src/main.cpp`. Never commit that change.
Copy the patch out of the repo before you delete this folder.

## The rest of M5

M5 is traffic and pedestrians. The order below puts the bugs that block the most traffic first.
`stand-triage.md` has the details: 111 long stands on main 4d36687, each with its cause and issue.

1. #242, #252, #264, #249
2. #269 and the two new issues above
3. #250 and #243
4. #206 (small fixes from reviews), then #200 (docs), then #201 (the final playtest)

Then M5 can close.

Decisions the user already made for M5:

- The player cannot steal a car that an AI drives. That waits for M7.
- A car faster than 3 m/s knocks a person down. The person lies still for 3 s and gets up unhurt. No blood.
- No traffic lights. Junctions use give-way rules.
- 40 AI cars and 60 pedestrians.
- The game stays family-friendly.

Still open: should the rare long-run bugs stay in M5, or move to a later polish milestone, so M5 can close sooner?
The user has not answered. Until then they stay in M5.
Do not start M2.6 or M6 until the user asks for it.

## How the work ran

- One implementer agent per issue, in its own worktree. It opens the PR and stops when CI is green.
- Then a separate reviewer agent checks the PR.
- The main session merges, from the main checkout, after the four checks and `REVIEW: APPROVED <head sha>`.
- If `main` moves while a PR is open, merge `origin/main` into the branch. Do not rebase. Then ask the same reviewer again.
- Small review remarks go to #206, doc remarks to #200, playtest remarks to #201.
