#pragma once

#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/world.hpp"

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace haganav::core {

// The outcome of a headless run.
struct HeadlessReport {
    std::uint64_t framesRequested = 0;
    std::uint64_t framesRun = 0;
    bool ok = true;
    std::vector<std::string> violations; // empty when ok
    // The frames that ended with the player on foot touching a solid (see
    // kWallContactMargin). A run with none never tested "not inside a solid".
    // Frames in a car do not count: that check is for the player on foot.
    std::uint64_t wallContactFrames = 0;
    Vec2 finalCameraFocus;
    Vec2 finalPlayerPosition;
    std::optional<Vec2> finalCratePosition; // empty in city mode
};

// The scripted input for a given frame, so headless runs exercise the input
// path and the collisions. Each cycle of kScriptCycleFrames does this:
// - walk a square: 2 s east, north, west, then south;
// - run the same square, so each side is twice as long;
// - run one way for 3 s, then back for 3 s. The way turns each cycle:
//   north, west, south, then east. In most places one of them pushes the
//   player into a building or the city edge for a while.
// It also zooms in or out once every few seconds.
[[nodiscard]] InputState scriptedInput(std::uint64_t frame);

// How long one cycle of scriptedInput() is, in frames: 22 seconds.
inline constexpr std::uint64_t kScriptCycleFrames = std::uint64_t{22} * kSimHz;

// How close the player must come to a solid for a frame to count as a wall
// contact, in meters. A wall stops the player at its surface, or a few
// millimeters in (see kSolidOverlapTolerance in world.hpp). So 2 cm catches
// every frame where a wall stops the player, or where the player slides
// along it, and nothing much farther away.
inline constexpr float kWallContactMargin = 0.02F;

// An extra invariant check. It gets the world and the frame number, and
// returns the broken rules (empty when all is well). Tests use it to break
// an invariant on purpose; later milestones can add their own rules.
using ExtraCheck = std::function<std::vector<std::string>(const World&, std::uint64_t frame)>;

// Runs `frames` fixed simulation steps with scripted input and checks the
// world invariants after every step. `extraCheck`, when set, runs after the
// world's own checks. Stops at the first frame with a broken invariant.
// It also checks:
// - the world's invariants once before frame 0, so a player that starts
//   inside a solid fails at once (the first step could push it out);
// - when `requireWallContact` is true, that the player touched a solid at
//   least once in a run of a full script cycle. From the default start, the
//   first cycle reaches a wall. A run with no contact did not really test
//   the collisions. A start the user picked (--player-at) may be far from
//   any wall, so main() turns the rule off for it.
[[nodiscard]] HeadlessReport runHeadless(World& world, std::uint64_t frames,
                                         const ExtraCheck& extraCheck = {},
                                         bool requireWallContact = true);

// One line of JSON. Agents and CI read it.
[[nodiscard]] std::string toJson(const HeadlessReport& report);

} // namespace haganav::core
