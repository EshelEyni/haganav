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

// An extra invariant check. It gets the world and the frame number, and
// returns the broken rules (empty when all is well). Tests use it to break
// an invariant on purpose; later milestones can add their own rules.
using ExtraCheck = std::function<std::vector<std::string>(const World&, std::uint64_t frame)>;

// Runs `frames` fixed simulation steps with scripted input and checks the
// world invariants after every step. `extraCheck`, when set, runs after the
// world's own checks. Stops at the first frame with a broken invariant.
[[nodiscard]] HeadlessReport runHeadless(World& world, std::uint64_t frames,
                                         const ExtraCheck& extraCheck = {});

// One line of JSON. Agents and CI read it.
[[nodiscard]] std::string toJson(const HeadlessReport& report);

} // namespace haganav::core
