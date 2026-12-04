#pragma once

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
    std::optional<Vec2> finalCratePosition; // empty in city mode
};

// The scripted input for a given frame. It walks the player in a square,
// runs every second lap, and zooms now and then, so headless runs exercise
// the input path.
[[nodiscard]] InputState scriptedInput(std::uint64_t frame);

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
