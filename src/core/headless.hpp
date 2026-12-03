#pragma once

#include "core/world.hpp"

#include <cstdint>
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
    Vec2 finalCratePosition;
};

// The scripted input for a given frame. It pans the camera in a slow square
// and zooms now and then, so headless runs exercise the input path.
[[nodiscard]] InputState scriptedInput(std::uint64_t frame);

// Runs `frames` fixed simulation steps with scripted input and checks the
// world invariants after every step. Stops at the first broken invariant.
[[nodiscard]] HeadlessReport runHeadless(World& world, std::uint64_t frames);

// One line of JSON. Agents and CI read it.
[[nodiscard]] std::string toJson(const HeadlessReport& report);

} // namespace haganav::core
