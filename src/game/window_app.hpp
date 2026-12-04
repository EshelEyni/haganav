#pragma once

#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/world.hpp"

#include <string>

namespace haganav::game {

// What --screenshot and --bench asked for. The defaults mean normal play.
struct ScreenshotSettings {
    std::string path;    // save one frame here as a PNG, then quit; empty means play
    int benchFrames = 0; // time this many frames, with vsync off, before the shot
};

// Opens the game window and runs until the player closes it.
// `map` is the city to draw, or nullptr for the test scene. It is not owned:
// the caller keeps it alive until this function returns. `props` are the
// walls, plants and lamps placed on `map` (empty for the test scene).
// If `shot.path` is not empty, the window stays hidden and never takes
// keyboard focus. It saves one frame there and quits. With benchFrames > 0
// it first times that many frames and prints one BENCH_RESULT line.
// Returns the process exit code.
int runWindowed(core::World& world, const core::CityMap* map, const core::CityProps& props,
                const ScreenshotSettings& shot);

} // namespace haganav::game
