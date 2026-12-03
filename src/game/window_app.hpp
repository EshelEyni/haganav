#pragma once

#include "core/map/city_map.hpp"
#include "core/world.hpp"

#include <string>

namespace haganav::game {

// Opens the game window and runs until the player closes it.
// `map` is the city to draw, or nullptr for the test scene. It is not owned:
// the caller keeps it alive until this function returns.
// If `screenshotPath` is not empty, the window stays hidden and never takes
// keyboard focus. It saves one frame there and quits.
// Returns the process exit code.
int runWindowed(core::World& world, const core::CityMap* map, const std::string& screenshotPath);

} // namespace haganav::game
