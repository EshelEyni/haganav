#pragma once

#include "core/world.hpp"

namespace haganav::game {

// Opens the game window and runs until the player closes it.
// Returns the process exit code.
int runWindowed(core::World& world);

} // namespace haganav::game
