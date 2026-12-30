#pragma once

// The warmup of a screenshot (--warmup N): the game runs for a while before the
// window draws its first frame.
//
// Why: --bench 600 lasts only about 2 s of game time, because a frame takes 2
// to 3 ms. Some things need longer to show up. A police car needs 10 to 17 s to
// reach the player. Without a warmup, a bench would end before it comes.
//
// This is pure logic with no raylib.

#include "core/fixed_timestep.hpp"
#include "core/world.hpp"

#include <string>

namespace haganav::core {

// The most steps a warmup may have: 10 minutes of game time. The cap stops a
// typo from running for hours.
inline constexpr int kMaxWarmupSteps = 10 * 60 * kSimHz;

// Runs this many steps with no input. So the player stands still, and the free
// camera stays where it is. It reads no clock, so the same start always ends in
// the same state.
void runWarmup(World& world, int steps);

// One line about the world after its warmup, for example
// "warmup: 1200 steps, wanted level 3, 38 AI cars, 55 people, player at -156.80,134.70".
// The cars and the people are the active ones. An agent reads it to find a good
// number of steps without looking at a picture.
[[nodiscard]] std::string warmupLine(const World& world, int steps);

} // namespace haganav::core
