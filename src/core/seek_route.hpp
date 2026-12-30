#pragma once

// The scripted player's way to a parked car (#293).
//
// The headless script must reach a car from any spot where its walk ends.
// The traffic shifts that spot, because a car that stands in the way stops
// the player. A run straight at the nearest car often ends at a building or
// a garden wall. In some places no car at all has a free straight way. So
// this finds the shortest way around the solids, as a person would.
//
// It only reads the world, and it remembers nothing. The script asks again
// on every step.
//
// This is pure logic with no raylib.

#include "core/math.hpp"
#include "core/world.hpp"

#include <optional>

namespace haganav::core {

// The longest way the search looks at, in meters. It also limits the work
// of one search. A runner needs 11 s for it. The seek lasts 6 s, and a
// player still on foot then goes on seeking in the 10 s drive part. So even
// a player who needs the longest way drives for about 5 s.
inline constexpr float kSeekReach = 150.0F;

// Where a runner at `from` must head now to reach a parked car by the
// shortest free way. It is the car's center if the straight way there is
// free. Else it is a turn on the way around. The straight way from `from`
// to that turn is free.
// std::nullopt if no parked car has a free way of at most kSeekReach, or if
// `from` is not finite.
//
// "Free" is for the player's whole circle, not for a thin line. These block
// the way:
// - Every solid that stops a person: buildings, garden walls, trunks, poles
//   and the city edge. They never move.
// - An AI car or a police car that stands still. It may stand there for
//   long, and the player can neither take it nor push it.
// These do not:
// - A moving AI car or police car. It is gone by the time the player gets
//   there.
// - A parked car, or a car the player left. The player can take it, so the
//   way simply ends there.
// - A pedestrian. People walk on, and a runner slides past a small circle.
[[nodiscard]] std::optional<Vec2> nextSeekPoint(const World& world, Vec2 from);

} // namespace haganav::core
