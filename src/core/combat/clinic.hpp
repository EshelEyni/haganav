#pragma once

// The clinics (#349): where a player whose health ran out wakes up. The
// places come from the map file, so no code here names a city.
//
// This is pure logic with no raylib. World::wakeAtClinic() does the rest.

#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <span>
#include <vector>

namespace haganav::core {

// The spots where a player can wake up. A clinic's point on the map often lies
// inside its building. So each clinic gives the closest sidewalk spot where
// the player can stand (see findSpawnPoint() in spawn.hpp). A hospital counts
// as a clinic. One with no such spot near it is left out.
//
// With no clinic left, the only spot is `start`, the player's default start.
// So the list is never empty.
//
// It looks at every road, so call it once, when the world is made.
[[nodiscard]] std::vector<Vec2> findClinicSpots(const CityMap& map, const CollisionMap& solids,
                                                Vec2 start);

// The spot in `spots` closest to `from`, in a straight line. When two are
// equally close, the first one wins. An empty list gives `from`.
[[nodiscard]] Vec2 closestClinicSpot(std::span<const Vec2> spots, Vec2 from);

} // namespace haganav::core
