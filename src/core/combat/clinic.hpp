#pragma once

// The clinics (#349): where a player whose health ran out wakes up. And the
// police stations (#402): where a player whom the police arrest will wake up.
// The places come from the map file, so no code here names a city.
//
// This is pure logic with no raylib. World::wakeAtClinic() does the rest.

#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// The two kinds of places where the player can wake up.
enum class WakeKind : std::uint8_t {
    Clinic,
    Station, // a police station
};

// What a place on the map is for the player who wakes up. A hospital helps the
// player as a clinic does, so it counts as a clinic. std::nullopt means that
// nobody wakes up there. Ask this before you use a place as a clinic, because
// the map also lists other places.
[[nodiscard]] std::optional<WakeKind> wakeKindOf(PlaceKind place);

// The spots where a player can wake up, for one kind of place. A place's point
// on the map often lies inside its building. So each place gives the closest
// sidewalk spot where the player can stand (see findSpawnPoint() in
// spawn.hpp). One with no such spot near it is left out.
//
// With no place of this kind left, the only spot is `start`, the player's
// default start. So the list is never empty.
//
// It looks at every road, so call it once, when the world is made.
[[nodiscard]] std::vector<Vec2> findWakeSpots(const CityMap& map, const CollisionMap& solids,
                                              Vec2 start, WakeKind kind);

// The spot in `spots` closest to `from`, in a straight line. When two are
// equally close, the first one wins. An empty list gives `from`.
[[nodiscard]] Vec2 closestClinicSpot(std::span<const Vec2> spots, Vec2 from);

} // namespace haganav::core
