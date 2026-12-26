#pragma once

// Where the player starts: a free spot on a sidewalk, or the free spot
// closest to a point the user asked for with --player-at.
//
// "Free" means that a circle a little bigger than the player touches no
// solid. The extra room keeps the player from starting pressed against a
// wall.
//
// This is pure logic with no raylib.

#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// The room a start spot keeps between the player and the nearest solid.
inline constexpr float kSpawnMargin = 0.2F; // meters

// The radius that must be free around a start spot: the player plus the margin.
inline constexpr float kSpawnClearance = kPlayerRadius + kSpawnMargin;

// How far from the asked point the searches look, in meters.
inline constexpr float kSpawnSearchRadius = 300.0F;

// Sidewalk spots are this far apart along a road, in meters.
inline constexpr float kSidewalkSpotSpacing = 2.0F;

// findFreeSpot() tries spots on rings around the asked point. The rings are
// this far apart, and so are the spots on each ring, in meters.
inline constexpr float kFreeSpotStep = 0.5F;

// The sidewalk spots at most `radius` meters from `near`, in map order.
//
// Every road with a sidewalk (see streetStyle()) gets a row of spots on each
// side, kSidewalkSpotSpacing apart. A spot lies past the road's half width,
// in the middle of the paving between the curb and the sidewalk's outer edge.
// Something may stand on a spot, so ask canStandAt() before you use one.
[[nodiscard]] std::vector<Vec2> sidewalkSpots(const CityMap& map, Vec2 near, float radius);

// True if the player can stand at this sidewalk spot:
// - A circle of kSpawnClearance there touches nothing in `solids`.
// - The player there would not stand on a road for cars. Where a side
//   street meets a road, the road's sidewalk row crosses the side street's
//   asphalt. Those spots do not count.
[[nodiscard]] bool canStandAt(const CityMap& map, const CollisionMap& solids, Vec2 spot);

// The spot in `spots` closest to `near` where canStandAt() is true, or
// std::nullopt if there is none. When two spots are equally close, the one
// that comes first in `spots` wins.
[[nodiscard]] std::optional<Vec2> closestStandingSpot(const CityMap& map,
                                                      const CollisionMap& solids,
                                                      std::span<const Vec2> spots, Vec2 near);

// Finds the sidewalk spot closest to `near` where the player can stand (see
// the three functions above).
//
// Returns std::nullopt if no spot within kSpawnSearchRadius of `near` counts.
// It is deterministic: the same inputs always give the same spot.
[[nodiscard]] std::optional<Vec2> findSpawnPoint(const CityMap& map, const CollisionMap& solids,
                                                 Vec2 near);

// Answers one question: would a player standing here touch a solid?
using SpotBlocked = std::function<bool(Vec2)>;

// Finds the free spot closest to `near`. If `near` is free, it is the answer.
// Otherwise the search tries rings of spots around it, from the inside out,
// kFreeSpotStep apart, up to kSpawnSearchRadius. The first free spot wins.
// So the answer is the closest free spot to within about one step. A gap
// narrower than a step can be missed.
//
// Returns std::nullopt if nothing within the search radius is free, or if
// `near` is not finite. It is deterministic.
[[nodiscard]] std::optional<Vec2> findFreeSpot(Vec2 near, const SpotBlocked& blocked);

// Applies --player-at to a new world, before the first step. The player
// moves to the free spot closest to `playerAt` (see findFreeSpot()). Here a
// spot must be clear of cars too. If no spot is free, the player keeps the
// world's own start.
//
// Returns where the player really starts, but only if that is not the asked
// point. main() then prints a note, so the user knows why.
// Returns std::nullopt when `playerAt` is not given, or when it was free.
std::optional<Vec2> placeStartPlayer(World& world, std::optional<Vec2> playerAt);

} // namespace haganav::core
