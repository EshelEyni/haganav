#include "core/combat/clinic.hpp"

#include "core/spawn.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace haganav::core {

std::vector<Vec2> findClinicSpots(const CityMap& map, const CollisionMap& solids, Vec2 start) {
    std::vector<Vec2> spots;
    for (const MapPlace& place : map.places) {
        if (const std::optional<Vec2> spot = findSpawnPoint(map, solids, place.point)) {
            spots.push_back(*spot);
        }
    }
    if (spots.empty()) {
        spots.push_back(start);
    }
    return spots;
}

Vec2 closestClinicSpot(std::span<const Vec2> spots, Vec2 from) {
    // The third argument is a projection. min_element compares what it gives
    // for each spot, but the answer is still the spot itself.
    const auto closest = std::ranges::min_element(
        spots, {}, [from](Vec2 spot) { return std::hypot(spot.x - from.x, spot.y - from.y); });
    return closest == spots.end() ? from : *closest;
}

} // namespace haganav::core
