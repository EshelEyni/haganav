#include "core/combat/clinic.hpp"

#include "core/spawn.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

namespace haganav::core {

std::optional<WakeKind> wakeKindOf(PlaceKind place) {
    // No `default` case on purpose. When somebody adds a PlaceKind and forgets
    // it here, clang then stops the build and names the missing kind.
    switch (place) {
    case PlaceKind::Clinic:
    case PlaceKind::Hospital:
        return WakeKind::Clinic;
    case PlaceKind::Police:
        return WakeKind::Station;
    }
    return std::nullopt;
}

std::vector<Vec2> findWakeSpots(const CityMap& map, const CollisionMap& solids, Vec2 start,
                                WakeKind kind) {
    std::vector<Vec2> spots;
    for (const MapPlace& place : map.places) {
        if (wakeKindOf(place.kind) != kind) {
            continue;
        }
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
