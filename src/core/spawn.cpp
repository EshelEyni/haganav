#include "core/spawn.hpp"

#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/map/street_index.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace haganav::core {

namespace {

// A sidewalk spot and how far it is from the asked point. The distance is
// kept squared: that orders spots the same way and needs no square root.
struct Candidate {
    Vec2 spot;
    float distanceSquared = 0.0F;
};

// One segment never gets more spots than this. It keeps a broken map with a
// huge segment from making billions of spots. 10,000 spots is 20 km of road.
constexpr float kMaxSpotsPerSegment = 10000.0F;

float distanceSquared(Vec2 a, Vec2 b) {
    const Vec2 d = sub(a, b);
    return dot(d, d);
}

// True if a player standing at p would overlap a road for cars: p is closer
// to the road's center line than half its width plus the player's radius.
// Paths and footways do not count. Standing on them is fine.
bool onAsphalt(const CityMap& map, Vec2 p) {
    return std::ranges::any_of(map.roads, [p](const Road& road) {
        if (!road.drivable) {
            return false;
        }
        const float reach = (road.width / 2.0F) + kPlayerRadius;
        for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
            if (distanceToSegment(p, road.points[i], road.points[i + 1]) < reach) {
                return true;
            }
        }
        return false;
    });
}

// Adds the sidewalk spots of one road that lie within `radius` of `near`.
void addSidewalkSpots(const Road& road, Vec2 near, float radius, std::vector<Vec2>& spots) {
    const float sidewalk = streetStyle(road).sidewalk;
    if (!(sidewalk > 0.0F)) {
        return; // no sidewalk on this road
    }
    // The curb covers the inner kCurbWidth of the sidewalk. The spot is in
    // the middle of what is left.
    const float offset = (road.width / 2.0F) + ((kCurbWidth + sidewalk) / 2.0F);
    const float reach = radius + offset;
    for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
        const Vec2 a = road.points[i];
        const Vec2 b = road.points[i + 1];
        // Skip a segment that cannot have a spot in range. "Not <=" also
        // skips a broken segment, whose distance is NaN.
        if (!(distanceBetweenSegments(near, near, a, b) <= reach)) {
            continue;
        }
        const float length = lengthOf(sub(b, a));
        if (!(length > 0.0F)) {
            continue; // two points in the same place: no direction
        }
        const Vec2 left = scaled(leftOf(sub(b, a)), 1.0F / length);
        const float wanted = std::ceil(length / kSidewalkSpotSpacing);
        const int steps = static_cast<int>(std::clamp(wanted, 1.0F, kMaxSpotsPerSegment));
        // s runs from 0 to steps, so both ends of the segment get spots.
        for (int s = 0; s <= steps; ++s) {
            const Vec2 onLine = lerp(a, b, static_cast<float>(s) / static_cast<float>(steps));
            for (const float side : {1.0F, -1.0F}) {
                const Vec2 spot = add(onLine, scaled(left, side * offset));
                // A NaN distance fails "<=", so a broken spot is never kept.
                // That matters: closestStandingSpot() sorts by distance, and
                // sorting with NaN keys is undefined behavior.
                if (distanceSquared(spot, near) <= radius * radius) {
                    spots.push_back(spot);
                }
            }
        }
    }
}

} // namespace

std::vector<Vec2> sidewalkSpots(const CityMap& map, Vec2 near, float radius) {
    std::vector<Vec2> spots;
    for (const Road& road : map.roads) {
        addSidewalkSpots(road, near, radius, spots);
    }
    return spots;
}

bool canStandAt(const CityMap& map, const CollisionMap& solids, Vec2 spot) {
    // The collision check is fast, so it goes first.
    return !solids.overlaps(spot, kSpawnClearance) && !onAsphalt(map, spot);
}

std::optional<Vec2> closestStandingSpot(const CityMap& map, const CollisionMap& solids,
                                        std::span<const Vec2> spots, Vec2 near) {
    std::vector<Candidate> candidates;
    candidates.reserve(spots.size());
    for (const Vec2 spot : spots) {
        candidates.push_back({spot, distanceSquared(spot, near)});
    }
    // stable_sort keeps spots with the same distance in the order they came.
    // So the answer never depends on luck.
    std::ranges::stable_sort(candidates, {}, &Candidate::distanceSquared);
    for (const Candidate& candidate : candidates) {
        if (canStandAt(map, solids, candidate.spot)) {
            return candidate.spot;
        }
    }
    return std::nullopt;
}

std::optional<Vec2> findSpawnPoint(const CityMap& map, const CollisionMap& solids, Vec2 near) {
    return closestStandingSpot(map, solids, sidewalkSpots(map, near, kSpawnSearchRadius), near);
}

std::optional<Vec2> findFreeSpot(Vec2 near, const SpotBlocked& blocked) {
    if (!isFinite(near)) {
        return std::nullopt;
    }
    if (!blocked(near)) {
        return near;
    }
    const int rings = static_cast<int>(kSpawnSearchRadius / kFreeSpotStep);
    for (int ring = 1; ring <= rings; ++ring) {
        const float radius = static_cast<float>(ring) * kFreeSpotStep;
        // Enough spots that neighbors on the ring are at most one step apart.
        const int count =
            static_cast<int>(std::ceil(2.0F * std::numbers::pi_v<float> * radius / kFreeSpotStep));
        for (int i = 0; i < count; ++i) {
            // Start east and go counter-clockwise, the same way every time.
            const float angle = 2.0F * std::numbers::pi_v<float> * static_cast<float>(i) /
                                static_cast<float>(count);
            const Vec2 spot{near.x + (radius * std::cos(angle)),
                            near.y + (radius * std::sin(angle))};
            if (!blocked(spot)) {
                return spot;
            }
        }
    }
    return std::nullopt;
}

std::optional<Vec2> placeStartPlayer(World& world, std::optional<Vec2> playerAt) {
    if (!playerAt) {
        return std::nullopt; // the normal start
    }
    // A point outside the area can never be free. Search from the nearest
    // point inside it instead.
    const Vec2 inside{std::clamp(playerAt->x, world.areaMin().x, world.areaMax().x),
                      std::clamp(playerAt->y, world.areaMin().y, world.areaMax().y)};
    // A parked car is as much in the way as a wall.
    const std::optional<Vec2> spot = findFreeSpot(inside, [&world](Vec2 p) {
        return world.touchesSolid(p, kSpawnClearance) || world.touchesCar(p, kSpawnClearance);
    });
    if (!spot) {
        return world.playerPosition(); // nothing is free: keep the world's own start
    }
    world.placePlayer(*spot);
    // Exact == is right here: findFreeSpot() returns its input unchanged
    // when that spot is free.
    if (spot->x == playerAt->x && spot->y == playerAt->y) {
        return std::nullopt;
    }
    return spot;
}

} // namespace haganav::core
