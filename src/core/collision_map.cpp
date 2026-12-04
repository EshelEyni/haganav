#include "core/collision_map.hpp"

#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

namespace haganav::core {

namespace {

// The grid's cell size in meters. Most buildings span one to four cells,
// and a small circle checks only the cell or two it is in.
constexpr float kCellSize = 32.0F;

// True if a circle touches the polygon: its center is inside, or its edge
// reaches the outline.
bool touchesPolygon(const SolidPolygon& solid, Vec2 center, float radius) {
    // The box test is cheap. It skips most polygons before the exact test.
    if (!solid.box.grown(radius).contains(center)) {
        return false;
    }
    return insidePolygon(solid.ring, center) || distanceToRing(solid.ring, center) <= radius;
}

// True if two circles touch: their centers are no farther apart than their
// two radii added up.
bool touchesCircle(const SolidCircle& solid, Vec2 center, float radius) {
    const float dx = center.x - solid.center.x;
    const float dy = center.y - solid.center.y;
    const float reach = solid.radius + radius;
    // Compare squares, so there is no square root to take.
    return (dx * dx) + (dy * dy) <= reach * reach;
}

// The bounding box of a circle.
GrowingBox boxOf(const SolidCircle& circle) {
    return GrowingBox{circle.center, circle.center}.grown(circle.radius);
}

} // namespace

CollisionMap::CollisionMap(Vec2 boundsMin, Vec2 boundsMax)
    : boundsMin_(boundsMin), boundsMax_(boundsMax),
      grid_(GrowingBox{boundsMin, boundsMax}, kCellSize) {
}

void CollisionMap::addPolygon(std::span<const Vec2> ring) {
    if (ring.size() < 3 || !std::ranges::all_of(ring, isFinite)) {
        return;
    }
    SolidPolygon solid;
    solid.ring.assign(ring.begin(), ring.end());
    // triangulate() needs a counter-clockwise ring. The map file promises
    // that, but a bad file could break the promise.
    if (signedArea2(solid.ring) < 0.0F) {
        std::ranges::reverse(solid.ring);
    }
    solid.box = boxOf(solid.ring);

    // List the polygon in every cell its box touches. A polygon outside the
    // bounds goes into the nearest edge cells, so it is still found.
    const std::size_t index = polygons_.size();
    grid_.forCells(solid.box, [index](Cell& cell) { cell.polygons.push_back(index); });
    polygons_.push_back(std::move(solid));
}

void CollisionMap::addCircle(Vec2 center, float radius) {
    if (!isFinite(center) || !std::isfinite(radius) || !(radius > 0.0F)) {
        return;
    }
    const SolidCircle solid{center, radius};
    const std::size_t index = circles_.size();
    grid_.forCells(boxOf(solid), [index](Cell& cell) { cell.circles.push_back(index); });
    circles_.push_back(solid);
}

bool CollisionMap::overlaps(Vec2 center, float radius) const {
    if (!isFinite(center)) {
        return true;
    }
    // A negative or NaN radius becomes 0. The test is written as "not above
    // 0" on purpose: every compare with NaN is false, so NaN lands here too.
    // (std::max(radius, 0.0F) would not work: it returns its first argument
    // when neither is less than the other, so it would keep the NaN.)
    if (!(radius > 0.0F)) {
        radius = 0.0F;
    }

    // The city edge: everything outside the bounds is solid.
    if (center.x - radius <= boundsMin_.x || center.x + radius >= boundsMax_.x ||
        center.y - radius <= boundsMin_.y || center.y + radius >= boundsMax_.y) {
        return true;
    }

    // Check only the solids listed in the cells the circle's box touches.
    // A solid can be listed in more than one of them, so the same solid may
    // be checked twice. That is fine for a yes-or-no answer.
    const GrowingBox query = GrowingBox{center, center}.grown(radius);
    bool hit = false;
    grid_.forCells(query, [&](const Cell& cell) {
        if (hit) {
            return; // already found one: skip the rest
        }
        hit = std::ranges::any_of(cell.polygons, [&](std::size_t i) {
            return touchesPolygon(polygons_[i], center, radius);
        });
        hit = hit || std::ranges::any_of(cell.circles, [&](std::size_t i) {
                  return touchesCircle(circles_[i], center, radius);
              });
    });
    return hit;
}

CollisionMap makeCollisionMap(const CityMap& map, const CityProps& props) {
    CollisionMap solids(map.city.boundsMin, map.city.boundsMax);
    for (const MapBuilding& building : map.buildings) {
        solids.addPolygon(building.footprint);
    }
    for (const GardenWall& wall : props.walls) {
        // A wall with no length has no box. The renderer skips it too.
        if (std::hypot(wall.b.x - wall.a.x, wall.b.y - wall.a.y) > 0.0F) {
            solids.addPolygon(wallOutline(wall));
        }
    }
    for (const Plant& plant : props.plants) {
        // A plant with no trunk gets radius 0, which addCircle() ignores.
        // So bushes and bougainvillea stay walk-through.
        solids.addCircle(plant.position, trunkWidth(plant.kind) / 2.0F);
    }
    for (const StreetLamp& lamp : props.lamps) {
        solids.addCircle(lamp.foot, kLampPoleWidth / 2.0F);
    }
    return solids;
}

CityColliders addCityColliders(PhysicsWorld& physics, const CollisionMap& solids) {
    CityColliders result;
    result.body = physics.addStaticBody();

    for (const SolidPolygon& solid : solids.polygons()) {
        const std::vector<std::uint32_t> indices = triangulate(solid.ring);
        for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
            const std::array<Vec2, 3> triangle{solid.ring[indices[i]], solid.ring[indices[i + 1]],
                                               solid.ring[indices[i + 2]]};
            if (physics.addPolygonShape(result.body, triangle)) {
                ++result.triangleShapes;
            } else {
                ++result.skippedSlivers;
            }
        }
    }
    for (const SolidCircle& circle : solids.circles()) {
        // addCircle() already checked the radius, so this always succeeds.
        if (physics.addCircleShape(result.body, circle.center, circle.radius)) {
            ++result.circleShapes;
        }
    }

    // The city edge: four boxes just outside the bounds. The north and south
    // boxes reach past the corners, so there is no gap to slip through.
    // These are boxes, not one-sided lines, so a body that ends up inside
    // one is still pushed out.
    const Vec2 lo = solids.boundsMin();
    const Vec2 hi = solids.boundsMax();
    const Vec2 middle{(lo.x + hi.x) / 2.0F, (lo.y + hi.y) / 2.0F};
    const float halfThick = kCityEdgeThickness / 2.0F;
    const float halfWidth = ((hi.x - lo.x) / 2.0F) + kCityEdgeThickness;
    const float halfDepth = ((hi.y - lo.y) / 2.0F) + kCityEdgeThickness;
    physics.addBoxShape(result.body, {middle.x, hi.y + halfThick}, {halfWidth, halfThick});
    physics.addBoxShape(result.body, {middle.x, lo.y - halfThick}, {halfWidth, halfThick});
    physics.addBoxShape(result.body, {hi.x + halfThick, middle.y}, {halfThick, halfDepth});
    physics.addBoxShape(result.body, {lo.x - halfThick, middle.y}, {halfThick, halfDepth});
    return result;
}

} // namespace haganav::core
