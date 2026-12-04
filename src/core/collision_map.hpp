#pragma once

// What is solid in the city, as plain data. It answers one fast question:
// "does this circle touch a solid?". It also builds the matching Box2D
// shapes, so the physics and the question always agree.
//
// Solid now: every building footprint (courtyards included, because the map
// keeps only the outer outline) and the city edge. Garden walls, tree and
// palm trunks, and lamp poles come later.
//
// This is pure logic with no raylib.

#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace haganav::core {

// The city edge is a wall this thick, just outside the city bounds.
inline constexpr float kCityEdgeThickness = 4.0F;

// One solid polygon, such as a building footprint.
struct SolidPolygon {
    std::vector<Vec2> ring; // counter-clockwise, no repeated last point
    GrowingBox box;         // the ring's bounding box, for a quick first test
};

// Every solid thing in the city.
class CollisionMap {
public:
    // A map with no solids yet. Everything outside the bounds counts as
    // solid: that is the city edge.
    CollisionMap(Vec2 boundsMin, Vec2 boundsMax);

    // Adds a solid polygon. Either winding works: a clockwise ring is
    // stored reversed. A ring with fewer than 3 points, or with a point
    // that is not finite, is ignored.
    void addPolygon(std::span<const Vec2> ring);

    // True if a circle touches a solid: it overlaps one, or just touches its
    // edge, or reaches the city edge. A center that is not finite also
    // counts, so a broken position is never called free.
    // Box2D lets a body rest a few millimeters into a wall. A check on such a
    // body should pass a radius a little smaller than the body's.
    [[nodiscard]] bool overlaps(Vec2 center, float radius) const;

    [[nodiscard]] std::span<const SolidPolygon> polygons() const { return polygons_; }
    [[nodiscard]] Vec2 boundsMin() const { return boundsMin_; }
    [[nodiscard]] Vec2 boundsMax() const { return boundsMax_; }

private:
    // One grid cell lists the polygons whose boxes touch it.
    struct Cell {
        std::vector<std::size_t> polygons; // indices into polygons_
    };

    Vec2 boundsMin_;
    Vec2 boundsMax_;
    std::vector<SolidPolygon> polygons_;
    GridIndex<Cell> grid_;
};

// The collision map of a city: its bounds and every building footprint, in
// map order.
[[nodiscard]] CollisionMap makeCollisionMap(const CityMap& map);

// The city edge is made of this many boxes: north, south, east and west.
inline constexpr int kCityEdgeBoxes = 4;

// What addCityColliders() built.
struct CityColliders {
    b2BodyId body{};        // the one static body that holds every shape
    int triangleShapes = 0; // footprint triangles added as Box2D shapes
    int skippedSlivers = 0; // triangles too thin for Box2D, left out
};

// Adds one static body to `physics` with a shape for every solid in
// `solids`, plus four boxes just outside the bounds for the city edge.
//
// Each polygon is cut into triangles, and each triangle becomes a solid
// Box2D polygon. Box2D polygons must be convex, but a footprint can be an L
// or a U. Triangles are always convex, and together they cover the footprint
// exactly, so the empty corner of an L stays free.
//
// Shapes are created in map order, so every run builds the same world.
CityColliders addCityColliders(PhysicsWorld& physics, const CollisionMap& solids);

} // namespace haganav::core
