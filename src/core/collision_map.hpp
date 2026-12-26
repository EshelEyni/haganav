#pragma once

// What is solid in the city, as plain data. It answers two fast questions:
// "does this circle touch a solid?" (a person) and "does this turned box
// touch a solid?" (a car). It also builds the matching Box2D shapes, so the
// physics and the questions always agree.
//
// Solid: every building footprint (courtyards included, because the map
// keeps only the outer outline), garden walls, tree and palm trunks, street
// lamp poles, and the city edge. Bushes and bougainvillea are not solid: the
// player walks through them.
//
// Trunks and poles stop a person, but not a car: a car drives through them.
// Only buildings, garden walls and the city edge stop a car. So the box test
// can leave the trunks and poles out (SolidFilter::CarBlockers). Their Box2D
// shapes are in their own collision category (kPropCategory), which a car's
// shape does not hit.
//
// A gap too narrow for the player is filled in (see closeNarrowGaps()).
//
// This is pure logic with no raylib.

#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// The city edge is a wall this thick, just outside the city bounds.
inline constexpr float kCityEdgeThickness = 4.0F;

// Gaps too narrow for the player (#266).
//
// The player cannot fit into a gap narrower than its body. If it runs into
// one, it sinks a little into both sides, and Box2D pushes it out of both
// at once. When the two sides are nearly parallel, the two pushes nearly
// cancel. What is left points along the gap, and it can be large: in a gap
// that narrowed by 2 degrees, it threw the player out at 15 m/s.
// So closeNarrowGaps() fills such a gap with a solid that is not drawn.
// The player cannot pass through such a gap anyway.
//
// Two faces leave such a gap when they face each other, nearly parallel,
// closer than kNarrowGapWidth. That is the player's width, 0.9 m, and
// 2 cm more. Box2D lets a body sink about 5 mm into a solid. So the player
// pressed against the end of a fill sits a few millimeters deeper into the
// gap, where it is a little narrower. The 2 cm keep both sides clear of it
// there.
inline constexpr float kNarrowGapWidth = (2.0F * kPlayerRadius) + 0.02F;
// "Nearly parallel" means at most 30 degrees apart. This is the cosine of
// 30 degrees. In a test of many angles, the push threw the player between
// faces 1.5 to 3 degrees apart, and never at 4 degrees or more. So 30
// leaves a wide margin. A wider corner, such as a wall that meets a house
// at a right angle, stays open, so the player can still stand in it.
inline constexpr float kNarrowGapCos = 0.866F;

// Which solids a box test counts (see CollisionMap::overlapsBox()).
enum class SolidFilter : std::uint8_t {
    All,         // every solid, trunks and poles too: what stops a person
    CarBlockers, // buildings, garden walls and the city edge: what stops a car
};

// One solid polygon, such as a building footprint or a garden wall's box.
struct SolidPolygon {
    std::vector<Vec2> ring; // counter-clockwise, no repeated last point
    GrowingBox box;         // the ring's bounding box, for a quick first test
};

// One solid circle: a tree trunk or a lamp pole. Every circle stops a person
// but not a car (see SolidFilter).
struct SolidCircle {
    Vec2 center;
    float radius = 0.0F;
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

    // Adds a solid circle: a trunk or a pole, which stops a person but not a
    // car. A center that is not finite, or a radius that is not a finite
    // number above 0, is ignored.
    void addCircle(Vec2 center, float radius);

    // Fills every gap between two solid faces that face each other, nearly
    // parallel (kNarrowGapCos), closer than `width`. The faces are the
    // edges of every polygon, and the city edge. The two faces may belong to
    // the same polygon, such as the arms of a U.
    //
    // Each fill is a new polygon: the part of the gap that is narrower than
    // `width`, measured straight out from one face. So it ends where the gap
    // gets wide enough. Fills stop cars too, like the polygons around them.
    // Circles (trunks and poles) get no fill. A round solid's push turns
    // fast as the player moves past it, so it cannot throw the player along
    // a gap. A test runs the player past a trunk 0.6 to 0.88 m from a wall,
    // and it never goes faster than a run.
    //
    // Call it once, after every polygon is in. It returns how many fills it
    // added. The fills always come in the same order, so every run builds
    // the same world.
    int closeNarrowGaps(float width = kNarrowGapWidth);

    // True if a circle touches a solid: it overlaps one, or just touches its
    // edge, or reaches the city edge. A center that is not finite also
    // counts, so a broken position is never called free.
    // Box2D lets a body rest a few millimeters into a wall. A check on such a
    // body should pass a radius a little smaller than the body's.
    [[nodiscard]] bool overlaps(Vec2 center, float radius) const;

    // True if a turned box touches a solid polygon or circle, or reaches the
    // city edge. Just touching counts. A box with any value that is not
    // finite also counts, so a broken car is never called free.
    // Footprints can be concave (an L or a U). This test handles that: a box
    // in the empty corner of an L is free.
    // `filter` picks the solids. SolidFilter::CarBlockers leaves out the
    // circles (trunks and poles), because a moving car drives through them.
    // A parked car uses the default, SolidFilter::All, so no car is parked
    // on a tree or a lamp.
    [[nodiscard]] bool overlapsBox(const TurnedBox& box,
                                   SolidFilter filter = SolidFilter::All) const;

    // How many meters of the straight line from `from` to `to` lie inside a
    // solid: a polygon, a circle, or outside the city bounds. Where solids
    // overlap, each meter counts once. NaN if a value is not finite.
    // A line that only grazes a polygon or the city edge, along the edge or
    // less than 1 cm inside, has 0 m inside it. That close, rounding decides on
    // which side of the edge the line lies, and Box2D may see it the other way.
    // A line on the seam between two polygons only grazes them both.
    // Circles have no such rule: every meter inside one counts. A line 5 mm
    // inside the rim of a trunk 1 m wide has 14 cm inside it.
    // World::checkInvariants() uses it to check that no shot flew through a
    // wall. Box2D found where the shot stopped, so this answer must not come
    // from Box2D too.
    [[nodiscard]] float lengthInside(Vec2 from, Vec2 to) const;

    [[nodiscard]] std::span<const SolidPolygon> polygons() const { return polygons_; }
    [[nodiscard]] std::span<const SolidCircle> circles() const { return circles_; }
    [[nodiscard]] Vec2 boundsMin() const { return boundsMin_; }
    [[nodiscard]] Vec2 boundsMax() const { return boundsMax_; }

private:
    // One grid cell lists the polygons and circles whose boxes touch it.
    struct Cell {
        std::vector<std::size_t> polygons; // indices into polygons_
        std::vector<std::size_t> circles;  // indices into circles_
    };

    Vec2 boundsMin_;
    Vec2 boundsMax_;
    std::vector<SolidPolygon> polygons_;
    std::vector<SolidCircle> circles_;
    GridIndex<Cell> grid_;
};

// The 4 corners of a box, counter-clockwise. The first is the back corner on
// the right side. A negative half size counts as the same size, positive.
[[nodiscard]] std::array<Vec2, 4> boxCorners(const TurnedBox& box);

// The distance from `point` to the box. It is 0 inside the box and on its
// edge. Outside, it is the distance to the nearest edge. If the point or the
// box has a value that is not finite, the result is NaN.
[[nodiscard]] float distanceToBox(Vec2 point, const TurnedBox& box);

// Like distanceToBox(), but a point inside the box gets a negative value:
// minus its distance to the nearest edge. So a circle of radius r around the
// point reaches r - signedDistanceToBox() into the box. NaN for a value that
// is not finite, as above.
[[nodiscard]] float signedDistanceToBox(Vec2 point, const TurnedBox& box);

// The point of the box closest to `point`. A point inside the box or on
// its edge is its own answer (up to rounding). If the point or the box has
// a value that is not finite, the result is NaN.
[[nodiscard]] Vec2 nearestOnBox(Vec2 point, const TurnedBox& box);

// True if a circle touches the box: they overlap, or their edges just touch.
// A negative radius counts as 0. A value that is not finite (in the center,
// the radius or the box) counts as touching.
[[nodiscard]] bool circleTouchesBox(Vec2 center, float radius, const TurnedBox& box);

// True if two turned boxes touch. Two boxes miss each other exactly when
// their shadows on some direction leave a gap (the "separating axis test").
// For two boxes, only four directions can show such a gap: along and across
// each box. So the test looks at those four. Just touching counts, and so
// does a box with a value that is not finite.
[[nodiscard]] bool boxTouchesBox(const TurnedBox& a, const TurnedBox& b);

// The collision map of a city: its bounds, every building footprint, and
// the solid props. Each garden wall becomes its drawn box (wallOutline).
// Each tree and palm trunk becomes a circle as wide as the drawn trunk. Each
// lamp pole becomes a circle kLampPoleWidth wide. Bushes and bougainvillea
// are left out.
//
// Everything goes in a fixed order: buildings, walls, trunks, then poles,
// each in its list's order. Then closeNarrowGaps() fills every gap that is
// too narrow for the player. So every run builds the same Box2D world.
// Leave `props` out for a city of buildings only.
[[nodiscard]] CollisionMap makeCollisionMap(const CityMap& map, const CityProps& props = {});

// The city edge is made of this many boxes: north, south, east and west.
inline constexpr int kCityEdgeBoxes = 4;

// What addCityColliders() built.
struct CityColliders {
    b2BodyId body{};        // the one static body that holds every shape
    int triangleShapes = 0; // polygon triangles added as Box2D shapes
    int skippedSlivers = 0; // triangles too thin for Box2D, left out
    int circleShapes = 0;   // trunks and poles added as Box2D circles (kPropCategory)
};

// Adds one static body to `physics` with a shape for every solid in
// `solids`, plus four boxes just outside the bounds for the city edge.
//
// Each polygon is cut into triangles, and each triangle becomes a solid
// Box2D polygon. Box2D polygons must be convex, but a footprint can be an L
// or a U. Triangles are always convex, and together they cover the footprint
// exactly, so the empty corner of an L stays free. Each circle becomes a
// Box2D circle in kPropCategory, so cars drive through it and people do not.
//
// Shapes are created in a fixed order: polygons, circles, then the edge.
// So every run builds the same world.
CityColliders addCityColliders(PhysicsWorld& physics, const CollisionMap& solids);

} // namespace haganav::core
