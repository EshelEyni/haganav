#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/plants.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/triangulate.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

const std::filesystem::path kDataDir = HAGANAV_TEST_DATA_DIR;

constexpr float kStep = 1.0F / 60.0F;
constexpr float kRadius = 0.3F; // about a person, seen from above

// Box2D lets a body rest a few millimeters into a wall. Checks on a pushed
// body allow this much.
constexpr float kSkin = 0.02F;

// An L-shaped footprint, counter-clockwise. The arms are 8 m wide. The
// empty inner corner is the square from (8, 8) to (20, 20).
const std::vector<Vec2> kLShape{{0, 0}, {20, 0}, {20, 8}, {8, 8}, {8, 20}, {0, 20}};

// A small city with one building: the L shape.
CollisionMap lShapedCity() {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(kLShape);
    return solids;
}

// Pushes a round body at `velocity` for `seconds`, like a player who holds a
// key down: the velocity is set again before every step. Returns where the
// body ends up.
Vec2 push(PhysicsWorld& physics, b2BodyId body, Vec2 velocity, float seconds) {
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i) {
        b2Body_SetLinearVelocity(body, b2Vec2{velocity.x, velocity.y});
        physics.step(kStep);
    }
    return physics.position(body);
}

} // namespace

TEST_CASE("in the sample city, a street is free and a building is solid") {
    const MapLoadResult loaded = loadCityMap(kDataDir / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    const World world(*loaded.map);
    REQUIRE(world.solids().has_value());
    const CollisionMap& solids = *world.solids();

    // Herzl Street runs along y = 0. The square house is x 10..20, y 5..15.
    CHECK_FALSE(solids.overlaps({0.0F, 0.0F}, kRadius));
    CHECK_FALSE(solids.overlaps({30.0F, 0.0F}, kRadius));
    CHECK(solids.overlaps({15.0F, 10.0F}, kRadius));  // inside the house
    CHECK(solids.overlaps({-20.0F, 15.0F}, kRadius)); // inside the triangle block

    // A broken radius is treated as 0, so a point inside the house is still
    // solid.
    CHECK(solids.overlaps({15.0F, 10.0F}, std::numeric_limits<float>::quiet_NaN()));
    CHECK(solids.overlaps({15.0F, 10.0F}, -1.0F));

    // A circle that only just reaches the wall counts. One that stops short
    // does not.
    CHECK(solids.overlaps({21.0F, 10.0F}, 1.0F));
    CHECK_FALSE(solids.overlaps({21.0F, 10.0F}, 0.9F));

    // The square splits into 2 triangles, the triangle block is 1.
    CHECK(world.colliders().triangleShapes == 3);
    CHECK(world.colliders().skippedSlivers == 0);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("both arms of an L-shaped building are solid, and the inner corner is free") {
    const CollisionMap solids = lShapedCity();
    CHECK(solids.overlaps({16.0F, 4.0F}, kRadius)); // the east arm
    CHECK(solids.overlaps({4.0F, 16.0F}, kRadius)); // the north arm
    CHECK(solids.overlaps({4.0F, 4.0F}, kRadius));  // where the arms meet
    CHECK_FALSE(solids.overlaps({14.0F, 14.0F}, kRadius));
    CHECK_FALSE(solids.overlaps({8.5F, 8.5F}, kRadius));

    // The physics agrees. A body at rest in the inner corner is not pushed
    // anywhere. (One convex shape around the whole L would cover the corner
    // and push it out.)
    PhysicsWorld physics;
    const CityColliders colliders = addCityColliders(physics, solids);
    CHECK(colliders.triangleShapes == 4); // 6 corners make 4 triangles
    CHECK(colliders.skippedSlivers == 0);
    CHECK(physics.shapeCount() == 4 + kCityEdgeBoxes);
    CHECK(physics.shapesOn(colliders.body) == 4 + kCityEdgeBoxes); // Box2D agrees
    const b2BodyId body = physics.addDynamicCircle({14.0F, 14.0F}, kRadius);
    const Vec2 end = push(physics, body, {0.0F, 0.0F}, 1.0F);
    CHECK(end.x == doctest::Approx(14.0F));
    CHECK(end.y == doctest::Approx(14.0F));
}

TEST_CASE("a body pushed into a building stops at its wall") {
    const CollisionMap solids = lShapedCity();
    PhysicsWorld physics;
    addCityColliders(physics, solids);

    SUBCASE("straight at the east arm's north wall") {
        // Without the wall, 2 s at 6 m/s would carry it 12 m south.
        const b2BodyId body = physics.addDynamicCircle({14.0F, 14.0F}, kRadius);
        const Vec2 end = push(physics, body, {0.0F, -6.0F}, 2.0F);
        CHECK(end.x == doctest::Approx(14.0F));
        CHECK(end.y == doctest::Approx(8.0F + kRadius).epsilon(0.01)); // resting on the wall
        CHECK_FALSE(solids.overlaps(end, kRadius - kSkin));
    }
    SUBCASE("into the inner corner, where two walls meet") {
        const b2BodyId body = physics.addDynamicCircle({14.0F, 14.0F}, kRadius);
        const Vec2 end = push(physics, body, {-4.0F, -4.0F}, 2.0F);
        CHECK(end.x == doctest::Approx(8.0F + kRadius).epsilon(0.01));
        CHECK(end.y == doctest::Approx(8.0F + kRadius).epsilon(0.01));
        CHECK_FALSE(solids.overlaps(end, kRadius - kSkin));
    }
}

TEST_CASE("a body pushed at the city edge stays inside the bounds") {
    const CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    PhysicsWorld physics;
    addCityColliders(physics, solids);
    CHECK(physics.bodyCount() == 1); // the edge boxes share the one static body

    SUBCASE("east") {
        const b2BodyId body = physics.addDynamicCircle({45.0F, 0.0F}, kRadius);
        const Vec2 end = push(physics, body, {10.0F, 0.0F}, 2.0F);
        CHECK(end.x + kRadius <= 50.0F + kSkin);
        CHECK(end.x > 49.0F); // it really reached the edge
    }
    SUBCASE("into the south-west corner") {
        const b2BodyId body = physics.addDynamicCircle({-45.0F, -45.0F}, kRadius);
        const Vec2 end = push(physics, body, {-10.0F, -10.0F}, 2.0F);
        CHECK(end.x - kRadius >= -50.0F - kSkin);
        CHECK(end.y - kRadius >= -50.0F - kSkin);
    }
}

TEST_CASE("a circle that reaches the city edge overlaps it") {
    const CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    CHECK_FALSE(solids.overlaps({0.0F, 0.0F}, kRadius));
    CHECK_FALSE(solids.overlaps({49.0F, -49.0F}, kRadius));
    CHECK(solids.overlaps({49.9F, 0.0F}, kRadius));
    CHECK(solids.overlaps({0.0F, -60.0F}, kRadius)); // far outside
    CHECK(solids.overlaps({std::numeric_limits<float>::quiet_NaN(), 0.0F},
                          kRadius)); // a broken position is never free
}

TEST_CASE("a clockwise footprint is solid too") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(std::vector<Vec2>{{0, 0}, {0, 10}, {10, 10}, {10, 0}});
    REQUIRE(solids.polygons().size() == 1);
    CHECK(solids.overlaps({5.0F, 5.0F}, kRadius));

    PhysicsWorld physics;
    CHECK(addCityColliders(physics, solids).triangleShapes == 2);
}

TEST_CASE("a footprint too thin for Box2D is skipped and counted") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    // Three points that almost line up: 1 mm off a straight line.
    solids.addPolygon(std::vector<Vec2>{{0, 0}, {10, 0}, {20, 0.001F}});
    solids.addPolygon(kLShape);

    PhysicsWorld physics;
    const CityColliders colliders = addCityColliders(physics, solids);
    CHECK(colliders.skippedSlivers == 1);
    CHECK(colliders.triangleShapes == 4); // the L still gets all its triangles
}

TEST_CASE("bad rings are not added") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(std::vector<Vec2>{{0, 0}, {10, 0}});
    solids.addPolygon(
        std::vector<Vec2>{{0, 0}, {10, 0}, {std::numeric_limits<float>::infinity(), 5}});
    CHECK(solids.polygons().empty());
}

// ---- Turned boxes (cars) ----

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

// A car-sized box.
TurnedBox car(Vec2 center, float heading) {
    return TurnedBox{center, kCarHalfSize, heading};
}

// A small city with one square building, x 0..10 and y 0..10.
CollisionMap squareCity() {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(std::vector<Vec2>{{0, 0}, {10, 0}, {10, 10}, {0, 10}});
    return solids;
}

// The world point at `along` meters down the box's heading and `across`
// meters to its left, measured from its center. The tests build points in
// the box's own frame with it, then turn them out to the world.
Vec2 pointOnBox(const TurnedBox& box, float along, float across) {
    const float c = std::cos(box.heading);
    const float s = std::sin(box.heading);
    return {box.center.x + (along * c) - (across * s), box.center.y + (along * s) + (across * c)};
}

} // namespace

TEST_CASE("boxCorners gives 4 corners, counter-clockwise, at any heading") {
    const TurnedBox box{{1.0F, 2.0F}, {2.0F, 1.0F}, 0.0F};
    const std::array<Vec2, 4> corners = boxCorners(box);
    // Heading 0 points east, so the length runs along x.
    CHECK(corners[0].x == -1.0F); // back right
    CHECK(corners[0].y == 1.0F);
    CHECK(corners[1].x == 3.0F); // front right
    CHECK(corners[1].y == 1.0F);
    CHECK(corners[2].x == 3.0F); // front left
    CHECK(corners[2].y == 3.0F);
    CHECK(corners[3].x == -1.0F); // back left
    CHECK(corners[3].y == 3.0F);

    for (const float heading : {0.3F, kPi / 2.0F, 2.5F, kPi, -1.0F}) {
        CAPTURE(heading);
        const std::array<Vec2, 4> turned = boxCorners(car({5.0F, -3.0F}, heading));
        // Twice the signed area is positive for a counter-clockwise ring.
        // The box is 4.4 x 1.8 m, so twice its area is 2 * 7.92.
        CHECK(signedArea2(turned) == doctest::Approx(2.0F * 4.4F * 1.8F));
    }

    // Heading pi/2 points north, so the front is the north end.
    const std::array<Vec2, 4> north = boxCorners(car({0.0F, 0.0F}, kPi / 2.0F));
    CHECK(north[1].x == doctest::Approx(0.9F)); // front right: north-east
    CHECK(north[1].y == doctest::Approx(2.2F));

    // A negative half size counts as positive.
    const std::array<Vec2, 4> flipped = boxCorners({{1.0F, 2.0F}, {-2.0F, -1.0F}, 0.0F});
    for (std::size_t i = 0; i < corners.size(); ++i) {
        CHECK(flipped[i].x == corners[i].x);
        CHECK(flipped[i].y == corners[i].y);
    }
}

TEST_CASE("a box beside a building is free, and a box across its wall is not") {
    const CollisionMap solids = squareCity();
    CHECK_FALSE(solids.overlapsBox(car({15.0F, 5.0F}, 0.0F)));
    CHECK_FALSE(solids.overlapsBox(car({5.0F, 13.0F}, 0.0F))); // north of it
    CHECK(solids.overlapsBox(car({11.0F, 5.0F}, 0.0F)));       // its back is in the wall
    CHECK(solids.overlapsBox(car({5.0F, 10.5F}, 0.3F)));

    // Just touching counts. These sizes are exact in a float, so the box's
    // back edge lies exactly on the wall at x = 10.
    CHECK(solids.overlapsBox({{12.5F, 5.0F}, {2.5F, 1.0F}, 0.0F}));
    CHECK_FALSE(solids.overlapsBox({{12.501F, 5.0F}, {2.5F, 1.0F}, 0.0F}));
}

TEST_CASE("a box that crosses a thin wall touches it, with no corner inside the other") {
    // A garden wall, 20 cm thick. A car across it has no corner inside the
    // wall, and the wall has no corner inside the car. Only the edges cross.
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(std::vector<Vec2>{{0.0F, 0.0F}, {10.0F, 0.0F}, {10.0F, 0.2F}, {0.0F, 0.2F}});
    CHECK(solids.overlapsBox(car({5.0F, 0.1F}, kPi / 2.0F)));
    CHECK(solids.overlapsBox(car({5.0F, 0.1F}, 1.2F)));
    CHECK_FALSE(solids.overlapsBox(car({5.0F, 2.5F}, kPi / 2.0F)));
}

TEST_CASE("a box in the empty corner of an L-shaped building is free") {
    const CollisionMap solids = lShapedCity();
    // The inner corner is the square from (8, 8) to (20, 20). Its bounding
    // box test alone would call this solid: the L's bounding box covers it.
    CHECK_FALSE(solids.overlapsBox(car({14.0F, 14.0F}, 0.0F)));
    CHECK_FALSE(solids.overlapsBox(car({14.0F, 14.0F}, 0.7F)));
    CHECK_FALSE(solids.overlapsBox(car({14.0F, 9.5F}, 0.0F))); // 60 cm above the east arm
    CHECK(solids.overlapsBox(car({14.0F, 8.5F}, 0.0F)));       // into the east arm
    CHECK(solids.overlapsBox(car({9.0F, 14.0F}, 0.0F)));       // into the north arm
}

TEST_CASE(
    "a big box around a small building touches it, and so does a small box inside a big one") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(std::vector<Vec2>{{0, 0}, {2, 0}, {2, 2}, {0, 2}});         // a kiosk
    solids.addPolygon(std::vector<Vec2>{{10, 10}, {40, 10}, {40, 40}, {10, 40}}); // a mall

    // The kiosk lies wholly inside this box. No edges cross.
    CHECK(solids.overlapsBox({{1.0F, 1.0F}, {5.0F, 4.0F}, 0.3F}));
    // The car lies wholly inside the mall. No edges cross.
    CHECK(solids.overlapsBox(car({25.0F, 25.0F}, 1.0F)));
}

TEST_CASE("a box turned 45 degrees near a building corner") {
    // The car points along the diagonal, so its back edge faces the corner.
    // It touches when the corner is within half its length (2.2 m) of its
    // center, measured along the diagonal. A step of t along both x and y
    // is t * sqrt(2) along the diagonal, so the limit is t = 1.556 m.
    //
    // At this angle the car's axis-aligned bounding box reaches into the
    // building even when the car does not. So a bounding box test is not
    // enough here.
    const CollisionMap solids = squareCity();
    const float heading = kPi / 4.0F;

    SUBCASE("the north-east corner, at (10, 10)") {
        CHECK_FALSE(solids.overlapsBox(car({11.6F, 11.6F}, heading))); // 6 cm gap
        CHECK(solids.overlapsBox(car({11.5F, 11.5F}, heading)));       // 8 cm in
    }
    SUBCASE("the south-west corner, at (0, 0)") {
        // Here the car's front edge faces the corner.
        CHECK_FALSE(solids.overlapsBox(car({-1.6F, -1.6F}, heading)));
        CHECK(solids.overlapsBox(car({-1.5F, -1.5F}, heading)));
    }
    SUBCASE("the south-east corner, at (10, 0)") {
        // Turned the other way, the car's back edge faces this corner.
        CHECK_FALSE(solids.overlapsBox(car({11.6F, -1.6F}, -heading)));
        CHECK(solids.overlapsBox(car({11.5F, -1.5F}, -heading)));
    }
}

TEST_CASE("a box that touches a trunk or the city edge is not free") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addCircle({0.0F, 0.0F}, 0.5F);

    // These sizes are exact in a float. The back edge lies on x = 0.5.
    CHECK(solids.overlapsBox({{3.0F, 0.0F}, {2.5F, 1.0F}, 0.0F}));
    CHECK_FALSE(solids.overlapsBox({{3.01F, 0.0F}, {2.5F, 1.0F}, 0.0F}));
    // The back right corner is at (0.4, 0.4): 0.57 m from the trunk's
    // center, so it misses the 0.5 m trunk. The bounding boxes do overlap.
    CHECK_FALSE(solids.overlapsBox({{2.9F, 1.4F}, {2.5F, 1.0F}, 0.0F}));
    CHECK(solids.overlapsBox(car({0.0F, 1.0F}, kPi / 2.0F))); // parked over it

    // The city edge, at x = 50 and y = 50.
    CHECK(solids.overlapsBox({{47.5F, 0.0F}, {2.5F, 1.0F}, 0.0F})); // just touches
    CHECK_FALSE(solids.overlapsBox({{47.4F, 0.0F}, {2.5F, 1.0F}, 0.0F}));
    CHECK(solids.overlapsBox(car({0.0F, 48.0F}, kPi / 2.0F)));
    CHECK_FALSE(solids.overlapsBox(car({0.0F, 47.0F}, kPi / 2.0F)));
    CHECK(solids.overlapsBox(car({48.0F, 48.0F}, kPi / 4.0F)));
    CHECK(solids.overlapsBox(car({0.0F, -80.0F}, 0.0F))); // far outside
}

TEST_CASE("for cars, a box test leaves out trunks and poles, but not buildings or the edge") {
    CollisionMap solids = squareCity(); // the building spans x 0..10 and y 0..10
    solids.addCircle({-20.0F, 0.0F}, 0.5F);
    const TurnedBox overTrunk = car({-20.0F, 1.0F}, kPi / 2.0F);

    // A person's test, the default, counts the trunk. A car's test does not.
    CHECK(solids.overlapsBox(overTrunk));
    CHECK(solids.overlapsBox(overTrunk, SolidFilter::All));
    CHECK_FALSE(solids.overlapsBox(overTrunk, SolidFilter::CarBlockers));

    // The building, the city edge (y = 50) and a broken box still count.
    constexpr SolidFilter kCar = SolidFilter::CarBlockers;
    CHECK(solids.overlapsBox(car({5.0F, 5.0F}, 0.0F), kCar));
    CHECK(solids.overlapsBox(car({12.0F, 5.0F}, 0.0F), kCar));       // its back is at x = 9.8
    CHECK_FALSE(solids.overlapsBox(car({12.5F, 5.0F}, 0.0F), kCar)); // its back is at x = 10.3
    CHECK(solids.overlapsBox(car({0.0F, 48.0F}, kPi / 2.0F), kCar));
    CHECK(solids.overlapsBox(car({-20.0F, 1.0F}, kNaN), kCar));
}

TEST_CASE("a box with a value that is not finite counts as touching") {
    // An empty city: any finite car in the middle is free.
    const CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    const TurnedBox good = car({0.0F, 0.0F}, 0.5F);
    REQUIRE_FALSE(solids.overlapsBox(good));

    for (const float bad : {kNaN, kInfinity, -kInfinity}) {
        CAPTURE(bad);
        TurnedBox box = good;
        box.center.x = bad;
        CHECK(solids.overlapsBox(box));
        box = good;
        box.center.y = bad;
        CHECK(solids.overlapsBox(box));
        box = good;
        box.halfSize.x = bad;
        CHECK(solids.overlapsBox(box));
        box = good;
        box.halfSize.y = bad;
        CHECK(solids.overlapsBox(box));
        box = good;
        box.heading = bad;
        CHECK(solids.overlapsBox(box));

        CHECK(std::isnan(distanceToBox({bad, 0.0F}, good)));
        CHECK(circleTouchesBox({0.0F, bad}, 0.5F, good));
        CHECK(circleTouchesBox({20.0F, 0.0F}, 0.5F, box)); // box has a bad heading
    }
    CHECK(circleTouchesBox({20.0F, 0.0F}, kNaN, good)); // a NaN radius
}

TEST_CASE("distanceToBox and circleTouchesBox inside, on the edge and outside") {
    for (const float heading : {0.0F, 0.5F, kPi / 4.0F, kPi / 2.0F, 2.0F, kPi, -1.0F}) {
        CAPTURE(heading);
        const TurnedBox box = car({3.0F, -2.0F}, heading);

        // Inside.
        CHECK(distanceToBox(box.center, box) == 0.0F);
        CHECK(distanceToBox(pointOnBox(box, 1.0F, -0.3F), box) == 0.0F);
        // On the edge: the front and the left side. Turning adds tiny float
        // errors, so allow 0.1 mm.
        CHECK(distanceToBox(pointOnBox(box, 2.2F, 0.5F), box) < 1e-4F);
        CHECK(distanceToBox(pointOnBox(box, -1.0F, 0.9F), box) < 1e-4F);
        // Outside: past the front, past the right side, and past a corner.
        CHECK(distanceToBox(pointOnBox(box, 3.7F, 0.0F), box) == doctest::Approx(1.5F));
        CHECK(distanceToBox(pointOnBox(box, 0.5F, -1.6F), box) == doctest::Approx(0.7F));
        CHECK(distanceToBox(pointOnBox(box, -5.2F, 4.9F), box) == doctest::Approx(5.0F));

        // A circle 0.7 m from the right side.
        const Vec2 beside = pointOnBox(box, 0.5F, -1.6F);
        CHECK_FALSE(circleTouchesBox(beside, 0.69F, box));
        CHECK(circleTouchesBox(beside, 0.71F, box));
        // A point (radius 0) inside, and a negative radius, which counts as 0.
        CHECK(circleTouchesBox(box.center, 0.0F, box));
        CHECK(circleTouchesBox(box.center, -1.0F, box));
        CHECK_FALSE(circleTouchesBox(beside, -1.0F, box));
    }
}

TEST_CASE("signedDistanceToBox is negative inside, by the distance to the nearest edge") {
    for (const float heading : {0.0F, 0.5F, kPi / 2.0F, 2.0F, -1.0F}) {
        CAPTURE(heading);
        const TurnedBox box = car({3.0F, -2.0F}, heading);
        // Inside: 0.9 m from the sides at the center, 0.2 m from the front.
        CHECK(signedDistanceToBox(box.center, box) == doctest::Approx(-0.9F));
        CHECK(signedDistanceToBox(pointOnBox(box, 2.0F, 0.1F), box) == doctest::Approx(-0.2F));
        // On the edge, and outside: the same as distanceToBox().
        CHECK(std::abs(signedDistanceToBox(pointOnBox(box, 2.2F, 0.5F), box)) < 1e-4F);
        CHECK(signedDistanceToBox(pointOnBox(box, 3.7F, 0.0F), box) == doctest::Approx(1.5F));
        CHECK(signedDistanceToBox(pointOnBox(box, -5.2F, 4.9F), box) == doctest::Approx(5.0F));
    }
    CHECK(std::isnan(signedDistanceToBox({kNaN, 0.0F}, car({0.0F, 0.0F}, 0.0F))));
    CHECK(std::isnan(signedDistanceToBox({1.0F, 1.0F}, car({0.0F, 0.0F}, kInfinity))));
}

TEST_CASE("nearestOnBox keeps a point inside and moves a point outside onto the edge") {
    for (const float heading : {0.0F, 0.5F, kPi / 2.0F, 2.0F, -1.0F}) {
        CAPTURE(heading);
        const TurnedBox box = car({3.0F, -2.0F}, heading);
        const auto near = [](Vec2 a, Vec2 b) {
            return std::hypot(a.x - b.x, a.y - b.y) < 1e-4F; // 0.1 mm of float error
        };
        // Inside: the point itself.
        const Vec2 inside = pointOnBox(box, 1.0F, -0.3F);
        CHECK(near(nearestOnBox(inside, box), inside));
        // Past the front: straight back onto the front edge.
        CHECK(near(nearestOnBox(pointOnBox(box, 3.7F, 0.2F), box), pointOnBox(box, 2.2F, 0.2F)));
        // Past the left side.
        CHECK(near(nearestOnBox(pointOnBox(box, -1.0F, 2.0F), box), pointOnBox(box, -1.0F, 0.9F)));
        // Past a corner: the corner itself.
        CHECK(
            near(nearestOnBox(pointOnBox(box, -5.0F, -4.0F), box), pointOnBox(box, -2.2F, -0.9F)));
    }
    const Vec2 broken = nearestOnBox({kNaN, 0.0F}, car({0.0F, 0.0F}, 0.0F));
    CHECK_FALSE(isFinite(broken));
    CHECK_FALSE(isFinite(nearestOnBox({1.0F, 1.0F}, car({0.0F, 0.0F}, kInfinity))));
}

// ---- Gaps too narrow for the player (#266) ----

namespace {

// A box from `lo` to `hi`, counter-clockwise.
std::vector<Vec2> boxRing(Vec2 lo, Vec2 hi) {
    return {lo, {hi.x, lo.y}, hi, {lo.x, hi.y}};
}

// Two 10 m long boxes, one above the other, with `gap` meters between them.
CollisionMap twoBoxes(float gap) {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(boxRing({0.0F, 0.0F}, {10.0F, 2.0F}));
    solids.addPolygon(boxRing({0.0F, -gap - 2.0F}, {10.0F, -gap}));
    return solids;
}

// How much the gap in wedgeCity() widens per meter east: 2 degrees.
const float kWedgeSlope = std::tan(2.0F * std::numbers::pi_v<float> / 180.0F);

// A house and a garden wall below it, as in Rosh HaAyin at (-694.3, 146.8).
// The house's south face lies on y = 0. The wall's north face starts 0.5 m
// below it at x = 0 and turns 2 degrees away, so the gap between them
// widens from 0.5 m at x = 0 to about 1.2 m at x = 20.
CityMap wedgeCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-50.0F, -50.0F};
    map.city.boundsMax = {50.0F, 50.0F};
    MapBuilding house;
    house.height = 6.0F;
    house.footprint = boxRing({0.0F, 0.0F}, {20.0F, 8.0F});
    map.buildings.push_back(house);
    // The wall is a building here too: the map file has no walls, but a
    // building is the same kind of solid polygon.
    const float drop = 20.0F * kWedgeSlope;
    MapBuilding wall;
    wall.height = 1.2F;
    wall.footprint = {{0.0F, -0.8F}, {20.0F, -0.8F - drop}, {20.0F, -0.5F - drop}, {0.0F, -0.5F}};
    map.buildings.push_back(wall);
    return map;
}

// Runs the player from `start` in direction `in` for `inSteps` steps, then
// back the other way for 40 steps. Every step, it checks that the player
// never moves faster than a run and that the world stays healthy. Returns
// how far the player got from `start` in direction `in`, at most.
float runInAndBack(World& world, Vec2 start, Vec2 in, int inSteps) {
    world.placePlayer(start);
    const float inLength = std::hypot(in.x, in.y);
    float reach = 0.0F;
    for (int step = 0; step < inSteps + 40; ++step) {
        InputState input;
        input.run = true;
        input.move = step < inSteps ? in : Vec2{-in.x, -in.y};
        world.update(input);
        const Vec2 p = world.playerPosition();
        reach = std::max(reach, (((p.x - start.x) * in.x) + ((p.y - start.y) * in.y)) / inLength);
        CHECK_FALSE(fasterThanRun(world.previousPlayerPosition(), p));
        const std::vector<std::string> broken = world.checkInvariants();
        if (!broken.empty()) {
            FAIL(broken.front()); // one failure says enough
        }
    }
    return reach;
}

} // namespace

TEST_CASE("a gap narrower than the player between two solids is filled") {
    CollisionMap solids = twoBoxes(0.8F);
    // Before: the middle of the gap is free.
    CHECK_FALSE(solids.overlaps({5.0F, -0.4F}, 0.0F));

    CHECK(solids.closeNarrowGaps() == 1);
    REQUIRE(solids.polygons().size() == 3);
    // After: the whole gap is solid, from end to end.
    for (const float x : {0.1F, 5.0F, 9.9F}) {
        CAPTURE(x);
        CHECK(solids.overlaps({x, -0.4F}, 0.0F));
    }
    // Past the ends of the boxes there is no gap, so nothing is filled.
    CHECK_FALSE(solids.overlaps({-0.5F, -0.4F}, 0.0F));
    CHECK_FALSE(solids.overlaps({10.5F, -0.4F}, 0.0F));
    // The fill stops a car too, like the solids on both sides of it.
    const TurnedBox car{.center = {5.0F, -0.4F}, .halfSize = {2.0F, 0.1F}, .heading = 0.0F};
    CHECK(solids.overlapsBox(car, SolidFilter::CarBlockers));

    // Box2D gets the fill too: 2 triangles for each of the 3 boxes.
    PhysicsWorld physics;
    const CityColliders colliders = addCityColliders(physics, solids);
    CHECK(colliders.triangleShapes == 6);
    CHECK(colliders.skippedSlivers == 0);
}

TEST_CASE("a gap the player fits through stays open") {
    // Just wider than kNarrowGapWidth: open. Just narrower: filled.
    CollisionMap wide = twoBoxes(kNarrowGapWidth + 0.01F);
    CHECK(wide.closeNarrowGaps() == 0);
    CHECK_FALSE(wide.overlaps({5.0F, -0.4F}, 0.0F));
    CollisionMap narrow = twoBoxes(kNarrowGapWidth - 0.01F);
    CHECK(narrow.closeNarrowGaps() == 1);

    // Two solids that touch leave no gap, so there is nothing to fill.
    CHECK(twoBoxes(0.0F).closeNarrowGaps() == 0);
}

TEST_CASE("a gap that narrows is filled only where it is narrower than the player") {
    const CityMap map = wedgeCity();
    CollisionMap solids(map.city.boundsMin, map.city.boundsMax);
    for (const MapBuilding& building : map.buildings) {
        solids.addPolygon(building.footprint);
    }
    CHECK(solids.closeNarrowGaps() == 1);

    // The gap is kNarrowGapWidth wide here. West of it the fill closes the
    // gap. East of it the gap stays open.
    const float end = (kNarrowGapWidth - 0.5F) / kWedgeSlope;
    const auto middle = [](float x) { return Vec2{x, -(0.5F + (x * kWedgeSlope)) / 2.0F}; };
    CHECK(solids.overlaps(middle(1.0F), 0.0F));
    CHECK(solids.overlaps(middle(end - 0.1F), 0.0F));
    CHECK_FALSE(solids.overlaps(middle(end + 0.1F), 0.0F));
    CHECK_FALSE(solids.overlaps(middle(19.0F), 0.0F));
}

TEST_CASE("a wall that meets a house at a right angle leaves its corners open") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(boxRing({0.0F, 0.0F}, {10.0F, 10.0F}));   // the house
    solids.addPolygon(boxRing({10.0F, 4.85F}, {20.0F, 5.15F})); // the wall, out east
    CHECK(solids.closeNarrowGaps() == 0);
    // The player still fits into the corner between them.
    const float r = kPlayerRadius;
    CHECK_FALSE(solids.overlaps({10.0F + r + 0.01F, 5.15F + r + 0.01F}, r));
}

TEST_CASE("the arms of a U-shaped building closer than the player are filled") {
    // A 10 m square with a slot cut into it from the north side.
    const auto slotted = [](float slot) {
        CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
        const float west = 5.0F - (slot / 2.0F);
        const float east = 5.0F + (slot / 2.0F);
        solids.addPolygon(std::vector<Vec2>{
            {0, 0}, {10, 0}, {10, 10}, {east, 10}, {east, 3}, {west, 3}, {west, 10}, {0, 10}});
        return solids;
    };
    CollisionMap narrow = slotted(0.6F);
    CHECK(narrow.closeNarrowGaps() == 1);
    CHECK(narrow.overlaps({5.0F, 6.0F}, 0.0F));
    CollisionMap wide = slotted(1.5F);
    CHECK(wide.closeNarrowGaps() == 0);
    CHECK_FALSE(wide.overlaps({5.0F, 6.0F}, 0.0F));
}

TEST_CASE("a gap between a building and the city edge is filled") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(boxRing({-10.0F, 40.0F}, {10.0F, 49.4F})); // 0.6 m from the north edge
    CHECK(solids.closeNarrowGaps() == 1);
    CHECK(solids.overlaps({0.0F, 49.7F}, 0.0F));
}

TEST_CASE("closeNarrowGaps does nothing for a width that is not a positive number") {
    for (const float width : {0.0F, -1.0F, kNaN, kInfinity}) {
        CAPTURE(width);
        CollisionMap solids = twoBoxes(0.5F);
        CHECK(solids.closeNarrowGaps(width) == 0);
        CHECK(solids.polygons().size() == 2);
    }
}

TEST_CASE(
    "the player running in and out of a gap narrower than itself never goes faster than a run") {
    // Without the fill, the player sank into both sides of the gap. Box2D
    // pushed it out of both, and the pushes added up along the gap. The
    // player then shot out east at up to 15 m/s (#266).
    World world(wedgeCity());
    REQUIRE(world.solids().has_value());
    CHECK(world.solids()->polygons().size() == 3); // the house, the wall and the fill

    // Start east, where the gap is 1.3 m wide. Run west into the gap, then
    // turn and run back out. Different run lengths and slants reach the
    // gap at different speeds and depths.
    const float startX = (1.3F - 0.5F) / kWedgeSlope;
    float reach = 0.0F;
    for (const int inSteps : {10, 15, 20, 25, 30, 40, 60, 90}) {
        for (const float slant : {0.0F, 0.1F, -0.1F, 0.3F, -0.3F}) {
            CAPTURE(inSteps);
            CAPTURE(slant);
            reach = std::max(reach, runInAndBack(world, {startX, -0.65F}, {-1.0F, slant}, inSteps));
        }
    }
    // The player really reached the part of the gap that is less than 1 m
    // wide, where it touches both sides.
    CHECK(startX - reach < (1.0F - 0.5F) / kWedgeSlope);
}

TEST_CASE("a trunk near a wall gets no fill, and the player running past it never goes faster than "
          "a run") {
    for (const float gap : {0.6F, 0.8F, 0.88F}) {
        CAPTURE(gap);
        // A house whose south face lies on y = 0, and a tree in front of it.
        CityMap map;
        map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
        map.city.boundsMin = {-50.0F, -50.0F};
        map.city.boundsMax = {50.0F, 50.0F};
        MapBuilding house;
        house.height = 6.0F;
        house.footprint = boxRing({-20.0F, 0.0F}, {20.0F, 8.0F});
        map.buildings.push_back(house);
        CityProps props;
        Plant tree;
        tree.kind = PlantKind::Tree;
        tree.position = {0.0F, -gap - (kTreeTrunkWidth / 2.0F)};
        props.plants.push_back(tree);
        World world(map, props);
        REQUIRE(world.solids().has_value());
        CHECK(world.solids()->polygons().size() == 1); // only the house: no fill

        // Run east along the house's face into the gap, then back west. The
        // trunk is 6 m east of the start: a run of 0.5 s or more reaches it.
        float reach = 0.0F;
        for (const int inSteps : {30, 45, 60}) {
            for (const float slant : {0.0F, 0.2F, -0.2F}) {
                CAPTURE(inSteps);
                CAPTURE(slant);
                reach = std::max(
                    reach, runInAndBack(world, {-6.0F, -kPlayerRadius}, {1.0F, slant}, inSteps));
            }
        }
        CHECK(reach > 5.0F); // the player really got to the trunk
    }
}

TEST_CASE("lengthInside measures how much of a line is inside solids") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(kLShape);
    solids.addCircle({-20.0F, 0.0F}, 0.5F);

    // Straight through one arm of the L, which is 8 m wide, either way.
    CHECK(solids.lengthInside({15.0F, -5.0F}, {15.0F, 30.0F}) == doctest::Approx(8.0F));
    CHECK(solids.lengthInside({15.0F, 30.0F}, {15.0F, -5.0F}) == doctest::Approx(8.0F));
    // Through both arms, with the free corner between them: (18, 0) to
    // (0, 18) leaves the L at (10, 8) and comes back in at (8, 10).
    CHECK(solids.lengthInside({20.0F, -2.0F}, {-2.0F, 20.0F}) ==
          doctest::Approx(16.0F * std::numbers::sqrt2_v<float>));
    // The line stops 1 m inside, or starts and ends inside.
    CHECK(solids.lengthInside({15.0F, -5.0F}, {15.0F, 1.0F}) == doctest::Approx(1.0F));
    CHECK(solids.lengthInside({2.0F, 2.0F}, {2.0F, 5.0F}) == doctest::Approx(3.0F));
    // Through the middle of the trunk, and off its middle.
    CHECK(solids.lengthInside({-30.0F, 0.0F}, {-10.0F, 0.0F}) == doctest::Approx(1.0F));
    CHECK(solids.lengthInside({-30.0F, 0.3F}, {-10.0F, 0.3F}) == doctest::Approx(0.8F));
    CHECK(solids.lengthInside({-30.0F, 0.6F}, {-10.0F, 0.6F}) == 0.0F);
    CHECK(solids.lengthInside({-20.0F, 0.0F}, {-10.0F, 0.0F}) == doctest::Approx(0.5F));

    // Free ways: the empty corner of the L, a line that stops at the wall,
    // one that points away from it, and one with no length.
    CHECK(solids.lengthInside({10.0F, 10.0F}, {30.0F, 30.0F}) == 0.0F);
    CHECK(solids.lengthInside({15.0F, -5.0F}, {15.0F, 0.0F}) == doctest::Approx(0.0F));
    CHECK(solids.lengthInside({15.0F, -5.0F}, {15.0F, -30.0F}) == 0.0F);
    CHECK(solids.lengthInside({2.0F, 2.0F}, {2.0F, 2.0F}) == 0.0F);
    // Through the L's corner point (20, 0) only, with nothing inside.
    CHECK(solids.lengthInside({15.0F, -5.0F}, {25.0F, 5.0F}) == doctest::Approx(0.0F));

    // Through two corners of a diamond, exactly. Then past its tip only.
    CollisionMap diamond({-50.0F, -50.0F}, {50.0F, 50.0F});
    diamond.addPolygon(std::vector<Vec2>{{-5.0F, 0.0F}, {0.0F, -5.0F}, {5.0F, 0.0F}, {0.0F, 5.0F}});
    CHECK(diamond.lengthInside({-9.0F, 0.0F}, {20.0F, 0.0F}) == doctest::Approx(10.0F));
    CHECK(diamond.lengthInside({0.0F, 20.0F}, {0.0F, -9.0F}) == doctest::Approx(10.0F));
    CHECK(diamond.lengthInside({-9.0F, 5.0F}, {20.0F, 5.0F}) == doctest::Approx(0.0F));

    // Everything outside the bounds is solid.
    CHECK(solids.lengthInside({40.0F, -20.0F}, {57.0F, -20.0F}) == doctest::Approx(7.0F));
    CHECK(solids.lengthInside({-60.0F, 40.0F}, {60.0F, 40.0F}) == doctest::Approx(20.0F));
    CHECK(solids.lengthInside({60.0F, 0.0F}, {70.0F, 0.0F}) == doctest::Approx(10.0F));

    // Overlapping solids count once. A long line passes many grid cells, and
    // a solid listed in several of them counts once too.
    solids.addPolygon(
        std::vector<Vec2>{{12.0F, -1.0F}, {18.0F, -1.0F}, {18.0F, 4.0F}, {12.0F, 4.0F}});
    CHECK(solids.lengthInside({15.0F, -5.0F}, {15.0F, 30.0F}) == doctest::Approx(9.0F));
    CollisionMap wide({-200.0F, -200.0F}, {200.0F, 200.0F});
    wide.addPolygon(
        std::vector<Vec2>{{-150.0F, -5.0F}, {150.0F, -5.0F}, {150.0F, 5.0F}, {-150.0F, 5.0F}});
    CHECK(wide.lengthInside({-190.0F, 0.0F}, {190.0F, 0.0F}) == doctest::Approx(300.0F));

    // A broken value gives NaN, so a check can report it.
    CHECK(std::isnan(solids.lengthInside({std::nanf(""), 0.0F}, {1.0F, 0.0F})));
    CHECK(std::isnan(
        solids.lengthInside({0.0F, 0.0F}, {std::numeric_limits<float>::infinity(), 0.0F})));
}

TEST_CASE("a line right past an inner corner of a building still counts") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(kLShape); // its inner corner is at (8, 8)
    const auto check = [&solids](Vec2 from, Vec2 to, float expected) {
        CHECK(solids.lengthInside(from, to) == doctest::Approx(expected));
        CHECK(solids.lengthInside(to, from) == doctest::Approx(expected));
    };
    // Both ends are deep inside the L, and the line passes its inner corner at
    // 4 mm. So right there, one side of the line is free. The corner lies beside
    // another place of the line each time, also beside its very middle.
    constexpr float kNear = 8.0F - 0.003F;
    for (const float before : {0.5F, 2.0F, 6.0F}) {
        for (const float after : {0.5F, 2.0F, 6.0F}) {
            CAPTURE(before);
            CAPTURE(after);
            check({kNear - before, kNear + before}, {kNear + after, kNear - after},
                  (before + after) * std::numbers::sqrt2_v<float>);
        }
    }

    // Along the inner side y = 8. The first 12 m only graze the wall. Past the
    // corner, the line is inside: for 5 cm, and then for all 8 m to the end.
    check({25.0F, 8.0F}, {7.95F, 8.0F}, 8.0F - 7.95F);
    check({25.0F, 8.0F}, {-5.0F, 8.0F}, 8.0F);
}

TEST_CASE("a line that grazes a solid has no length inside it") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(
        std::vector<Vec2>{{0.0F, 0.0F}, {10.0F, 0.0F}, {10.0F, 10.0F}, {0.0F, 10.0F}});
    // One line along each side, moved `in` meters toward the inside. Each one
    // starts before the side and ends past it.
    struct Side {
        const char* name = "";
        Vec2 from;
        Vec2 to;
        Vec2 inward;
    };
    const auto check = [&solids](const std::vector<Side>& sides, float in, float expected) {
        for (const Side& side : sides) {
            CAPTURE(side.name);
            CAPTURE(in);
            const Vec2 from{side.from.x + (side.inward.x * in), side.from.y + (side.inward.y * in)};
            const Vec2 to{side.to.x + (side.inward.x * in), side.to.y + (side.inward.y * in)};
            CHECK(solids.lengthInside(from, to) == doctest::Approx(expected));
            CHECK(solids.lengthInside(to, from) == doctest::Approx(expected));
        }
    };
    const std::vector<Side> square{
        {"bottom", {-5.0F, 0.0F}, {15.0F, 0.0F}, {0.0F, 1.0F}},
        {"top", {-5.0F, 10.0F}, {15.0F, 10.0F}, {0.0F, -1.0F}},
        {"left", {0.0F, -5.0F}, {0.0F, 15.0F}, {1.0F, 0.0F}},
        {"right", {10.0F, -5.0F}, {10.0F, 15.0F}, {-1.0F, 0.0F}},
    };
    // The four sides of the city: outside them, everything is solid.
    const std::vector<Side> city{
        {"south", {-40.0F, -50.0F}, {40.0F, -50.0F}, {0.0F, -1.0F}},
        {"north", {-40.0F, 50.0F}, {40.0F, 50.0F}, {0.0F, 1.0F}},
        {"west", {-50.0F, -40.0F}, {-50.0F, 40.0F}, {-1.0F, 0.0F}},
        {"east", {50.0F, -40.0F}, {50.0F, 40.0F}, {1.0F, 0.0F}},
    };
    for (const float in : {-0.005F, -0.0001F, 0.0F, 0.0001F, 0.005F}) {
        check(square, in, 0.0F);
        check(city, in, 0.0F);
    }
    // 2 cm inside is no graze.
    check(square, 0.02F, 10.0F);
    check(city, 0.02F, 80.0F);

    // Straight out over each side of the city: 5 m of it are outside.
    for (const Vec2 way :
         {Vec2{1.0F, 0.0F}, Vec2{-1.0F, 0.0F}, Vec2{0.0F, 1.0F}, Vec2{0.0F, -1.0F}}) {
        CAPTURE(way.x);
        CAPTURE(way.y);
        const Vec2 inside{(way.x * 40.0F) + 20.0F * way.y, (way.y * 40.0F) + 20.0F * way.x};
        const Vec2 outside{inside.x + (way.x * 15.0F), inside.y + (way.y * 15.0F)};
        CHECK(solids.lengthInside(inside, outside) == doctest::Approx(5.0F));
        CHECK(solids.lengthInside(outside, inside) == doctest::Approx(5.0F));
    }

    // A line that crosses a side at a flat angle does get inside: it goes in
    // at (5, 0), and is 10 cm deep at the other end.
    CHECK(solids.lengthInside({0.0F, -0.1F}, {10.0F, 0.1F}) ==
          doctest::Approx(5.0F).epsilon(0.001));

    // A circle is not like that. 5 mm inside its rim, the line still counts.
    solids.addCircle({-20.0F, 0.0F}, 0.5F);
    CHECK(solids.lengthInside({-30.0F, 0.495F}, {-10.0F, 0.495F}) ==
          doctest::Approx(0.141F).epsilon(0.01));
}
