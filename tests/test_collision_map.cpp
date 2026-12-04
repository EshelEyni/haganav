#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/physics_world.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <filesystem>
#include <limits>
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
