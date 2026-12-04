#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/plants.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <numbers>
#include <vector>

using namespace haganav::core;

namespace {

const std::filesystem::path kDataDir = HAGANAV_TEST_DATA_DIR;

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr int kStepsPerSecond = kSimHz;

// Box2D lets a body rest a few millimeters into a wall. Checks on a pushed
// body allow this much.
constexpr float kSkin = 0.02F;

// A runner that slides along a wall gets a tiny bump where two of the
// wall's shapes meet. Box2D pushes it off the wall for one step, then it
// is back. The bump grows with the speed: up to about 2.5 cm at 14 m/s.
// That is a quarter of a pixel at the default zoom. Checks on a sliding
// body allow this much.
constexpr float kCornerBump = 0.03F;

// Half of each solid's width: the distance from its center line (or its
// center) to its face.
constexpr float kHalfWall = kWallThickness / 2.0F;
constexpr float kTreeRadius = kTreeTrunkWidth / 2.0F;
constexpr float kPalmRadius = kPalmTrunkWidth / 2.0F;
constexpr float kPoleRadius = kLampPoleWidth / 2.0F;

// A city with no buildings: open ground in every direction from the origin,
// where the player starts.
CityMap openCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-100.0F, -100.0F};
    map.city.boundsMax = {100.0F, 100.0F};
    return map;
}

GardenWall wallFrom(Vec2 a, Vec2 b) {
    GardenWall wall;
    wall.a = a;
    wall.b = b;
    wall.height = 1.2F;
    return wall;
}

Plant plantAt(PlantKind kind, Vec2 position) {
    Plant plant;
    plant.kind = kind;
    plant.position = position;
    plant.height = 3.0F;
    plant.radius = 1.5F;
    return plant;
}

StreetLamp lampAt(Vec2 foot) {
    return StreetLamp{foot, {1.0F, 0.0F}};
}

// One of each prop, well apart, all south of the origin:
// - a wall along y = -10, from x = -10 to x = 10
// - a tree at (20, -20), a palm at (30, -20), a lamp pole at (40, -20)
// - a bush at (-20, -20) and a bougainvillea at (-30, -20)
CityProps oneOfEach() {
    CityProps props;
    props.walls.push_back(wallFrom({-10.0F, -10.0F}, {10.0F, -10.0F}));
    props.plants.push_back(plantAt(PlantKind::Tree, {20.0F, -20.0F}));
    props.plants.push_back(plantAt(PlantKind::Palm, {30.0F, -20.0F}));
    props.plants.push_back(plantAt(PlantKind::Bush, {-20.0F, -20.0F}));
    props.plants.push_back(plantAt(PlantKind::Bougainvillea, {-30.0F, -20.0F}));
    props.lamps.push_back(lampAt({40.0F, -20.0F}));
    return props;
}

InputState moving(Vec2 move, bool run = false) {
    InputState input;
    input.move = move;
    input.run = run;
    return input;
}

// Feeds the same input to the world for `seconds`.
void hold(World& world, const InputState& input, float seconds) {
    const int steps = static_cast<int>(std::lround(seconds * static_cast<float>(kStepsPerSecond)));
    for (int i = 0; i < steps; ++i) {
        world.update(input);
    }
}

// Pushes a round body at `velocity` for `seconds`, like a player who holds a
// key down: the velocity is set again before every step. Returns where the
// body ends up.
Vec2 push(PhysicsWorld& physics, b2BodyId body, Vec2 velocity, float seconds) {
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i) {
        physics.setVelocity(body, velocity);
        physics.step(kStep);
    }
    return physics.position(body);
}

} // namespace

TEST_CASE("placeCityProps places the same props as the placers it calls") {
    const MapLoadResult loaded = loadCityMap(kDataDir / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    const CityMap& map = *loaded.map;

    const CityProps props = placeCityProps(map);
    const std::vector<GardenWall> walls = placeGardenWalls(map, kWallSeed);
    const std::vector<Plant> plants = placePlants(map, kPlantSeed, walls);
    const std::vector<StreetLamp> lamps = placeStreetLamps(map);

    REQUIRE(props.walls.size() == walls.size());
    REQUIRE(props.plants.size() == plants.size());
    REQUIRE(props.lamps.size() == lamps.size());
    CHECK_FALSE(props.plants.empty()); // the sample city has gardens
    for (std::size_t i = 0; i < walls.size(); ++i) {
        CHECK(props.walls[i].a.x == walls[i].a.x);
        CHECK(props.walls[i].a.y == walls[i].a.y);
        CHECK(props.walls[i].b.x == walls[i].b.x);
        CHECK(props.walls[i].b.y == walls[i].b.y);
    }
    for (std::size_t i = 0; i < plants.size(); ++i) {
        CHECK(props.plants[i].kind == plants[i].kind);
        CHECK(props.plants[i].position.x == plants[i].position.x);
        CHECK(props.plants[i].position.y == plants[i].position.y);
    }
    for (std::size_t i = 0; i < lamps.size(); ++i) {
        CHECK(props.lamps[i].foot.x == lamps[i].foot.x);
        CHECK(props.lamps[i].foot.y == lamps[i].foot.y);
    }
}

TEST_CASE("a player-sized circle touches a wall, a trunk and a pole, but not a bush") {
    const CollisionMap solids = makeCollisionMap(openCity(), oneOfEach());
    CHECK(solids.polygons().size() == 1); // the wall's box
    CHECK(solids.circles().size() == 3);  // the tree, the palm and the pole

    constexpr float r = kPlayerRadius;
    constexpr float kHair = 0.01F;

    // The wall: on its center line, against its long face, and past its end.
    CHECK(solids.overlaps({0.0F, -10.0F}, r));
    CHECK(solids.overlaps({0.0F, -10.0F + kHalfWall + r - kHair}, r));
    CHECK_FALSE(solids.overlaps({0.0F, -10.0F + kHalfWall + r + kHair}, r));
    CHECK(solids.overlaps({10.0F + r - kHair, -10.0F}, r));
    CHECK_FALSE(solids.overlaps({10.0F + r + kHair, -10.0F}, r));

    // The trunks and the pole: solid out to their drawn width.
    CHECK(solids.overlaps({20.0F + kTreeRadius + r - kHair, -20.0F}, r));
    CHECK_FALSE(solids.overlaps({20.0F + kTreeRadius + r + kHair, -20.0F}, r));
    CHECK(solids.overlaps({30.0F, -20.0F - kPalmRadius - r + kHair}, r));
    CHECK_FALSE(solids.overlaps({30.0F, -20.0F - kPalmRadius - r - kHair}, r));
    CHECK(solids.overlaps({40.0F - kPoleRadius - r + kHair, -20.0F}, r));
    CHECK_FALSE(solids.overlaps({40.0F - kPoleRadius - r - kHair, -20.0F}, r));

    // Bushes and bougainvillea are walk-through, even right at the root.
    CHECK_FALSE(solids.overlaps({-20.0F, -20.0F}, r));
    CHECK_FALSE(solids.overlaps({-30.0F, -20.0F}, r));
}

TEST_CASE("the city world counts the prop shapes and stays healthy") {
    const World world(openCity(), oneOfEach());
    CHECK(world.colliders().triangleShapes == 2); // the wall's box is 2 triangles
    CHECK(world.colliders().circleShapes == 3);
    CHECK(world.colliders().skippedSlivers == 0);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("bad props are left out") {
    CityProps props;
    props.walls.push_back(wallFrom({5.0F, 5.0F}, {5.0F, 5.0F})); // no length
    props.plants.push_back(
        plantAt(PlantKind::Tree, {std::numeric_limits<float>::quiet_NaN(), 0.0F}));
    const CollisionMap solids = makeCollisionMap(openCity(), props);
    CHECK(solids.polygons().empty());
    CHECK(solids.circles().empty());

    CollisionMap direct({-50.0F, -50.0F}, {50.0F, 50.0F});
    direct.addCircle({0.0F, 0.0F}, 0.0F);
    direct.addCircle({0.0F, 0.0F}, -1.0F);
    direct.addCircle({0.0F, 0.0F}, std::numeric_limits<float>::quiet_NaN());
    direct.addCircle({0.0F, 0.0F}, std::numeric_limits<float>::infinity());
    CHECK(direct.circles().empty());
}

TEST_CASE("a body pushed into a wall, a trunk or a pole for 2 s stops at it") {
    const CollisionMap solids = makeCollisionMap(openCity(), oneOfEach());
    PhysicsWorld physics;
    const CityColliders colliders = addCityColliders(physics, solids);
    CHECK(physics.shapesOn(colliders.body) == 2 + 3 + kCityEdgeBoxes);
    constexpr float r = kPlayerRadius;

    // Each case starts the body 5 m north of the solid and pushes it south
    // at 6 m/s. Without the solid, 2 s would carry it 12 m.
    SUBCASE("the wall") {
        const b2BodyId body = physics.addDynamicCircle({0.0F, -5.0F}, r);
        const Vec2 end = push(physics, body, {0.0F, -6.0F}, 2.0F);
        CHECK(end.x == doctest::Approx(0.0F));
        CHECK(end.y == doctest::Approx(-10.0F + kHalfWall + r).epsilon(0.01));
        CHECK_FALSE(solids.overlaps(end, r - kSkin));
    }
    SUBCASE("a tree trunk") {
        const b2BodyId body = physics.addDynamicCircle({20.0F, -15.0F}, r);
        const Vec2 end = push(physics, body, {0.0F, -6.0F}, 2.0F);
        CHECK(end.x == doctest::Approx(20.0F));
        CHECK(end.y == doctest::Approx(-20.0F + kTreeRadius + r).epsilon(0.01));
        CHECK_FALSE(solids.overlaps(end, r - kSkin));
    }
    SUBCASE("a lamp pole") {
        const b2BodyId body = physics.addDynamicCircle({40.0F, -15.0F}, r);
        const Vec2 end = push(physics, body, {0.0F, -6.0F}, 2.0F);
        CHECK(end.x == doctest::Approx(40.0F));
        CHECK(end.y == doctest::Approx(-20.0F + kPoleRadius + r).epsilon(0.01));
        CHECK_FALSE(solids.overlaps(end, r - kSkin));
    }
}

TEST_CASE("the player cannot walk through a garden wall, a trunk or a pole") {
    // Each case puts one solid 5 m north of the player's start, at the
    // origin. The player runs north at it for 1 s, then walks into it for
    // 3 s. Without the solid, that is over 17 m.
    CityProps props;
    float face = 0.0F; // the y of the solid's south face
    SUBCASE("a garden wall") {
        props.walls.push_back(wallFrom({-10.0F, 5.0F}, {10.0F, 5.0F}));
        face = 5.0F - kHalfWall;
    }
    SUBCASE("a tree trunk") {
        props.plants.push_back(plantAt(PlantKind::Tree, {0.0F, 5.0F}));
        face = 5.0F - kTreeRadius;
    }
    SUBCASE("a palm trunk") {
        props.plants.push_back(plantAt(PlantKind::Palm, {0.0F, 5.0F}));
        face = 5.0F - kPalmRadius;
    }
    SUBCASE("a lamp pole") {
        props.lamps.push_back(lampAt({0.0F, 5.0F}));
        face = 5.0F - kPoleRadius;
    }
    World world(openCity(), props);
    // Run for the first second, then walk. Keep the deepest the player gets
    // into the solid at any step, not only at the end.
    float deepest = 0.0F;
    for (int i = 0; i < 4 * kStepsPerSecond; ++i) {
        world.update(moving({0.0F, 1.0F}, i < kStepsPerSecond));
        deepest = std::max(deepest, world.playerPosition().y + kPlayerRadius - face);
    }
    const Vec2 end = world.playerPosition();
    CHECK(end.y + kPlayerRadius <= face + kSkin); // outside, at most a skin in
    CHECK(end.y + kPlayerRadius >= face - kSkin); // and touching it
    CHECK(end.x == doctest::Approx(0.0F));        // no sideways drift
    CHECK(deepest < kSkin);                       // even while it ran into it
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the player walks through bushes and bougainvillea") {
    CityProps props;
    props.plants.push_back(plantAt(PlantKind::Bush, {0.0F, 3.0F}));
    props.plants.push_back(plantAt(PlantKind::Bougainvillea, {0.0F, 6.0F}));
    World world(openCity(), props);
    hold(world, moving({0.0F, 1.0F}), 3.0F);
    CHECK(world.playerPosition().y > 9.0F);
    CHECK(world.playerPosition().x == doctest::Approx(0.0F));
    CHECK(world.colliders().circleShapes == 0);
}

TEST_CASE("a player-sized circle fits through a garden wall's gate") {
    // Two wall runs along y = 4 with a gate gap of kGateWidth around x = 0,
    // as placeGardenWalls() leaves on a plot's street side.
    constexpr float kGateHalf = kGateWidth / 2.0F;
    CityProps props;
    props.walls.push_back(wallFrom({-10.0F, 4.0F}, {-kGateHalf, 4.0F}));
    props.walls.push_back(wallFrom({kGateHalf, 4.0F}, {10.0F, 4.0F}));

    // In the middle of the gate the circle touches nothing. Moved sideways
    // by more than the spare room, it touches a gate post.
    const CollisionMap solids = makeCollisionMap(openCity(), props);
    const float spare = kGateHalf - kPlayerRadius;
    REQUIRE(spare > 0.0F);
    CHECK_FALSE(solids.overlaps({0.0F, 4.0F}, kPlayerRadius));
    CHECK(solids.overlaps({spare + 0.01F, 4.0F}, kPlayerRadius));

    // The player at the origin walks north through the gate.
    World world(openCity(), props);
    hold(world, moving({0.0F, 1.0F}), 3.0F);
    CHECK(world.playerPosition().y > 4.0F + 2.0F);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the player slides along a garden wall made of many runs") {
    // A long wall along y = 1, made of 8 m runs joined end to end, as walls
    // meet between two plots. Each run is 2 triangles in Box2D. A circle
    // that slides along such a wall could catch where two runs meet. This
    // test makes sure it does not.
    CityProps props;
    for (float x = -20.0F; x < 60.0F; x += 8.0F) {
        props.walls.push_back(wallFrom({x, 1.0F}, {x + 8.0F, 1.0F}));
    }
    World world(openCity(), props);
    REQUIRE(world.colliders().triangleShapes == 2 * static_cast<int>(props.walls.size()));
    const float face = 1.0F - kHalfWall;
    REQUIRE(world.playerPosition().y + kPlayerRadius < face);

    // Run north-east: north presses into the wall, east slides along it.
    const InputState northEast = moving({1.0F, 1.0F}, true);
    const float alongSpeed = kRunSpeed / std::numbers::sqrt2_v<float>;
    hold(world, northEast, 1.0F); // reach the wall and settle on it
    REQUIRE(std::abs(world.playerPosition().y + kPlayerRadius - face) < kSkin);

    // Slide 35 m, past the joints at x = 12, 20, 28, 36 and 44. The wall
    // ends at x = 60, so the slide stops well before its end.
    const float startX = world.playerPosition().x;
    const auto slideSteps = static_cast<int>(35.0F / (alongSpeed * kStep));
    REQUIRE(startX + 35.0F < 55.0F);
    float slowestStep = std::numeric_limits<float>::max();
    float lowestY = world.playerPosition().y;
    float highestY = world.playerPosition().y;
    for (int i = 0; i < slideSteps; ++i) {
        world.update(northEast);
        const Vec2 now = world.playerPosition();
        slowestStep = std::min(slowestStep, now.x - world.previousPlayerPosition().x);
        lowestY = std::min(lowestY, now.y);
        highestY = std::max(highestY, now.y);
    }
    // A snag would show as a step much slower than the rest, or as a bump
    // that pushes the player away from the wall.
    const float freeStep = alongSpeed * kStep;
    CHECK(slowestStep > 0.9F * freeStep);
    CHECK(highestY + kPlayerRadius <= face + kSkin);     // never inside the wall
    CHECK(lowestY + kPlayerRadius > face - kCornerBump); // never pushed far off it
    const float slid = world.playerPosition().x - startX;
    CHECK(slid > 0.99F * freeStep * static_cast<float>(slideSteps));
    CHECK(world.playerPosition().x > 36.0F);
    CHECK(world.checkInvariants().empty());
}
