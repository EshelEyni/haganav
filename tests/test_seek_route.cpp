#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/headless.hpp"
#include "core/map/city_map.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/player.hpp"
#include "core/seek_route.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kNorth = std::numbers::pi_v<float> / 2.0F;

// A big city with one straight street in its far south-west corner. Cars
// park along that street, out of the seek's reach from the middle. A test
// moves car 0 to where it needs it. The city also gets the given building
// footprints.
CityMap farStreetCity(std::vector<std::vector<Vec2>> footprints = {}) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-500.0F, -500.0F};
    map.city.boundsMax = {500.0F, 500.0F};
    Road road;
    road.kind = "residential";
    road.drivable = true;
    road.width = 12.0F;
    road.points = {{-450.0F, -450.0F}, {-150.0F, -450.0F}};
    map.roads.push_back(road);
    for (std::vector<Vec2>& footprint : footprints) {
        MapBuilding building;
        building.height = 6.0F;
        building.footprint = std::move(footprint);
        map.buildings.push_back(std::move(building));
    }
    return map;
}

// The walls of a square yard around `center`, 12 m wide, as building
// footprints. The whole yard is turned by `angle`. A gate `gate` meters wide
// is in the middle of its west side. With a gate of 0, the yard is closed.
std::vector<std::vector<Vec2>> yardWalls(Vec2 center, float angle, float gate) {
    constexpr float kOuter = 6.0F;
    constexpr float kInner = 5.75F;
    const auto wall = [&](Vec2 low, Vec2 high) {
        std::vector<Vec2> ring;
        for (const Vec2 p : {low, Vec2{high.x, low.y}, high, Vec2{low.x, high.y}}) {
            ring.push_back({center.x + (p.x * std::cos(angle)) - (p.y * std::sin(angle)),
                            center.y + (p.x * std::sin(angle)) + (p.y * std::cos(angle))});
        }
        return ring;
    };
    std::vector<std::vector<Vec2>> walls{
        wall({kInner, -kOuter}, {kOuter, kOuter}),   // east
        wall({-kOuter, kInner}, {kOuter, kOuter}),   // north
        wall({-kOuter, -kOuter}, {kOuter, -kInner}), // south
    };
    if (gate > 0.0F) {
        walls.push_back(wall({-kOuter, -kOuter}, {-kInner, -gate / 2.0F}));
        walls.push_back(wall({-kOuter, gate / 2.0F}, {-kInner, kOuter}));
    } else {
        walls.push_back(wall({-kOuter, -kOuter}, {-kInner, kOuter}));
    }
    return walls;
}

// True if the player's circle touches no solid on the straight way from
// `from` to `to`. It is a little smaller than the player, as in the search.
bool clearOfSolids(const World& world, Vec2 from, Vec2 to) {
    constexpr int kSamples = 1000;
    for (int k = 0; k <= kSamples; ++k) {
        const Vec2 at = lerp(from, to, static_cast<float>(k) / static_cast<float>(kSamples));
        // The search tests a circle every 25 cm, so a corner may reach 2 cm
        // into the way between two of them.
        if (world.touchesSolid(at, kPlayerRadius - kSolidOverlapTolerance - 0.02F)) {
            return false;
        }
    }
    return true;
}

// Runs the seek part of the script and returns the car the player got into,
// or std::nullopt if the seek ended on foot.
std::optional<std::size_t> runSeek(World& world) {
    for (std::uint64_t k = 0; k < kScriptSeekFrames && !world.playerCar(); ++k) {
        world.update(scriptedInput(kScriptOnFootFrames + k, world));
        REQUIRE(world.checkInvariants().empty());
    }
    return world.playerCar();
}

} // namespace

TEST_CASE("the seek heads for the car when the straight way is free") {
    World world(farStreetCity());
    REQUIRE(world.parkedCarCount() > 0); // the street has parked cars
    const Vec2 car{30.0F, 40.0F};
    world.placeCar(0, car, 0.0F);
    const std::optional<Vec2> point = nextSeekPoint(world, {0.0F, 0.0F});
    REQUIRE(point);
    CHECK(point->x == car.x);
    CHECK(point->y == car.y);
    // Next to the car, it is still the car's center.
    const std::optional<Vec2> beside = nextSeekPoint(world, {30.0F, 38.0F});
    REQUIRE(beside);
    CHECK(beside->x == car.x);
    CHECK(beside->y == car.y);
}

TEST_CASE("the seek finds nothing with no car in reach, or from a broken start") {
    World world(farStreetCity());
    CHECK_FALSE(nextSeekPoint(world, {0.0F, 0.0F}));
    world.placeCar(0, {kSeekReach + 5.0F, 0.0F}, 0.0F);
    CHECK_FALSE(nextSeekPoint(world, {0.0F, 0.0F}));
    world.placeCar(0, {kSeekReach - 5.0F, 0.0F}, 0.0F);
    CHECK(nextSeekPoint(world, {0.0F, 0.0F}));
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(nextSeekPoint(world, {nan, 0.0F}));
    CHECK_FALSE(nextSeekPoint(world, {0.0F, std::numeric_limits<float>::infinity()}));
}

TEST_CASE("the seek leaves a dead end that opens away from the car") {
    // A building like a U on its side. The player stands inside it. The car
    // is just behind the closed east side, and the way out is to the west.
    World world(farStreetCity({{{-6.0F, -10.0F},
                                {10.0F, -10.0F},
                                {10.0F, 10.0F},
                                {-6.0F, 10.0F},
                                {-6.0F, 5.0F},
                                {5.0F, 5.0F},
                                {5.0F, -5.0F},
                                {-6.0F, -5.0F}}}));
    world.placeCar(0, {14.0F, 0.0F}, kNorth);
    const Vec2 start{3.0F, 0.0F};
    const std::optional<Vec2> point = nextSeekPoint(world, start);
    REQUIRE(point);
    CHECK(point->x < -6.0F); // out of the open side first
    CHECK(clearOfSolids(world, start, *point));

    world.placePlayer(start);
    CHECK(runSeek(world) == 0);
}

TEST_CASE("the seek makes room for the player's whole circle") {
    // The car is due north. A long building ends just west of the line to
    // it, `gap` meters away. So a thin line to the car is always free.
    const auto cityWithCorner = [](float gap) {
        return farStreetCity({{{-60.0F, 10.0F}, {-gap, 10.0F}, {-gap, 14.0F}, {-60.0F, 14.0F}}});
    };
    const Vec2 car{0.0F, 20.0F};
    World wide(cityWithCorner(kPlayerRadius + 0.1F));
    wide.placeCar(0, car, 0.0F);
    const std::optional<Vec2> straight = nextSeekPoint(wide, {0.0F, 0.0F});
    REQUIRE(straight);
    CHECK(straight->x == car.x);
    CHECK(straight->y == car.y);

    // Here the circle does not fit. The player keeps more to the east.
    World narrow(cityWithCorner(kPlayerRadius - 0.25F));
    narrow.placeCar(0, car, 0.0F);
    const std::optional<Vec2> around = nextSeekPoint(narrow, {0.0F, 0.0F});
    REQUIRE(around);
    CHECK(around->x > 0.2F);
    CHECK(clearOfSolids(narrow, {0.0F, 0.0F}, *around));
    narrow.placePlayer({0.0F, 0.0F});
    CHECK(runSeek(narrow) == 0);
}

TEST_CASE("the seek finds every garden gate, wherever it is on the grid") {
    // The search looks at a grid of cells. A gate must not fall between them,
    // so try many places, and yards that are not square to the grid.
    for (const float angle : {0.0F, 0.3F, kNorth / 2.0F}) {
        for (int k = 0; k < 10; ++k) {
            CAPTURE(angle);
            CAPTURE(k);
            const float shift = 0.1F * static_cast<float>(k);
            const Vec2 yard{shift, shift};
            World world(farStreetCity(yardWalls(yard, angle, kGateWidth)));
            // The car is on the far side of the yard from the gate.
            world.placeCar(0, {25.0F, 0.0F}, kNorth);
            const std::optional<Vec2> point = nextSeekPoint(world, yard);
            REQUIRE(point);
            CHECK(clearOfSolids(world, yard, *point));
            // Out through the gate, on the west side.
            CHECK(std::hypot(point->x - yard.x, point->y - yard.y) > 5.0F);
            CHECK(point->x < yard.x);
        }
    }
}

TEST_CASE("with no way out, the script still runs straight at the nearest car") {
    World world(farStreetCity(yardWalls({0.0F, 0.0F}, 0.0F, 0.0F)));
    world.placeCar(0, {30.0F, 40.0F}, 0.0F);
    CHECK_FALSE(nextSeekPoint(world, {0.0F, 0.0F}));
    world.placePlayer({0.0F, 0.0F});
    const InputState input = scriptedInput(kScriptOnFootFrames + 1, world);
    CHECK(input.run);
    CHECK(input.move.x == doctest::Approx(0.6F)); // 30 of 50 m
    CHECK(input.move.y == doctest::Approx(0.8F)); // 40 of 50 m
}

TEST_CASE("a player who leans on a wall still finds the way") {
    World world(
        farStreetCity({{{-15.0F, 10.0F}, {15.0F, 10.0F}, {15.0F, 20.0F}, {-15.0F, 20.0F}}}));
    world.placeCar(0, {0.0F, 24.0F}, 0.0F);
    // Run into the wall, so Box2D lets the player sink a few millimeters in.
    world.placePlayer({0.0F, 8.0F});
    InputState north;
    north.move = {0.0F, 1.0F};
    north.run = true;
    for (int k = 0; k < 60; ++k) {
        world.update(north);
    }
    REQUIRE(world.touchesSolid(world.playerPosition(), kPlayerRadius));
    CHECK(nextSeekPoint(world, world.playerPosition()));
    CHECK(runSeek(world) == 0);
}

TEST_CASE("an AI car blocks the seek only while it stands still") {
    World world(farStreetCity());
    const Vec2 car{0.0F, 20.0F};
    world.placeCar(0, car, 0.0F);
    // An AI car across the way, halfway to the parked car.
    const std::size_t ai = world.parkedCarCount(); // the first traffic car
    world.activateCar(ai, {0.0F, 10.0F}, 0.0F, 5);
    const std::optional<Vec2> around = nextSeekPoint(world, {0.0F, 0.0F});
    REQUIRE(around);
    CHECK(std::abs(around->x) > kCarHalfSize.x); // past one of its ends

    // The same AI car, but it drives by.
    world.placeCar(ai, {-1.0F, 10.0F}, 0.0F, {10.0F, 0.0F});
    world.update({});
    REQUIRE(world.carPosition(ai).x > -1.0F);
    REQUIRE(std::abs(world.carPosition(ai).x) < 1.0F);
    const std::optional<Vec2> straight = nextSeekPoint(world, {0.0F, 0.0F});
    REQUIRE(straight);
    CHECK(straight->x == doctest::Approx(car.x));
    CHECK(straight->y == doctest::Approx(car.y));
}

TEST_CASE("the seek never runs to a police car, active or not") {
    const std::size_t police = World(farStreetCity()).parkedCarCount() + kMaxTrafficCars;
    const Vec2 near{10.0F, 0.0F};
    const Vec2 start{0.0F, 0.0F};
    const auto addPolice = [&](World& world, bool active) {
        REQUIRE(world.carIsPolice(police));
        if (active) {
            world.activateCar(police, near, kNorth, 5);
        } else {
            world.placeCar(police, near, kNorth);
        }
    };
    for (const bool active : {true, false}) {
        CAPTURE(active);
        World world(farStreetCity());
        addPolice(world, active);
        // With no parked car in reach, there is nothing to run to.
        CHECK_FALSE(nextSeekPoint(world, start));
        // A parked car farther away is the goal.
        world.placeCar(0, {0.0F, 20.0F}, 0.0F);
        const std::optional<Vec2> point = nextSeekPoint(world, start);
        REQUIRE(point);
        CHECK(point->x == 0.0F);
        CHECK(point->y == 20.0F);

        // In a closed yard, the script runs straight at the nearest parked
        // car (see nearestCar() in headless.cpp).
        World closed(farStreetCity(yardWalls(start, 0.0F, 0.0F)));
        addPolice(closed, active);
        closed.placeCar(0, {30.0F, 40.0F}, 0.0F);
        closed.placePlayer(start);
        const InputState input = scriptedInput(kScriptOnFootFrames + 1, closed);
        CHECK(input.move.x == doctest::Approx(0.6F)); // 30 of 50 m
        CHECK(input.move.y == doctest::Approx(0.8F)); // 40 of 50 m
    }
}

TEST_CASE("a police car that stands still blocks the seek") {
    World world(farStreetCity());
    world.placeCar(0, {0.0F, 20.0F}, 0.0F);
    const std::size_t police = world.parkedCarCount() + kMaxTrafficCars;
    REQUIRE(world.carIsPolice(police));
    world.activateCar(police, {0.0F, 10.0F}, 0.0F, 5);
    const std::optional<Vec2> around = nextSeekPoint(world, {0.0F, 0.0F});
    REQUIRE(around);
    CHECK(std::abs(around->x) > kCarHalfSize.x); // past one of its ends
}

TEST_CASE("the seek takes the car with the shorter way, not the nearer one") {
    // Car 0 is nearer, but a long building stands in between. Car 1 is
    // farther, and its way is free.
    World world(
        farStreetCity({{{-60.0F, 10.0F}, {60.0F, 10.0F}, {60.0F, 14.0F}, {-60.0F, 14.0F}}}));
    REQUIRE(world.parkedCarCount() > 1);
    world.placeCar(0, {0.0F, 18.0F}, 0.0F);
    world.placeCar(1, {0.0F, -50.0F}, 0.0F);
    const std::optional<Vec2> point = nextSeekPoint(world, {0.0F, 0.0F});
    REQUIRE(point);
    CHECK(point->x == 0.0F);
    CHECK(point->y == -50.0F);
    world.placePlayer({0.0F, 0.0F});
    CHECK(runSeek(world) == 1);
}
