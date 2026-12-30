#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/parked_cars.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walker.hpp"
#include "core/player.hpp"
#include "core/spawn.hpp"
#include "core/spawn_ring.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// Runs `steps` simulation steps with the same input.
void run(World& world, const InputState& input, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(input);
    }
}

} // namespace

TEST_CASE("the test scene has buildings with positive sizes") {
    const auto buildings = makeTestScene();
    CHECK(buildings.size() >= 4);
    for (const Building& b : buildings) {
        CHECK(b.size.x > 0.0F);
        CHECK(b.size.y > 0.0F);
        CHECK(b.height > 0.0F);
    }
}

TEST_CASE("a new world is healthy") {
    const World world;
    CHECK(world.tick() == 0);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("update advances the tick, and the camera follows the player") {
    World world;
    CHECK(world.cameraFocus().x == world.playerPosition().x);
    CHECK(world.cameraFocus().y == world.playerPosition().y);
    InputState east;
    east.move.x = 1.0F;
    run(world, east, 30);
    CHECK(world.tick() == 30);
    CHECK(world.playerPosition().x > 0.0F);
    CHECK(world.previousPlayerPosition().x < world.playerPosition().x);
    // The camera trails the walking player a little: behind it, but close.
    CHECK(world.cameraFocus().x > 0.0F);
    CHECK(world.cameraFocus().x < world.playerPosition().x);
    CHECK(distanceBetween(world.cameraFocus(), world.playerPosition()) < 1.0F);
    CHECK(world.previousCameraFocus().x < world.cameraFocus().x);

    // Once the player stops, the camera catches up exactly.
    run(world, {}, 300);
    CHECK(world.cameraFocus().x == world.playerPosition().x);
    CHECK(world.cameraFocus().y == world.playerPosition().y);
    CHECK_FALSE(world.freeCamera());
}

TEST_CASE("the player cannot leave the test area") {
    World world;
    InputState north;
    north.move.y = 1.0F;
    north.run = true;
    // 25 s of running north up the middle street, more than enough to
    // reach the north wall 120 m away.
    for (int i = 0; i < 1500; ++i) {
        world.update(north);
    }
    // It rests against the north wall, at most a skin of 2 cm into it.
    const float top = world.playerPosition().y + kPlayerRadius;
    CHECK(top <= kTestAreaHalfSize + 0.02F);
    CHECK(top > kTestAreaHalfSize - 0.02F);
    CHECK(distanceBetween(world.cameraFocus(), world.playerPosition()) < 0.01F);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the walk cycle moves with the player and stops at a wall") {
    World world;
    CHECK(world.playerWalk().stride == 0.0F); // a new player stands still
    InputState north;
    north.move.y = 1.0F;
    constexpr int kSteps = 20;
    for (int i = 0; i < kSteps; ++i) {
        world.update(north);
    }
    // A third of a second at walk speed is 2.33 m, less than one 2.7 m
    // cycle: about 0.86 of it. The first steps are a little slower, so the phase
    // is a bit under that.
    const float fullSpeedPhase =
        kWalkSpeed * static_cast<float>(kSteps * kSimStepSeconds) / kWalkCycleMeters;
    CHECK(world.playerWalk().stride == doctest::Approx(1.0F).epsilon(0.02));
    CHECK(world.playerWalk().phase > fullSpeedPhase - 0.05F);
    CHECK(world.playerWalk().phase < fullSpeedPhase);
    CHECK(world.previousPlayerWalk().phase < world.playerWalk().phase);

    // Run into the north wall and keep pushing: the legs stop.
    north.run = true;
    for (int i = 0; i < 1500; ++i) {
        world.update(north);
    }
    const WalkState stuck = world.playerWalk();
    world.update(north);
    CHECK(world.playerWalk().stride < 0.05F);
    CHECK(world.playerWalk().phase == doctest::Approx(stuck.phase).epsilon(0.01));
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the wheel zooms the camera while it follows the player") {
    World world;
    // The camera starts at the closest zoom, so the wheel can only zoom out.
    CHECK(world.cameraDistance() == kCameraMinDistance);
    InputState zoomOut;
    zoomOut.zoom = -1.0F;
    world.update(zoomOut);
    CHECK(world.cameraDistance() > kCameraStartDistance);
    CHECK(world.previousCameraDistance() == kCameraStartDistance);
    InputState zoomIn;
    zoomIn.zoom = 1.0F;
    world.update(zoomIn);
    CHECK(world.cameraDistance() == doctest::Approx(kCameraStartDistance));
}

TEST_CASE("the crate moves") {
    World world;
    const Vec2 start = world.cratePosition().value();
    for (int i = 0; i < 60; ++i) {
        world.update({});
    }
    const Vec2 end = world.cratePosition().value();
    CHECK((end.x != start.x || end.y != start.y));
}

TEST_CASE("a crate that hits a running player from behind is a push, not a broken rule") {
    World world;
    // The street along y = 0 is open from the west wall to the east wall.
    world.placePlayer({-80.0F, 0.0F});
    InputState runEast;
    runEast.move.x = 1.0F;
    runEast.run = true;
    run(world, runEast, 10); // long enough to reach full run speed
    REQUIRE(world.checkInvariants().empty());
    // The crate starts far away, so nothing has pushed the player yet.
    REQUIRE(world.playerPushAllowance() == 0.0F);

    // Throw the crate at the player's back, much faster than a run.
    const Vec2 player = world.playerPosition();
    world.placeCrate({player.x - 3.0F, player.y}, {50.0F, 0.0F});
    bool pushedPastRun = false;
    float largestAllowance = 0.0F;
    for (int i = 0; i < 2 * kSimHz; ++i) {
        world.update(runEast);
        // The check with no push allowance: true when the hit really made the
        // player faster than a run in this step.
        pushedPastRun =
            pushedPastRun || fasterThanRun(world.previousPlayerPosition(), world.playerPosition());
        largestAllowance = std::max(largestAllowance, world.playerPushAllowance());
        const auto broken = world.checkInvariants();
        CHECK(broken.empty());
        if (!broken.empty()) {
            break; // one failure says enough
        }
    }
    CHECK(pushedPastRun);
    CHECK(largestAllowance >= 50.0F);
    // The crate bounced away west long ago, so the push is forgotten.
    CHECK(world.playerPushAllowance() == 0.0F);
}

namespace {

CityMap smallCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-500.0F, -400.0F};
    map.city.boundsMax = {800.0F, 600.0F};
    MapBuilding b;
    b.height = 9.0F;
    b.footprint = {{20, 0}, {30, 0}, {30, 10}}; // clear of the player's start at the origin
    map.buildings.push_back(b);
    Road r;
    r.width = 6.0F;
    r.points = {{-100, 0}, {100, 0}};
    map.roads.push_back(r);
    return map;
}

} // namespace

TEST_CASE("a city world starts at the city center with no crate") {
    const World world(smallCity());
    CHECK(world.playerPosition().x == doctest::Approx(0.0F));
    CHECK(world.playerPosition().y == doctest::Approx(0.0F));
    CHECK(world.cameraFocus().x == doctest::Approx(0.0F));
    CHECK(world.cameraFocus().y == doctest::Approx(0.0F));
    // The city opens at the closest straight-down view.
    CHECK(world.cameraDistance() == doctest::Approx(kCameraStartDistance));
    CHECK(world.previousCameraDistance() == doctest::Approx(kCameraStartDistance));
    CHECK_FALSE(world.cratePosition().has_value());
    CHECK(world.buildings().empty());
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the player can walk to the city edge but not past it") {
    World world(smallCity());
    InputState southWest;
    southWest.move = {-1.0F, -1.0F};
    southWest.run = true;
    // 110 s of running: the player reaches the south edge (400 m away),
    // then slides west along it to the corner (500 m away).
    for (int i = 0; i < 6600; ++i) {
        world.update(southWest);
    }
    constexpr float kSkin = 0.02F; // Box2D lets a body rest this far into a wall
    CHECK(world.playerPosition().x - kPlayerRadius >= -500.0F - kSkin);
    CHECK(world.playerPosition().y - kPlayerRadius >= -400.0F - kSkin);
    CHECK(world.playerPosition().x < -499.0F); // it really reached the corner
    CHECK(world.playerPosition().y < -399.0F);
    CHECK(distanceBetween(world.cameraFocus(), world.playerPosition()) < 0.01F);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the camera focus never leaves the city, even at its edge") {
    World world(smallCity());
    const auto insideCity = [&world] {
        const Vec2 f = world.cameraFocus();
        return f.x >= world.areaMin().x && f.x <= world.areaMax().x && f.y >= world.areaMin().y &&
               f.y <= world.areaMax().y;
    };
    // Run south to the city edge (400 m away), then keep pushing into it: 60 s.
    InputState south;
    south.move.y = -1.0F;
    south.run = true;
    for (int i = 0; i < 3600; ++i) {
        world.update(south);
        REQUIRE(insideCity());
    }
    CHECK(world.playerPosition().y < -399.0F); // it really reached the edge

    // The free camera cannot pan out of the city either. Pan to the
    // south-east corner and keep pushing. At the 45 m start zoom, a diagonal
    // pan moves about 25 m/s east, so the 800 m to the east edge take about
    // 32 s. 2400 steps (40 s) is plenty.
    InputState pan;
    pan.toggleFreeCamera = true;
    pan.move = {1.0F, -1.0F};
    world.update(pan);
    pan.toggleFreeCamera = false;
    for (int i = 0; i < 2400; ++i) {
        world.update(pan);
        REQUIRE(insideCity());
    }
    CHECK(world.cameraFocus().x == world.areaMax().x);
    CHECK(world.cameraFocus().y == world.areaMin().y);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("map invariants catch bad data") {
    CHECK(checkMapInvariants(smallCity()).empty());

    CityMap noCredit = smallCity();
    noCredit.attribution.clear();
    CHECK(checkMapInvariants(noCredit).size() == 1);

    CityMap outside = smallCity();
    outside.roads[0].points.push_back({5000.0F, 0.0F});
    const auto problems = checkMapInvariants(outside);
    REQUIRE(problems.size() == 1);
    CHECK(problems[0].find("roads[0]") != std::string::npos);

    CityMap flat = smallCity();
    flat.buildings[0].height = 0.0F;
    CHECK_FALSE(checkMapInvariants(flat).empty());
}

TEST_CASE("placeCamera moves the camera at once") {
    World world;
    world.placeCamera({30.0F, -40.0F}, 90.0F);
    CHECK(world.cameraFocus().x == doctest::Approx(30.0F));
    CHECK(world.cameraFocus().y == doctest::Approx(-40.0F));
    CHECK(world.cameraDistance() == doctest::Approx(90.0F));
    // The previous state matches, so the first drawn frame does not glide.
    CHECK(world.previousCameraFocus().x == doctest::Approx(30.0F));
    CHECK(world.previousCameraFocus().y == doctest::Approx(-40.0F));
    CHECK(world.previousCameraDistance() == doctest::Approx(90.0F));
    CHECK(world.checkInvariants().empty());

    // The free camera is off, so from the next step the camera glides back
    // to the player. The zoom stays.
    CHECK_FALSE(world.freeCamera());
    const float gap = distanceBetween(world.cameraFocus(), world.playerPosition());
    world.update({});
    CHECK(distanceBetween(world.cameraFocus(), world.playerPosition()) < gap);
    run(world, {}, 300);
    CHECK(world.cameraFocus().x == world.playerPosition().x);
    CHECK(world.cameraFocus().y == world.playerPosition().y);
    CHECK(world.cameraDistance() == doctest::Approx(90.0F));
}

TEST_CASE("F3 switches the free camera on and off") {
    World world;
    CHECK_FALSE(world.freeCamera()); // a new world follows the player
    InputState f3;
    f3.toggleFreeCamera = true;
    world.update(f3);
    CHECK(world.freeCamera());
    world.update({}); // no press: the mode stays
    CHECK(world.freeCamera());
    world.update(f3);
    CHECK_FALSE(world.freeCamera());
}

TEST_CASE("in free camera the keys pan the camera, and the player stands still") {
    World world;
    const Vec2 start = world.playerPosition();
    const float facing = world.playerFacing();
    InputState f3;
    f3.toggleFreeCamera = true;
    world.update(f3);

    InputState east;
    east.move.x = 1.0F;
    east.run = true;
    run(world, east, 60);
    // The player did not move or turn.
    CHECK(world.playerPosition().x == start.x);
    CHECK(world.playerPosition().y == start.y);
    CHECK(world.playerFacing() == facing);
    // The camera panned east for 1 s at 0.8 m/s per meter of distance:
    // 45 m away (the start zoom), that is 36 m/s.
    CHECK(world.cameraFocus().x == doctest::Approx(start.x + 36.0F).epsilon(1e-4));
    CHECK(world.cameraFocus().y == start.y);
    CHECK(world.checkInvariants().empty());

    // F3 again: the camera glides back to the player.
    world.update(f3);
    CHECK_FALSE(world.freeCamera());
    CHECK(world.cameraFocus().x < start.x + 36.0F);
    CHECK(world.cameraFocus().x > start.x + 25.0F); // a glide, not a jump
    run(world, {}, 300);
    CHECK(world.cameraFocus().x == world.playerPosition().x);
    CHECK(world.cameraFocus().y == world.playerPosition().y);
}

TEST_CASE("placeCamera keeps the camera inside the area and the zoom limits") {
    World world;
    world.placeCamera({1000.0F, -1000.0F}, 5.0F);
    CHECK(world.cameraFocus().x == doctest::Approx(kTestAreaHalfSize));
    CHECK(world.cameraFocus().y == doctest::Approx(-kTestAreaHalfSize));
    CHECK(world.cameraDistance() == doctest::Approx(kCameraMinDistance));
    CHECK(world.checkInvariants().empty());

    world.placeCamera({0.0F, 0.0F}, 1.0e6F);
    CHECK(world.cameraDistance() == doctest::Approx(kCameraMaxDistance));
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("placeStartCamera reports only the values it had to clamp") {
    SUBCASE("no options keep the normal start") {
        World world;
        const Vec2 focus = world.cameraFocus();
        const StartCameraClamps clamps = placeStartCamera(world, std::nullopt, std::nullopt);
        CHECK_FALSE(clamps.focus);
        CHECK_FALSE(clamps.height);
        CHECK(world.cameraFocus().x == focus.x);
        CHECK(world.cameraDistance() == kCameraStartDistance);
        CHECK_FALSE(world.freeCamera()); // the camera follows the player
    }
    SUBCASE("values in range are used as given") {
        World world;
        const StartCameraClamps clamps = placeStartCamera(world, Vec2{30.0F, -40.0F}, 90.0F);
        CHECK_FALSE(clamps.focus);
        CHECK_FALSE(clamps.height);
        CHECK(world.cameraFocus().x == 30.0F);
        CHECK(world.cameraDistance() == 90.0F);
        CHECK(world.freeCamera()); // --look-at starts in free camera
        // With no keys pressed (as in a --screenshot run), the camera stays
        // on the asked place.
        run(world, {}, 60);
        CHECK(world.cameraFocus().x == 30.0F);
        CHECK(world.cameraFocus().y == -40.0F);
    }
    SUBCASE("a look-at point outside the area is clamped") {
        World world;
        const StartCameraClamps clamps = placeStartCamera(world, Vec2{1000.0F, 0.0F}, std::nullopt);
        REQUIRE(clamps.focus);
        CHECK(clamps.focus->x == kTestAreaHalfSize);
        CHECK(clamps.focus->y == 0.0F);
        CHECK_FALSE(clamps.height); // not given, so never reported
    }
    SUBCASE("a height outside the zoom limits is clamped") {
        World world;
        const StartCameraClamps clamps = placeStartCamera(world, std::nullopt, 5.0F);
        CHECK_FALSE(clamps.focus);
        REQUIRE(clamps.height);
        CHECK(*clamps.height == kCameraMinDistance);
        CHECK_FALSE(world.freeCamera()); // --camera-height alone only zooms
    }
}

namespace {

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

bool reports(const std::vector<std::string>& broken, const std::string& rule) {
    return std::ranges::find(broken, rule) != broken.end();
}

} // namespace

TEST_CASE("walking into a building on the sample map for 3 s keeps the invariants clean") {
    World world(sampleMap());
    // Stand on Herzl Street, 2 m south of the square house (x 10..20, y 5..15).
    world.placePlayer({15.0F, 2.0F});
    REQUIRE(world.checkInvariants().empty());
    InputState north;
    north.move.y = 1.0F;
    for (int i = 0; i < 3 * 60; ++i) {
        world.update(north);
        const auto broken = world.checkInvariants();
        CHECK(broken.empty());
        if (!broken.empty()) {
            break; // one failure says enough
        }
    }
    // The player rests against the south wall at y = 5.
    constexpr float kSkin = 0.02F; // Box2D lets a body rest this far into a wall
    CHECK(world.playerPosition().y + kPlayerRadius <= 5.0F + kSkin);
    CHECK(world.playerPosition().y + kPlayerRadius >= 5.0F - kSkin);
}

TEST_CASE("a player teleported inside a solid is reported") {
    const std::string rule = "player is inside a solid";
    SUBCASE("a city building") {
        World world(sampleMap());
        world.placePlayer({15.0F, 10.0F}); // the middle of the square house
        CHECK(reports(world.checkInvariants(), rule));
    }
    SUBCASE("a test scene box") {
        World world;
        world.placePlayer(world.buildings()[0].center);
        CHECK(reports(world.checkInvariants(), rule));
    }
    SUBCASE("just a little into a wall is still fine") {
        World world(sampleMap());
        // Box2D lets a body rest a few millimeters into a wall.
        world.placePlayer({15.0F, 5.0F - kPlayerRadius + 0.01F});
        CHECK(world.checkInvariants().empty());
        // Deeper than the tolerance is not.
        world.placePlayer({15.0F, 5.0F - kPlayerRadius + (2.0F * kSolidOverlapTolerance)});
        CHECK(reports(world.checkInvariants(), rule));
    }
}

TEST_CASE("a city world has the parked cars from placeParkedCars(), and they pass the invariants") {
    const CityMap map = sampleMap();
    const World world(map);
    const std::vector<ParkedCar> expected =
        placeParkedCars(map, makeCollisionMap(map, {}), kCarHalfSize, kParkedCarSeed);
    REQUIRE_FALSE(expected.empty());
    // The traffic pool and the police pool come after the parked cars.
    REQUIRE(world.carCount() == expected.size() + kMaxTrafficCars + kMaxPoliceCars);
    for (std::size_t i = 0; i < expected.size(); ++i) {
        CAPTURE(i);
        CHECK(world.carPosition(i).x == doctest::Approx(expected[i].center.x));
        CHECK(world.carPosition(i).y == doctest::Approx(expected[i].center.y));
        // Box2D gives back a heading from -pi to pi. Compare the direction.
        CHECK(std::cos(world.carHeading(i)) == doctest::Approx(std::cos(expected[i].heading)));
        CHECK(std::sin(world.carHeading(i)) == doctest::Approx(std::sin(expected[i].heading)));
        CHECK(world.carLook(i) == expected[i].look);
    }
    CHECK_FALSE(world.touchesCar(world.playerPosition(), kPlayerRadius));
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("a city with too many parked cars keeps the one closest to the player's start") {
    // 21 streets, each 4 km long and 40 m apart. About 4000 places win a car,
    // so the cap has to leave some out. `shift` moves the streets east.
    const auto longStreets = [](float shift) {
        CityMap map;
        map.city.boundsMin = {-2100.0F, -500.0F};
        map.city.boundsMax = {2100.0F, 500.0F};
        for (std::size_t i = 0; i < 21; ++i) {
            const float y = (40.0F * static_cast<float>(i)) - 400.0F;
            Road road;
            road.kind = "residential";
            road.drivable = true;
            road.width = 9.9F;
            road.points = {{shift - 2000.0F, y}, {shift + 2000.0F, y}};
            map.graph.nodes.insert(map.graph.nodes.end(), road.points.begin(), road.points.end());
            map.graph.edges.push_back({2 * i, (2 * i) + 1, 4000.0F, i});
            map.graph.edges.push_back({(2 * i) + 1, 2 * i, 4000.0F, i});
            map.roads.push_back(road);
        }
        return map;
    };
    const auto hasCarAt = [](const std::vector<ParkedCar>& cars, Vec2 at) {
        return std::ranges::any_of(
            cars, [&](const ParkedCar& car) { return distanceBetween(car.center, at) < 0.01F; });
    };
    // Look for a city where the cap would leave out the closest car if it did
    // not know the start. About one car in four goes, so it does not take long.
    std::optional<CityMap> city;
    Vec2 closest;
    for (int i = 0; i < 40 && !city; ++i) {
        CityMap map = longStreets(2.5F * static_cast<float>(i));
        const CollisionMap solids = makeCollisionMap(map, {});
        const std::optional<Vec2> start = findSpawnPoint(map, solids, {0.0F, 0.0F});
        REQUIRE(start);
        const std::vector<ParkedCar> all = placeParkedCars(
            map, solids, kCarHalfSize, kParkedCarSeed, ParkingRules{.maxCars = 100000});
        REQUIRE(all.size() > kMaxParkedCars);
        closest = std::ranges::min_element(all, {}, [&](const ParkedCar& car) {
                      return distanceBetween(car.center, *start);
                  })->center;
        if (!hasCarAt(keepUnderCap(all, kMaxParkedCars, std::nullopt), closest)) {
            city = std::move(map);
        }
    }
    REQUIRE(city);

    const World world(*city);
    REQUIRE(world.parkedCarCount() == kMaxParkedCars);
    bool found = false;
    for (std::size_t i = 0; i < kMaxParkedCars; ++i) {
        found = found || distanceBetween(world.carPosition(i), closest) < 0.01F;
    }
    CHECK(found);
}

TEST_CASE("carTouchesSolid finds buildings and walls, in the test scene and in a city") {
    SUBCASE("test scene") {
        const World world;
        const Building& block = world.buildings()[0];
        const float right = block.center.x + (block.size.x / 2.0F); // its east face
        // In the street, and 1 mm into the east face.
        CHECK_FALSE(world.carTouchesSolid({{right + 3.0F, block.center.y}, kCarHalfSize, 0.0F}));
        CHECK(world.carTouchesSolid(
            {{right + kCarHalfSize.x - 0.001F, block.center.y}, kCarHalfSize, 0.0F}));
        // Turned 45 degrees, a back corner reaches out to the west by
        // (2.2 + 0.9) * cos(45 degrees), about 2.19 m from the center.
        const float corner =
            (kCarHalfSize.x + kCarHalfSize.y) * std::numbers::sqrt2_v<float> / 2.0F;
        CHECK_FALSE(world.carTouchesSolid({{right + corner + 0.01F, block.center.y},
                                           kCarHalfSize,
                                           std::numbers::pi_v<float> / 4.0F}));
        CHECK(world.carTouchesSolid({{right + corner - 0.01F, block.center.y},
                                     kCarHalfSize,
                                     std::numbers::pi_v<float> / 4.0F}));
        // Inside the block, at the test area wall, and a broken box.
        CHECK(world.carTouchesSolid({block.center, kCarHalfSize, 0.0F}));
        CHECK(world.carTouchesSolid({{kTestAreaHalfSize - 1.0F, 0.0F}, kCarHalfSize, 0.0F}));
        CHECK(world.carTouchesSolid({{0.0F, 0.0F}, kCarHalfSize, std::nanf("")}));
    }
    SUBCASE("city") {
        const World world(sampleMap());
        // The square house is x 10..20, y 5..15.
        CHECK(world.carTouchesSolid({{15.0F, 10.0F}, kCarHalfSize, 0.0F}));
        CHECK(world.carTouchesSolid({{15.0F, 5.0F - kCarHalfSize.y}, kCarHalfSize, 0.0F}));
        CHECK_FALSE(
            world.carTouchesSolid({{15.0F, 5.0F - kCarHalfSize.y - 0.1F}, kCarHalfSize, 0.0F}));
    }
}

TEST_CASE("a car teleported into a city building is reported") {
    World world(sampleMap());
    REQUIRE(world.carIsParked(0));           // car 0 is a parked car
    world.placeCar(0, {15.0F, 10.0F}, 0.0F); // the middle of the square house
    const std::vector<std::string> broken = world.checkInvariants();
    CHECK(reports(broken, "car 0 is inside a solid"));
}

// --- Getting in, driving and getting out -------------------------------------

namespace {

// The test scene car near the start (see makeTestCars()). It stands on the
// west side of the middle street and faces south.
constexpr std::size_t kNearCar = 0;
constexpr std::size_t kOtherCar = 1;
constexpr float kWest = std::numbers::pi_v<float>;
constexpr float kNorth = std::numbers::pi_v<float> / 2.0F;
constexpr float kStep = static_cast<float>(kSimStepSeconds);

// One step with E pressed and nothing else.
InputState pressE() {
    InputState input;
    input.enterExit = true;
    return input;
}

// Runs `steps` steps with the same input and returns the first broken rules,
// or an empty list if every step was clean.
std::vector<std::string> runChecked(World& world, const InputState& input, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(input);
        std::vector<std::string> broken = world.checkInvariants();
        if (!broken.empty()) {
            return broken;
        }
    }
    return {};
}

// Puts the player 1 m east of the near car's side and gets them in.
void getInNearCar(World& world) {
    const Vec2 car = world.carPosition(kNearCar);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    world.update(pressE());
    REQUIRE(world.playerCar() == kNearCar);
}

// True if a player standing at `p` would touch a solid or a car.
bool spotBlocked(const World& world, Vec2 p) {
    return world.touchesSolid(p, kSpawnClearance) || world.touchesCar(p, kSpawnClearance);
}

} // namespace

TEST_CASE("E next to a car gets the player in, and far from every car does nothing") {
    World world;
    // The start is about 5.4 m from the near car's box: too far.
    world.update(pressE());
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.checkInvariants().empty());

    // 1 m from the car's side is close enough.
    const Vec2 car = world.carPosition(kNearCar);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    world.update(pressE());
    CHECK(world.playerCar() == kNearCar);
    // The player now is where the car is, and faces the way it faces.
    CHECK(world.playerPosition().x == world.carPosition(kNearCar).x);
    CHECK(world.playerPosition().y == world.carPosition(kNearCar).y);
    CHECK(world.playerFacing() == world.carHeading(kNearCar));
    CHECK(world.playerWalk().stride == 0.0F);
    CHECK(world.checkInvariants().empty());
    // E with no gas: the car stands still, so E gets the player out again.
    world.update(pressE());
    CHECK_FALSE(world.playerCar().has_value());
}

TEST_CASE("driving forward for 3 s moves the car forward, and the player rides along") {
    World world;
    getInNearCar(world);
    const Vec2 start = world.carPosition(kNearCar);
    InputState gas;
    gas.drive.throttle = 1.0F;
    for (int i = 0; i < 3 * kSimHz; ++i) {
        world.update(gas);
        const auto broken = world.checkInvariants();
        CHECK(broken.empty());
        if (!broken.empty()) {
            break; // one failure says enough
        }
        // The player and the camera's target follow the car in every step.
        CHECK(world.playerPosition().x == world.carPosition(kNearCar).x);
        CHECK(world.playerPosition().y == world.carPosition(kNearCar).y);
        CHECK(world.previousPlayerPosition().y == world.previousCarPosition(kNearCar).y);
        CHECK(world.playerFacing() == world.carHeading(kNearCar));
    }
    // The car faces south. From rest the engine covers about 42 m in 3 s.
    const Vec2 end = world.carPosition(kNearCar);
    CHECK(start.y - end.y > 30.0F);
    CHECK(std::abs(end.x - start.x) < 0.5F);
    // The camera follows the car too. It looks ahead of the car (south),
    // but never more than the lead cap.
    CHECK(world.cameraFocus().y < end.y);
    CHECK(distanceBetween(world.cameraFocus(), end) <= kCameraMaxLead);

    // At this speed E does nothing: the player must brake first.
    world.update(pressE());
    CHECK(world.playerCar() == kNearCar);
}

TEST_CASE("E gets the player out of a slow car, beside the driver's door") {
    World world;
    getInNearCar(world);
    // The car faces south, so its left side, the driver's side, is east.
    // Roll it south at 1.5 m/s: slow enough to get out.
    const Vec2 at = world.carPosition(kNearCar);
    const float heading = world.carHeading(kNearCar);
    world.placeCar(kNearCar, at, heading, {0.0F, -1.5F});
    world.update(pressE());
    REQUIRE_FALSE(world.playerCar().has_value());
    const std::array<Vec2, 2> doors = exitSpots({at, kCarHalfSize, heading}, kSpawnClearance);
    // The player stood up at the driver's door, then took one step on foot.
    CHECK(distanceBetween(world.playerPosition(), doors[0]) < 0.01F);
    CHECK(world.playerPosition().x > at.x + kCarHalfSize.y);
    CHECK(world.playerFacing() == doctest::Approx(heading));
    CHECK(world.checkInvariants().empty());

    // With no driver, the parking brake stops the car.
    CHECK(runChecked(world, {}, kSimHz).empty());
    const Vec2 stopped = world.carPosition(kNearCar);
    CHECK(stopped.x == world.previousCarPosition(kNearCar).x);
    CHECK(stopped.y == world.previousCarPosition(kNearCar).y);
    CHECK(distanceBetween(at, stopped) < 0.5F);
}

TEST_CASE("E in a car faster than kMaxExitSpeed does nothing") {
    World world;
    getInNearCar(world);
    const Vec2 at = world.carPosition(kNearCar);
    world.placeCar(kNearCar, at, world.carHeading(kNearCar), {0.0F, -(kMaxExitSpeed + 0.5F)});
    world.update(pressE());
    CHECK(world.playerCar() == kNearCar);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("with the driver's side blocked the player gets out on the other side") {
    World world;
    getInNearCar(world);
    // Block 5 spans x -36..-9 and y -32..-13. Park the car facing north
    // along its east face. Its left side, the driver's side, faces the wall.
    const Vec2 at{-9.0F + kCarHalfSize.y + 0.5F, -22.0F};
    world.placeCar(kNearCar, at, kNorth);
    const std::array<Vec2, 2> doors = exitSpots({at, kCarHalfSize, kNorth}, kSpawnClearance);
    REQUIRE(world.touchesSolid(doors[0], kSpawnClearance));

    SUBCASE("the other side is free") {
        world.update(pressE());
        REQUIRE_FALSE(world.playerCar().has_value());
        CHECK(distanceBetween(world.playerPosition(), doors[1]) < 0.01F);
        CHECK(world.checkInvariants().empty());
    }
    SUBCASE("both sides are blocked") {
        // A second car parks right beside the first, on its right side.
        world.placeCar(kOtherCar, {at.x + (2.0F * kCarHalfSize.y) + 0.5F, at.y}, kNorth);
        REQUIRE(world.touchesCar(doors[1], kSpawnClearance));
        world.update(pressE());
        REQUIRE_FALSE(world.playerCar().has_value());
        // The player stands at the free spot closest to the driver's door:
        // in front of the car or behind it, between the wall and the car.
        const Vec2 spot = world.previousPlayerPosition();
        CHECK_FALSE(spotBlocked(world, spot));
        CHECK(distanceBetween(spot, doors[0]) < 3.5F);
        CHECK(world.checkInvariants().empty());
    }
}

TEST_CASE("a driven car hits a building at top speed and does not get inside it") {
    // Block 5's east face is at x = -9. Each run starts the car at a
    // different distance, so the step that reaches the face ends at a
    // different depth. The driver keeps the gas floored into the wall.
    for (int start = 0; start < 4; ++start) {
        CAPTURE(start);
        World world;
        getInNearCar(world);
        const float x = static_cast<float>(start) * kCarTopSpeed * kStep / 4.0F;
        world.placeCar(kNearCar, {x, -22.0F}, kWest, {-kCarTopSpeed, 0.0F});
        InputState gas;
        gas.drive.throttle = 1.0F;
        const std::vector<std::string> broken = runChecked(world, gas, kSimHz);
        CHECK(broken.empty());
        // The car's nose stopped at the face.
        CHECK(world.carPosition(kNearCar).x - kCarHalfSize.x > -9.0F - kSolidOverlapTolerance);
    }
}

TEST_CASE("a car that drifts sideways into a building stops at its face") {
    // The car drives west at 20 m/s toward block 5's east face (x = -9),
    // with the gas, a hard right turn and the handbrake. The rear swings
    // out, so the car slides into the face side first. Each run starts at
    // a different distance, so the hit comes at a different angle.
    for (int start = 0; start < 4; ++start) {
        CAPTURE(start);
        World world;
        getInNearCar(world);
        const float x = 4.0F + static_cast<float>(start);
        world.placeCar(kNearCar, {x, -22.0F}, kWest, {-20.0F, 0.0F});
        InputState drift;
        drift.drive = {.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F};
        // The checks include "never faster than top speed" and "never
        // inside a solid".
        const std::vector<std::string> broken = runChecked(world, drift, kSimHz);
        CHECK(broken.empty());
        // The car really reached the face. No point of its box is more than
        // its half length from its center, so the center is that close.
        CHECK(world.carPosition(kNearCar).x < -9.0F + kCarHalfSize.x + 0.5F);
        CHECK(world.playerCar() == kNearCar);
    }
}

TEST_CASE("in free camera E does nothing, and a driven car gets no drive input") {
    World world;
    const Vec2 car = world.carPosition(kNearCar);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    world.setFreeCamera(true);
    world.update(pressE());
    CHECK_FALSE(world.playerCar().has_value());

    world.setFreeCamera(false);
    world.update(pressE());
    REQUIRE(world.playerCar() == kNearCar);
    world.setFreeCamera(true);
    InputState gas = pressE();
    gas.drive = {.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F};
    run(world, gas, kSimHz);
    CHECK(world.playerCar() == kNearCar);
    CHECK(distanceBetween(world.carPosition(kNearCar), car) < 0.01F);
}

TEST_CASE("placePlayer takes the player out of a car") {
    World world;
    getInNearCar(world);
    world.placePlayer(kTestPlayerStart);
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.playerPosition().x == kTestPlayerStart.x);
    CHECK(world.playerPosition().y == kTestPlayerStart.y);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("two runs that get in, drive and get out with the same inputs end the same") {
    // A short script: walk to the car, get in, drive and turn, brake, get
    // out, and walk away. Every number must match exactly, run to run.
    const auto script = [](int frame) {
        InputState input;
        if (frame < 40) {
            input.move.x = -1.0F; // walk west, up to the near car's side
        } else if (frame == 40 || frame == 330) {
            input.enterExit = true;
        } else if (frame < 120) {
            input.drive.throttle = 1.0F; // south, then a gentle turn
            input.drive.steer = frame > 80 ? 0.5F : 0.0F;
        } else if (frame < 330) {
            // Brake to a stop and roll back a little, then let the car come
            // to rest, so E can get out.
            input.drive.brake = frame < 200 ? 1.0F : 0.0F;
        } else {
            input.move.y = 1.0F;
        }
        return input;
    };
    const auto play = [&script]() {
        auto world = std::make_unique<World>();
        world->placePlayer({-2.0F, -5.0F});
        bool drove = false;
        for (int frame = 0; frame < 400; ++frame) {
            world->update(script(frame));
            drove = drove || world->playerCar().has_value();
            REQUIRE(world->checkInvariants().empty());
        }
        CHECK(drove);
        CHECK_FALSE(world->playerCar().has_value()); // the script got out
        return world;
    };
    const std::unique_ptr<World> a = play();
    const std::unique_ptr<World> b = play();
    CHECK(a->playerPosition().x == b->playerPosition().x);
    CHECK(a->playerPosition().y == b->playerPosition().y);
    CHECK(a->playerFacing() == b->playerFacing());
    for (std::size_t i = 0; i < a->carCount(); ++i) {
        CAPTURE(i);
        CHECK(a->carPosition(i).x == b->carPosition(i).x);
        CHECK(a->carPosition(i).y == b->carPosition(i).y);
        CHECK(a->carHeading(i) == b->carHeading(i));
    }
    CHECK(a->cameraFocus().x == b->cameraFocus().x);
    CHECK(a->cameraFocus().y == b->cameraFocus().y);
    CHECK(a->cameraDistance() == b->cameraDistance());
}

// --- The driving camera ------------------------------------------------------

namespace {

// Moves the near car to the north end of the middle street, facing south
// at top speed. The street ahead is clear for more than 100 m.
void speedDownTheMiddleStreet(World& world) {
    world.placeCar(kNearCar, {-5.5F, 100.0F}, -kNorth, {0.0F, -kCarTopSpeed});
}

// Stops the player's car where it is, then presses E to get out.
void stopAndGetOut(World& world) {
    world.placeCar(kNearCar, world.carPosition(kNearCar), world.carHeading(kNearCar), {});
    world.update(pressE());
    REQUIRE_FALSE(world.playerCar().has_value());
}

} // namespace

TEST_CASE("driving fast lifts the camera, and on foot it glides back to 45 m") {
    World world;
    getInNearCar(world);
    REQUIRE(world.cameraDistance() == kCameraStartDistance);
    speedDownTheMiddleStreet(world);
    InputState gas;
    gas.drive.throttle = 1.0F;
    float last = world.cameraDistance();
    for (int i = 0; i < 2 * kSimHz; ++i) {
        world.update(gas);
        REQUIRE(world.checkInvariants().empty());
        CHECK(world.cameraDistance() >= last); // the camera only rises
        last = world.cameraDistance();
    }
    // 2 s is 2.5 zoom lags, so the zoom shows about 92% of the speed: about
    // 33 of the 36 m. It never reaches the full 36 m while it trails.
    CHECK(world.cameraDistance() > kCameraStartDistance + 30.0F);
    CHECK(world.cameraDistance() < kCameraStartDistance + (kSpeedZoomPerMps * kCarTopSpeed));
    CHECK(world.cameraBaseDistance() == kCameraStartDistance);
    // The camera looks ahead of the car (south), but no more than the cap.
    const Vec2 car = world.carPosition(kNearCar);
    CHECK(world.cameraFocus().y < car.y - 3.0F);
    CHECK(distanceBetween(world.cameraFocus(), car) <= kCameraMaxLead);

    // On foot the camera glides down: no jump, and never back up.
    const float high = world.cameraDistance();
    stopAndGetOut(world);
    CHECK(world.cameraDistance() < high);
    CHECK(world.cameraDistance() > high - 2.0F);
    last = world.cameraDistance();
    for (int i = 0; i < 10 * kSimHz; ++i) {
        world.update({});
        REQUIRE(world.checkInvariants().empty());
        CHECK(world.cameraDistance() <= last);
        last = world.cameraDistance();
    }
    // 10 s is plenty, and the snap makes it exact.
    CHECK(world.cameraDistance() == kCameraStartDistance);
    CHECK(world.cameraFocus().x == world.playerPosition().x);
    CHECK(world.cameraFocus().y == world.playerPosition().y);
}

TEST_CASE(
    "the wheel moves the base at once, even at speed, and on foot the camera comes back to it") {
    World world;
    getInNearCar(world);
    speedDownTheMiddleStreet(world);
    InputState gas;
    gas.drive.throttle = 1.0F;
    run(world, gas, kSimHz);
    const float before = world.cameraDistance();
    CHECK(before > kCameraStartDistance + 20.0F);

    // One notch out: the base grows by about 6 m, and the camera rises with
    // it in the same step. The speed zoom stays on top.
    gas.zoom = -1.0F;
    world.update(gas);
    const float base = applyZoom(kCameraStartDistance, -1.0F);
    CHECK(world.cameraBaseDistance() == base);
    CHECK(world.cameraDistance() > before + (base - kCameraStartDistance));

    // On foot the camera glides back to the new base, not to 45 m.
    stopAndGetOut(world);
    run(world, {}, 10 * kSimHz);
    CHECK(world.cameraDistance() == base);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("in free camera a fast car does not move or zoom the camera") {
    World world;
    getInNearCar(world);
    world.setFreeCamera(true);
    const Vec2 focus = world.cameraFocus();
    speedDownTheMiddleStreet(world);
    CHECK(runChecked(world, {}, kSimHz).empty());
    CHECK(world.playerCar() == kNearCar);
    CHECK(world.cameraDistance() == kCameraStartDistance);
    CHECK(world.cameraFocus().x == focus.x);
    CHECK(world.cameraFocus().y == focus.y);
}

// --- The traffic pool --------------------------------------------------------

namespace {

// The first traffic car of the test scene: the pool comes after its parked
// cars.
const std::size_t kFirstTraffic = makeTestCars().size();

// Walks the player south for `seconds`, and returns the first broken rules.
std::vector<std::string> walkSouth(World& world, float seconds) {
    InputState south;
    south.move = {0.0F, -1.0F};
    return runChecked(world, south, static_cast<int>(seconds * kSimHz));
}

} // namespace

TEST_CASE("every world holds the traffic pool after its parked cars, and a city the police pool") {
    const auto checkPool = [](World& world, std::size_t parked, std::size_t police) {
        const std::size_t firstPolice = parked + kMaxTrafficCars;
        REQUIRE(world.carCount() == firstPolice + police);
        CHECK(world.parkedCarCount() == parked);
        CHECK(world.activePoliceCount() == 0);
        for (std::size_t i = 0; i < world.carCount(); ++i) {
            CAPTURE(i);
            CHECK(world.carIsParked(i) == (i < parked));
            CHECK(world.carIsTraffic(i) == (i >= parked && i < firstPolice));
            CHECK(world.carIsPolice(i) == (i >= firstPolice));
            CHECK(world.carActive(i) == (i < parked));
        }
        // The pools wait at the area's south-west corner, where nothing
        // touches it.
        const Vec2 rest = world.carPosition(parked);
        CHECK(rest.x == doctest::Approx(world.areaMin().x));
        CHECK(rest.y == doctest::Approx(world.areaMin().y));
        CHECK_FALSE(world.touchesCar(rest, 1.0F));
        // The body and shape counts include the pools' bodies, which are off.
        CHECK(world.checkInvariants().empty());
        CHECK(runChecked(world, InputState{}, kSimHz).empty());
    };
    SUBCASE("the test scene") {
        World world;
        checkPool(world, makeTestCars().size(), 0);
    }
    SUBCASE("a city") {
        const CityMap map = sampleMap();
        World world(map);
        const std::vector<ParkedCar> parked =
            placeParkedCars(map, makeCollisionMap(map, {}), kCarHalfSize, kParkedCarSeed);
        checkPool(world, parked.size(), kMaxPoliceCars);
    }
}

TEST_CASE("E next to an active traffic car does nothing, but a parked car still works") {
    World world;
    // East side of the middle street, level with the near car, facing north.
    const Vec2 spot{5.5F, -5.0F};
    world.activateCar(kFirstTraffic, spot, kNorth, 5);
    CHECK(world.carActive(kFirstTraffic));
    CHECK(world.carLook(kFirstTraffic) == 5U);
    // 1 m west of its side: close enough to get in, if it were free.
    world.placePlayer({spot.x - kCarHalfSize.y - 1.0F, spot.y});
    REQUIRE(world.touchesCar(world.playerPosition(), kEnterRange));
    world.update(pressE());
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.checkInvariants().empty());
    getInNearCar(world);
}

TEST_CASE("an active traffic car blocks the player, and after deactivateCar it does not") {
    World world;
    // East side of the middle street, facing north. Its north end is 2.2 m
    // north of its center.
    const Vec2 spot{5.5F, -20.0F};
    world.activateCar(kFirstTraffic, spot, kNorth, 5);
    CHECK(world.checkInvariants().empty());
    world.placePlayer({spot.x, spot.y + 6.0F});
    CHECK(walkSouth(world, 2.0F).empty());
    // The player stops at the car's north end, and the car stays put.
    const float northEnd = spot.y + kCarHalfSize.x;
    CHECK(world.playerPosition().y > northEnd + kPlayerRadius - kSolidOverlapTolerance);
    CHECK(world.playerPosition().y < northEnd + kPlayerRadius + 0.1F);
    CHECK(distanceBetween(world.carPosition(kFirstTraffic), spot) < 0.01F);

    // Turned off, the car is out of the way: the player walks on, past the
    // spot where it stood.
    world.deactivateCar(kFirstTraffic);
    CHECK_FALSE(world.carActive(kFirstTraffic));
    CHECK(world.checkInvariants().empty());
    CHECK(walkSouth(world, 2.0F).empty());
    CHECK(world.playerPosition().y < spot.y - kCarHalfSize.x - 5.0F);
}

TEST_CASE("the player's car pushes an active traffic car") {
    World world;
    getInNearCar(world); // the near car faces south
    // A traffic car stands in its way, 15 m to the south, also facing south.
    const Vec2 spot{world.carPosition(kNearCar).x, world.carPosition(kNearCar).y - 15.0F};
    world.activateCar(kFirstTraffic, spot, -kNorth, 5);
    InputState gas;
    gas.drive.throttle = 1.0F;
    CHECK(runChecked(world, gas, 2 * kSimHz).empty());
    CHECK(world.carPosition(kFirstTraffic).y < spot.y - 1.0F);
    CHECK(world.playerCar() == kNearCar);
}

TEST_CASE("an active traffic car gets the usual car checks, and an inactive one gets none") {
    World world;
    // The middle of the test scene's first block: inside a building.
    const Vec2 inBuilding = makeTestScene().front().center;
    world.placeCar(kFirstTraffic, inBuilding, 0.0F);
    CHECK(world.checkInvariants().empty()); // inactive: out of the world
    world.activateCar(kFirstTraffic, inBuilding, 0.0F, 5);
    const std::string car = "car " + std::to_string(kFirstTraffic);
    CHECK(reports(world.checkInvariants(), car + " is inside a solid"));
}

TEST_CASE("an AI car whose body disagrees with its active flag is reported") {
    World world;
    const std::string car = "car " + std::to_string(kFirstTraffic);
    // Inactive, but its body is on.
    world.setCarBodyOn(kFirstTraffic, true);
    CHECK(reports(world.checkInvariants(), car + " is inactive, but its body is turned on"));
    world.setCarBodyOn(kFirstTraffic, false);
    CHECK(world.checkInvariants().empty());
    // Active, but its body is off.
    world.activateCar(kFirstTraffic, {5.5F, -20.0F}, kNorth, 5);
    CHECK(world.checkInvariants().empty());
    world.setCarBodyOn(kFirstTraffic, false);
    CHECK(reports(world.checkInvariants(), car + " is active, but its body is turned off"));
}

// --- The police pool ---------------------------------------------------------

namespace {

// The first police car of a city.
std::size_t firstPolice(const World& world) {
    return world.parkedCarCount() + kMaxTrafficCars;
}

// Open ground in the sample map, away from its streets and houses.
constexpr Vec2 kOpenGround{60.0F, 40.0F};

} // namespace

TEST_CASE("the police cars have the last body ids") {
    // Box2D numbers its bodies 1, 2, 3 and so on. In a city, the one static
    // body comes first, then the parked cars, the traffic, the player and the
    // pedestrians. So a pool that is made last changes none of their numbers.
    const World world(sampleMap());
    const std::size_t police = firstPolice(world);
    REQUIRE(world.carCount() == police + kMaxPoliceCars);
    const auto number = [&world](std::size_t car) {
        return static_cast<std::size_t>(world.carBody(car).index1);
    };
    for (std::size_t i = 0; i < police; ++i) {
        CAPTURE(i);
        CHECK(number(i) == i + 2);
    }
    const std::size_t olderBodies = 1 + police + 1 + world.pedestrianCount();
    for (std::size_t k = 0; k < kMaxPoliceCars; ++k) {
        CAPTURE(k);
        CHECK(number(police + k) == olderBodies + k + 1);
    }
}

TEST_CASE("E next to a police car does nothing, active or not") {
    World world(sampleMap());
    const std::size_t police = firstPolice(world);
    // 1 m west of its side: close enough to get in, if it were free.
    const Vec2 beside{kOpenGround.x - kCarHalfSize.y - 1.0F, kOpenGround.y};
    world.placePlayer(beside);
    REQUIRE_FALSE(world.touchesCar(beside, kEnterRange));
    SUBCASE("active") {
        world.activateCar(police, kOpenGround, kNorth, 5);
        CHECK(world.activePoliceCount() == 1);
        CHECK(world.activeTrafficCount() == 0);
        REQUIRE(world.touchesCar(beside, kEnterRange));
    }
    SUBCASE("inactive") {
        world.placeCar(police, kOpenGround, kNorth);
    }
    const std::size_t parked = world.parkedCarCount();
    world.update(pressE());
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.parkedCarCount() == parked);
    CHECK(world.checkInvariants().empty());
    // A parked car on the player's other side still works.
    world.placeCar(0, {beside.x - kCarHalfSize.y - 1.0F, beside.y}, kNorth);
    world.update(pressE());
    CHECK(world.playerCar() == 0U);
}

TEST_CASE("a police car whose body disagrees with its active flag is reported") {
    World world(sampleMap());
    // The last one, so a check that forgets part of the pool fails too.
    const std::size_t police = world.carCount() - 1;
    REQUIRE(world.carIsPolice(police));
    const std::string car = "car " + std::to_string(police);
    // Inactive, but its body is on.
    world.setCarBodyOn(police, true);
    CHECK(reports(world.checkInvariants(), car + " is inactive, but its body is turned on"));
    world.setCarBodyOn(police, false);
    CHECK(world.checkInvariants().empty());
    // Active, but its body is off.
    world.activateCar(police, kOpenGround, kNorth, 5);
    CHECK(world.checkInvariants().empty());
    world.setCarBodyOn(police, false);
    CHECK(reports(world.checkInvariants(), car + " is active, but its body is turned off"));
}

TEST_CASE("an active police car gets the usual car checks, and an inactive one gets none") {
    World world(sampleMap());
    const std::size_t police = firstPolice(world);
    const Vec2 inHouse{15.0F, 10.0F}; // the middle of the square house
    world.placeCar(police, inHouse, 0.0F);
    CHECK(world.checkInvariants().empty()); // inactive: out of the world
    world.activateCar(police, inHouse, 0.0F, 5);
    const std::string car = "car " + std::to_string(police);
    CHECK(reports(world.checkInvariants(), car + " is inside a solid"));
}

TEST_CASE("the test scene has no pedestrians") {
    World world;
    CHECK(world.pedestrianCount() == 0);
    CHECK(world.activePedestrianCount() == 0);
    CHECK_FALSE(world.hasSidewalks());
    CHECK_THROWS_AS((void)world.pedestrianPosition(0), std::out_of_range);
    CHECK(runChecked(world, InputState{}, kSimHz).empty());
    CHECK(world.activePedestrianCount() == 0);
}

TEST_CASE("a city holds kMaxPedestrians pedestrians, all off until the first step") {
    World world(sampleMap());
    REQUIRE(world.hasSidewalks());
    CHECK(world.pedestrianCount() == kMaxPedestrians);
    CHECK(world.activePedestrianCount() == 0);
    // The body and shape counts include the pool's bodies, which are off.
    CHECK(world.checkInvariants().empty());
    CHECK(runChecked(world, InputState{}, kSimHz).empty());
    CHECK(world.activePedestrianCount() > 0);
    CHECK(world.activePedestrianCount() <= kMaxPedestrians);
}

TEST_CASE("the pedestrian rules catch a broken pedestrian") {
    World world(sampleMap());
    world.update(InputState{});
    std::optional<std::size_t> found;
    for (std::size_t i = 0; i < world.pedestrianCount() && !found; ++i) {
        if (world.pedestrianActive(i) && world.pedestrianState(i) == WalkerState::Walk) {
            found = i;
        }
    }
    REQUIRE(found);
    const std::size_t i = *found;
    const std::string person = "pedestrian " + std::to_string(i);
    REQUIRE(world.checkInvariants().empty());

    SUBCASE("inside a building") {
        world.placePedestrian(i, {15.0F, 10.0F}); // the middle of the square house
        CHECK(reports(world.checkInvariants(), person + " is inside a solid"));
    }
    SUBCASE("off the sidewalk with no push") {
        // An open spot, far from every sidewalk line.
        const Vec2 open{60.0F, 40.0F};
        REQUIRE_FALSE(world.touchesSolid(open, 1.0F));
        world.placePedestrian(i, open);
        CHECK(reports(world.checkInvariants(), person + " left the sidewalk"));
    }
    SUBCASE("too far from the camera") {
        // Inside the city, but past the despawn distance plus kDespawnSlack.
        const Vec2 corner{115.0F, 85.0F};
        REQUIRE(distanceBetween(corner, world.cameraFocus()) >
                pedestrianRing(world.cameraDistance()).despawn + kDespawnSlack);
        world.placePedestrian(i, corner);
        CHECK(reports(world.checkInvariants(), person + " is past the despawn ring"));
    }
    SUBCASE("outside the area") {
        world.placePedestrian(i, {world.areaMax().x + 10.0F, 0.0F});
        CHECK(reports(world.checkInvariants(), person + " is outside the area or not finite"));
    }
    SUBCASE("dead, or with health that cannot be") {
        const auto withHealth = [&world, i](float points) {
            world.setPedestrianHealth(i, Health{.points = points});
            return world.checkInvariants();
        };
        const std::string rule = person + " is dead but still walks";
        CHECK(withHealth(0.5F).empty());
        CHECK(withHealth(kMaxHealth).empty());
        CHECK(reports(withHealth(0.0F), rule));
        CHECK(reports(withHealth(-1.0F), rule));
        CHECK(reports(withHealth(kMaxHealth + 1.0F), rule));
        CHECK(reports(withHealth(std::nanf("")), rule));
    }
    SUBCASE("dead, and lying outside the area") {
        world.placePlayer({world.areaMax().x - 20.0F, 0.0F}); // so they are in view
        world.placePedestrian(i, {world.areaMax().x + 10.0F, 0.0F});
        world.setPedestrianHealth(i, Health{.points = 0.0F});
        world.update(InputState{});
        CHECK(
            reports(world.checkInvariants(), "a fallen person is outside the area or not finite"));
    }
    SUBCASE("under a car") {
        world.placePedestrian(i, world.carPosition(0));
        CHECK(reports(world.checkInvariants(), "a car sinks into " + person));
    }
}
