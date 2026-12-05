#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/parked_cars.hpp"
#include "core/player.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <numbers>
#include <string>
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
    REQUIRE(world.carCount() == expected.size());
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

TEST_CASE("boxTouchesSolid finds buildings and walls, in the test scene and in a city") {
    SUBCASE("test scene") {
        const World world;
        const Building& block = world.buildings()[0];
        const float right = block.center.x + (block.size.x / 2.0F); // its east face
        // In the street, and 1 mm into the east face.
        CHECK_FALSE(world.boxTouchesSolid({{right + 3.0F, block.center.y}, kCarHalfSize, 0.0F}));
        CHECK(world.boxTouchesSolid(
            {{right + kCarHalfSize.x - 0.001F, block.center.y}, kCarHalfSize, 0.0F}));
        // Turned 45 degrees, a back corner reaches out to the west by
        // (2.2 + 0.9) * cos(45 degrees), about 2.19 m from the center.
        const float corner =
            (kCarHalfSize.x + kCarHalfSize.y) * std::numbers::sqrt2_v<float> / 2.0F;
        CHECK_FALSE(world.boxTouchesSolid({{right + corner + 0.01F, block.center.y},
                                           kCarHalfSize,
                                           std::numbers::pi_v<float> / 4.0F}));
        CHECK(world.boxTouchesSolid({{right + corner - 0.01F, block.center.y},
                                     kCarHalfSize,
                                     std::numbers::pi_v<float> / 4.0F}));
        // Inside the block, at the test area wall, and a broken box.
        CHECK(world.boxTouchesSolid({block.center, kCarHalfSize, 0.0F}));
        CHECK(world.boxTouchesSolid({{kTestAreaHalfSize - 1.0F, 0.0F}, kCarHalfSize, 0.0F}));
        CHECK(world.boxTouchesSolid({{0.0F, 0.0F}, kCarHalfSize, std::nanf("")}));
    }
    SUBCASE("city") {
        const World world(sampleMap());
        // The square house is x 10..20, y 5..15.
        CHECK(world.boxTouchesSolid({{15.0F, 10.0F}, kCarHalfSize, 0.0F}));
        CHECK(world.boxTouchesSolid({{15.0F, 5.0F - kCarHalfSize.y}, kCarHalfSize, 0.0F}));
        CHECK_FALSE(
            world.boxTouchesSolid({{15.0F, 5.0F - kCarHalfSize.y - 0.1F}, kCarHalfSize, 0.0F}));
    }
}

TEST_CASE("a car teleported into a city building is reported") {
    World world(sampleMap());
    REQUIRE(world.carCount() > 0);
    world.placeCar(0, {15.0F, 10.0F}, 0.0F); // the middle of the square house
    const std::vector<std::string> broken = world.checkInvariants();
    CHECK(reports(broken, "car 0 is inside a solid"));
}
