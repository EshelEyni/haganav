#include "core/world.hpp"

#include <doctest/doctest.h>

#include <string>

using namespace haganav::core;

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

TEST_CASE("update advances the tick and pans the camera") {
    World world;
    InputState east;
    east.move.x = 1.0F;
    for (int i = 0; i < 30; ++i) {
        world.update(east);
    }
    CHECK(world.tick() == 30);
    CHECK(world.cameraFocus().x > 0.0F);
    CHECK(world.cameraFocus().y == doctest::Approx(0.0F));
    CHECK(world.previousCameraFocus().x < world.cameraFocus().x);
}

TEST_CASE("the camera cannot leave the test area") {
    World world;
    InputState north;
    north.move.y = 1.0F;
    for (int i = 0; i < 6000; ++i) {
        world.update(north);
    }
    CHECK(world.cameraFocus().y == doctest::Approx(kTestAreaHalfSize));
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("pan speed scales with zoom") {
    // Zoom all the way in on one world and all the way out on the other,
    // then pan both east for one step.
    World close;
    World far;
    InputState zoomIn;
    zoomIn.zoom = 1000.0F;
    InputState zoomOut;
    zoomOut.zoom = -1000.0F;
    close.update(zoomIn);
    far.update(zoomOut);

    InputState east;
    east.move.x = 1.0F;
    close.update(east);
    far.update(east);

    const float closeStep = close.cameraFocus().x - close.previousCameraFocus().x;
    const float farStep = far.cameraFocus().x - far.previousCameraFocus().x;
    CHECK(closeStep > 0.0F);
    // Twice the distance gives twice the speed, so the screen scrolls at
    // the same rate at every zoom.
    CHECK(farStep / closeStep == doctest::Approx(far.cameraDistance() / close.cameraDistance()));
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

namespace {

CityMap smallCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-500.0F, -400.0F};
    map.city.boundsMax = {800.0F, 600.0F};
    MapBuilding b;
    b.height = 9.0F;
    b.footprint = {{0, 0}, {10, 0}, {10, 10}};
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
    CHECK(world.cameraFocus().x == doctest::Approx(0.0F));
    CHECK(world.cameraFocus().y == doctest::Approx(0.0F));
    // The city opens at the default straight-down view.
    CHECK(world.cameraDistance() == doctest::Approx(kCameraDefaultDistance));
    CHECK(world.previousCameraDistance() == doctest::Approx(kCameraDefaultDistance));
    CHECK_FALSE(world.cratePosition().has_value());
    CHECK(world.buildings().empty());
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the camera can roam the whole city but not leave it") {
    World world(smallCity());
    InputState northEast;
    northEast.move.x = 1.0F;
    northEast.move.y = 1.0F;
    // 20 seconds: enough to cross 800 m at the default zoom's pan speed.
    for (int i = 0; i < 1200; ++i) {
        world.update(northEast);
    }
    CHECK(world.cameraFocus().x == doctest::Approx(800.0F));
    CHECK(world.cameraFocus().y == doctest::Approx(600.0F));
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

    // The camera stays put on later steps with no input.
    world.update({});
    CHECK(world.cameraFocus().x == doctest::Approx(30.0F));
    CHECK(world.cameraDistance() == doctest::Approx(90.0F));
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
        CHECK(world.cameraDistance() == kCameraDefaultDistance);
    }
    SUBCASE("values in range are used as given") {
        World world;
        const StartCameraClamps clamps = placeStartCamera(world, Vec2{30.0F, -40.0F}, 90.0F);
        CHECK_FALSE(clamps.focus);
        CHECK_FALSE(clamps.height);
        CHECK(world.cameraFocus().x == 30.0F);
        CHECK(world.cameraDistance() == 90.0F);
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
    }
}
