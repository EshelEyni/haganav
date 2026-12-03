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
    east.panX = 1.0F;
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
    north.panY = 1.0F;
    for (int i = 0; i < 6000; ++i) {
        world.update(north);
    }
    CHECK(world.cameraFocus().y == doctest::Approx(kTestAreaHalfSize));
    CHECK(world.checkInvariants().empty());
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
    CHECK(world.cameraDistance() == doctest::Approx(kCameraCityStartDistance));
    CHECK_FALSE(world.cratePosition().has_value());
    CHECK(world.buildings().empty());
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the camera can roam the whole city but not leave it") {
    World world(smallCity());
    InputState northEast;
    northEast.panX = 1.0F;
    northEast.panY = 1.0F;
    for (int i = 0; i < 600; ++i) {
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
