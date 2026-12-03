#include "core/world.hpp"

#include <doctest/doctest.h>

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
    const Vec2 start = world.cratePosition();
    for (int i = 0; i < 60; ++i) {
        world.update({});
    }
    const Vec2 end = world.cratePosition();
    CHECK((end.x != start.x || end.y != start.y));
}
