#include "core/physics_world.hpp"

#include <doctest/doctest.h>

using namespace haganav::core;

TEST_CASE("a moving body moves when the physics world steps") {
    PhysicsWorld physics;
    const b2BodyId body = physics.addDynamicBox({0.0F, 0.0F}, {0.5F, 0.5F}, {10.0F, 0.0F}, 0.0F);
    for (int i = 0; i < 60; ++i) {
        physics.step(1.0F / 60.0F);
    }
    // One second at 10 m/s east, no gravity, no friction: about 10 m east.
    const Vec2 p = physics.position(body);
    CHECK(p.x == doctest::Approx(10.0F).epsilon(0.01));
    CHECK(p.y == doctest::Approx(0.0F));
}

TEST_CASE("a body bounces off a static wall") {
    PhysicsWorld physics;
    physics.addStaticBox({5.0F, 0.0F}, {0.5F, 5.0F});
    const b2BodyId body = physics.addDynamicBox({0.0F, 0.0F}, {0.5F, 0.5F}, {8.0F, 0.0F}, 1.0F);
    for (int i = 0; i < 60; ++i) {
        physics.step(1.0F / 60.0F);
    }
    CHECK(physics.velocity(body).x < 0.0F); // now moving west
    CHECK(physics.position(body).x < 4.5F); // never passed through the wall
    CHECK(physics.bodyCount() == 2);
}
