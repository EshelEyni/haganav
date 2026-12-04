#include "core/physics_world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <limits>

using namespace haganav::core;

namespace {

constexpr float kStep = 1.0F / 60.0F;

// Pushes a circle of radius 0.3 m east at 7 m/s (11.7 cm a step) into a wall
// whose west face is at x = 5, for 1 s. It tries 12 starts, spread across
// one step, so the step that reaches the wall ends at a different depth each
// time. Returns the deepest the circle got into the wall, in meters.
// `safetyFactor` < 0 keeps Box2D's default.
float deepestSink(float safetyFactor) {
    constexpr float kRadius = 0.3F;
    constexpr float kSpeed = 7.0F;
    constexpr int kStarts = 12;
    float deepest = 0.0F;
    for (int k = 0; k < kStarts; ++k) {
        PhysicsWorld physics;
        physics.addStaticBox({5.5F, 0.0F}, {0.5F, 5.0F});
        const float offset = kSpeed * kStep * static_cast<float>(k) / kStarts;
        const b2BodyId body = physics.addDynamicCircle({1.0F - offset, 0.0F}, kRadius);
        if (safetyFactor >= 0.0F) {
            REQUIRE(physics.setSafetyFactor(body, safetyFactor));
        }
        for (int i = 0; i < 60; ++i) {
            physics.setVelocity(body, {kSpeed, 0.0F});
            physics.step(kStep);
            deepest = std::max(deepest, physics.position(body).x + kRadius - 5.0F);
        }
    }
    return deepest;
}

} // namespace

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

TEST_CASE("a low safety factor stops a fast circle at a wall, not in it") {
    // Box2D's default does not sweep a circle this slow. For some starts it
    // sinks more than 5 cm into the wall before Box2D pushes it out.
    CHECK(deepestSink(-1.0F) > 0.05F);
    // Swept, it stops about 5 mm into the wall from every start.
    CHECK(deepestSink(0.1F) < 0.01F);
}

TEST_CASE("setSafetyFactor refuses a bad value and a body from another world") {
    PhysicsWorld physics;
    PhysicsWorld other;
    const b2BodyId body = physics.addDynamicCircle({0.0F, 0.0F}, 0.3F);
    const b2BodyId stranger = other.addDynamicCircle({0.0F, 0.0F}, 0.3F);
    CHECK(physics.setSafetyFactor(body, 0.1F));
    CHECK(physics.setSafetyFactor(body, 0.0F)); // zero is fine: always sweep
    CHECK_FALSE(physics.setSafetyFactor(body, -0.1F));
    CHECK_FALSE(physics.setSafetyFactor(body, std::numeric_limits<float>::quiet_NaN()));
    CHECK_FALSE(physics.setSafetyFactor(body, std::numeric_limits<float>::infinity()));
    CHECK_FALSE(physics.setSafetyFactor(stranger, 0.1F));
}
