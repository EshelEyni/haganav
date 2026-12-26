#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walk_network.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/spawn_ring.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = 1.0F / 60.0F;
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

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

TEST_CASE("a car body adds one body and one shape") {
    PhysicsWorld physics;
    const b2BodyId car = physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    CHECK(physics.owns(car));
    CHECK(physics.bodyCount() == 1);
    CHECK(physics.shapeCount() == 1);
    CHECK(physics.shapesOn(car) == 1);
    CHECK(physics.enabled(car));
    CHECK(physics.awake(car));
}

TEST_CASE("a car body made with BodyStart::Off starts turned off, and turns on later") {
    PhysicsWorld physics;
    const b2BodyId off =
        physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, BodyStart::Off);
    // A second car on the very same spot, also off: they do not touch.
    const b2BodyId twin =
        physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, BodyStart::Off);
    CHECK(physics.owns(off));
    CHECK(physics.bodyCount() == 2);
    CHECK(physics.shapeCount() == 2);
    CHECK(physics.shapesOn(off) == 1);
    CHECK_FALSE(physics.enabled(off));
    CHECK_FALSE(physics.awake(off));
    physics.step(kStep);
    CHECK(physics.movedBodies().empty());
    CHECK(physics.position(twin).x == 0.0F);

    // Turned on somewhere else, it is a normal awake car.
    physics.teleport(off, {10.0F, 0.0F}, 0.0F);
    physics.setEnabled(off, true);
    CHECK(physics.enabled(off));
    CHECK(physics.awake(off));
    physics.setVelocity(off, {5.0F, 0.0F});
    physics.step(kStep);
    CHECK(physics.position(off).x > 10.0F);
    CHECK(physics.position(twin).x == 0.0F);
}

TEST_CASE("a circle made with BodyStart::Off starts turned off, and turns on later") {
    PhysicsWorld physics;
    // Two people on the very same spot, both off: they do not touch.
    const b2BodyId off = physics.addDynamicCircle({0.0F, 0.0F}, 0.3F, 250.0F, BodyStart::Off);
    const b2BodyId twin = physics.addDynamicCircle({0.0F, 0.0F}, 0.3F, 250.0F, BodyStart::Off);
    CHECK(physics.bodyCount() == 2);
    CHECK(physics.shapeCount() == 2);
    CHECK_FALSE(physics.enabled(off));
    CHECK_FALSE(physics.enabled(twin));
    physics.step(kStep);
    CHECK(physics.movedBodies().empty());
    CHECK(physics.position(off).x == 0.0F);
    CHECK(physics.position(twin).x == 0.0F);

    // Turned on somewhere else, it moves as a normal circle.
    physics.teleport(off, {10.0F, 0.0F});
    physics.setEnabled(off, true);
    CHECK(physics.enabled(off));
    physics.setVelocity(off, {1.5F, 0.0F});
    physics.step(kStep);
    CHECK(physics.position(off).x > 10.0F);
    CHECK(physics.position(twin).x == 0.0F);
    CHECK_FALSE(physics.enabled(twin));
}

TEST_CASE("a car body turns by its angular velocity in one step") {
    PhysicsWorld physics;
    const b2BodyId car = physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    physics.setAngularVelocity(car, 2.0F);
    CHECK(physics.angularVelocity(car) == doctest::Approx(2.0F));
    physics.step(kStep);
    // 2 rad/s for 1/60 s turns it 1/30 rad counter-clockwise.
    CHECK(physics.heading(car) == doctest::Approx(2.0F * kStep).epsilon(0.01));
    CHECK(physics.angularVelocity(car) == doctest::Approx(2.0F)); // nothing slows it down
    // It turns about its center, so the center stays put.
    CHECK(physics.position(car).x == doctest::Approx(0.0F));
    CHECK(physics.position(car).y == doctest::Approx(0.0F));
}

TEST_CASE("a body that never spins ignores a turn rate") {
    PhysicsWorld physics;
    const b2BodyId person = physics.addDynamicCircle({0.0F, 0.0F}, 0.3F);
    physics.setAngularVelocity(person, 2.0F);
    physics.step(kStep);
    CHECK(physics.angularVelocity(person) == 0.0F);
    CHECK(physics.heading(person) == 0.0F);
}

TEST_CASE("heading() gives back the heading from addCarBody() and teleport()") {
    PhysicsWorld physics;
    const b2BodyId car = physics.addCarBody({3.0F, 4.0F}, 1.0F, kCarHalfSize, kCarDensity, true);
    CHECK(physics.heading(car) == doctest::Approx(1.0F));

    // A teleport sets the place and the heading, and stops all motion.
    physics.setVelocity(car, {5.0F, 0.0F});
    physics.setAngularVelocity(car, 1.0F);
    physics.teleport(car, {-2.0F, 7.0F}, -2.5F);
    CHECK(physics.heading(car) == doctest::Approx(-2.5F));
    CHECK(physics.position(car).x == doctest::Approx(-2.0F));
    CHECK(physics.position(car).y == doctest::Approx(7.0F));
    CHECK(physics.velocity(car).x == 0.0F);
    CHECK(physics.angularVelocity(car) == 0.0F);

    // The teleport without a heading keeps the heading.
    physics.teleport(car, {1.0F, 1.0F});
    CHECK(physics.heading(car) == doctest::Approx(-2.5F));

    // Headings come back between -pi and pi: three quarters of a turn
    // counter-clockwise points the same way as a quarter turn clockwise.
    physics.teleport(car, {1.0F, 1.0F}, 1.5F * kPi);
    CHECK(physics.heading(car) == doctest::Approx(-0.5F * kPi));
}

TEST_CASE("a sleeping car stays put until another body hits it") {
    PhysicsWorld physics;
    const b2BodyId parked =
        physics.addCarBody({5.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, false);
    const b2BodyId mover =
        physics.addCarBody({-20.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    CHECK_FALSE(physics.awake(parked));
    CHECK(physics.awake(mover));
    physics.setVelocity(mover, {10.0F, 0.0F});

    // The gap between the cars is 20.6 m, so at 10 m/s the mover needs
    // about 2 s to reach the parked car. Until then it sleeps and stays put.
    bool sleptInPlace = true;
    for (int i = 0; i < 90; ++i) {
        physics.step(kStep);
        const Vec2 p = physics.position(parked);
        sleptInPlace = sleptInPlace && !physics.awake(parked) && p.x == 5.0F && p.y == 0.0F;
    }
    CHECK(sleptInPlace);

    // The hit wakes it, and the mover pushes it east.
    for (int i = 0; i < 90; ++i) {
        physics.step(kStep);
    }
    CHECK(physics.awake(parked));
    CHECK(physics.position(parked).x > 6.0F);
}

TEST_CASE("movedBodies lists the bodies Box2D moved, and says when one fell asleep") {
    PhysicsWorld physics;
    physics.addStaticBox({50.0F, 0.0F}, {1.0F, 1.0F});
    const b2BodyId parked =
        physics.addCarBody({5.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, false);
    const b2BodyId mover =
        physics.addCarBody({-20.0F, 10.0F}, 0.5F, kCarHalfSize, kCarDensity, true);
    physics.setVelocity(mover, {3.0F, 0.0F});
    physics.step(kStep);

    // Only the awake car moved. The static box and the sleeping car did not.
    const std::vector<BodyMove> moved = physics.movedBodies();
    REQUIRE(moved.size() == 1);
    CHECK(B2_ID_EQUALS(moved[0].body, mover));
    CHECK(moved[0].position.x == physics.position(mover).x);
    CHECK(moved[0].position.y == physics.position(mover).y);
    CHECK(moved[0].heading == doctest::Approx(0.5F));
    CHECK_FALSE(moved[0].fellAsleep);
    CHECK_FALSE(physics.awake(parked));

    // Stopped, the car falls asleep after a while. The step where it does
    // says so, and after that it is not listed any more.
    physics.setVelocity(mover, {0.0F, 0.0F});
    bool sawFallAsleep = false;
    for (int i = 0; i < 2 * 60 && physics.awake(mover); ++i) {
        physics.step(kStep);
        const std::vector<BodyMove> now = physics.movedBodies();
        sawFallAsleep = sawFallAsleep || (now.size() == 1 && now[0].fellAsleep);
    }
    CHECK(sawFallAsleep);
    physics.step(kStep);
    CHECK(physics.movedBodies().empty());
}

TEST_CASE("a disabled car does not move, and nothing hits it") {
    PhysicsWorld physics;
    const b2BodyId parked = physics.addCarBody({5.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    const b2BodyId mover = physics.addCarBody({-5.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    physics.setEnabled(parked, false);
    CHECK_FALSE(physics.enabled(parked));
    CHECK_FALSE(physics.awake(parked));
    // The disabled body still exists, with its shape.
    CHECK(physics.bodyCount() == 2);
    CHECK(physics.shapeCount() == 2);
    CHECK(physics.shapesOn(parked) == 1);

    physics.setVelocity(parked, {0.0F, 10.0F}); // a disabled body ignores this
    physics.setVelocity(mover, {10.0F, 0.0F});
    for (int i = 0; i < 120; ++i) {
        physics.step(kStep);
    }
    // The mover drove right through the parked car's spot. The parked car
    // did not move.
    CHECK(physics.position(mover).x == doctest::Approx(15.0F).epsilon(0.01));
    CHECK(physics.position(parked).x == 5.0F);
    CHECK(physics.position(parked).y == 0.0F);

    // Enabled again, it is solid again. The mover hits it and pushes it east.
    physics.setEnabled(parked, true);
    CHECK(physics.enabled(parked));
    physics.teleport(mover, {-5.0F, 0.0F}, 0.0F);
    constexpr float kMoverSpeed = 10.0F;
    physics.setVelocity(mover, {kMoverSpeed, 0.0F});
    float smallestGap = std::numeric_limits<float>::max();
    for (int i = 0; i < 120; ++i) {
        physics.step(kStep);
        smallestGap = std::min(smallestGap, physics.position(parked).x - physics.position(mover).x);
    }
    // Box2D sweeps a moving body only against static shapes, not against
    // another moving body. So the mover may sink into the car by up to one
    // step of travel (17 cm here) before the contact pushes them apart. It
    // never passes through.
    CHECK(smallestGap > (2.0F * kCarHalfSize.x) - (kMoverSpeed * kStep));
    CHECK(physics.position(parked).x > 6.0F);
}

TEST_CASE("a car drives through a kPropCategory circle, but a person and a plain circle stop") {
    // Three lanes, each with a circle at x = 0 and a body that starts 6 m
    // west of it. Each body is pushed east at 10 m/s for 1 s, like a held
    // key. With nothing in the way, that carries it 10 m.
    constexpr float kCircleRadius = 0.2F;
    constexpr float kPersonRadius = 0.3F;
    constexpr float kSpeed = 10.0F;
    PhysicsWorld physics;
    const b2BodyId city = physics.addStaticBody();
    REQUIRE(physics.addCircleShape(city, {0.0F, 0.0F}, kCircleRadius, kPropCategory));
    REQUIRE(physics.addCircleShape(city, {0.0F, 10.0F}, kCircleRadius, kPropCategory));
    REQUIRE(physics.addCircleShape(city, {0.0F, 20.0F}, kCircleRadius)); // kSolidCategory

    const b2BodyId car = physics.addCarBody({-6.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    const b2BodyId person = physics.addDynamicCircle({-6.0F, 10.0F}, kPersonRadius);
    const b2BodyId blocked =
        physics.addCarBody({-6.0F, 20.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    // Sweep each body along its path, so it stops at a circle instead of
    // sinking into it. Then a stop is easy to measure.
    REQUIRE(physics.setSafetyFactor(car, kCarSafetyFactor));
    REQUIRE(physics.setSafetyFactor(person, 0.1F));
    REQUIRE(physics.setSafetyFactor(blocked, kCarSafetyFactor));
    const std::array<b2BodyId, 3> bodies{car, person, blocked};
    for (int i = 0; i < 60; ++i) {
        for (const b2BodyId body : bodies) {
            physics.setVelocity(body, {kSpeed, 0.0F});
        }
        physics.step(kStep);
    }

    // The car drove through the circle as if it were not there.
    CHECK(physics.position(car).x == doctest::Approx(4.0F).epsilon(0.01));
    CHECK(physics.position(car).y == doctest::Approx(0.0F));
    CHECK(physics.velocity(car).x == doctest::Approx(kSpeed));
    // A person stops at the same kind of circle.
    constexpr float kSkin = 0.02F; // Box2D lets a body rest this far in
    const float personFace = -kCircleRadius - kPersonRadius;
    CHECK(physics.position(person).x <= personFace + kSkin);
    CHECK(physics.position(person).x >= personFace - kSkin);
    // A plain circle still stops a car.
    const float carFace = -kCircleRadius - kCarHalfSize.x;
    CHECK(physics.position(blocked).x <= carFace + kSkin);
    CHECK(physics.position(blocked).x >= carFace - kSkin);
}

namespace {

// A person of radius 0.45 m stands with their back to a wall. A car is
// thrown at them at 30 m/s, its nose 0.3 m away. Returns the deepest the car
// got into the person in 1 s, in meters. `bullet` makes the car a bullet.
float deepestCarInPerson(bool bullet) {
    constexpr float kPersonRadius = 0.45F;
    constexpr float kSpeed = 30.0F;
    PhysicsWorld physics;
    physics.addStaticBox({-1.0F, 0.0F}, {1.0F, 5.0F}); // its east face is at x = 0
    const b2BodyId person = physics.addDynamicCircle({kPersonRadius, 0.0F}, kPersonRadius, 250.0F);
    REQUIRE(physics.setSafetyFactor(person, 0.1F));
    const float carX = (2.0F * kPersonRadius) + 0.3F + kCarHalfSize.x;
    const b2BodyId car = physics.addCarBody({carX, 0.0F}, kPi, kCarHalfSize, kCarDensity, true);
    REQUIRE(physics.setSafetyFactor(car, kCarSafetyFactor));
    REQUIRE(physics.setBullet(car, bullet));
    CHECK(physics.bullet(car) == bullet);
    physics.setVelocity(car, {-kSpeed, 0.0F});
    float deepest = 0.0F;
    for (int i = 0; i < 60; ++i) {
        physics.step(kStep);
        const TurnedBox box{physics.position(car), kCarHalfSize, physics.heading(car)};
        const float depth = kPersonRadius - signedDistanceToBox(physics.position(person), box);
        deepest = std::max(deepest, depth);
    }
    return deepest;
}

} // namespace

TEST_CASE("a fast bullet car stops at a person, and a plain car sinks into them") {
    // Box2D sweeps a plain body only against static shapes. So in the step
    // of the hit, the plain car drives a long way into the person.
    const float plain = deepestCarInPerson(false);
    const float bullet = deepestCarInPerson(true);
    CHECK(plain > 0.2F);
    // A bullet is swept against the person too. It stops at their side.
    CHECK(bullet < 0.02F);
}

TEST_CASE("bad body ids and bad numbers give NaN or false and change nothing") {
    PhysicsWorld physics;
    PhysicsWorld other;
    const b2BodyId stranger = other.addCarBody({1.0F, 2.0F}, 0.5F, kCarHalfSize, kCarDensity, true);
    for (const b2BodyId bad : std::array{stranger, b2_nullBodyId}) {
        CHECK(std::isnan(physics.heading(bad)));
        CHECK(std::isnan(physics.angularVelocity(bad)));
        CHECK_FALSE(physics.enabled(bad));
        CHECK_FALSE(physics.awake(bad));
        CHECK_FALSE(physics.bullet(bad));
        CHECK_FALSE(physics.setBullet(bad, true));
        physics.setAngularVelocity(bad, 1.0F);
        physics.setEnabled(bad, false);
        physics.teleport(bad, {9.0F, 9.0F}, 2.0F);
    }
    // The stranger's own world saw no change.
    CHECK(other.enabled(stranger));
    CHECK(other.heading(stranger) == doctest::Approx(0.5F));
    CHECK(other.angularVelocity(stranger) == 0.0F);
    CHECK(other.position(stranger).x == 1.0F);

    // Bad numbers for a good body change nothing.
    const b2BodyId car = physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    physics.setAngularVelocity(car, kNaN);
    physics.setAngularVelocity(car, kInfinity);
    CHECK(physics.angularVelocity(car) == 0.0F);
    physics.teleport(car, {kNaN, 0.0F});
    physics.teleport(car, {kNaN, 0.0F}, 1.0F);
    physics.teleport(car, {1.0F, 1.0F}, kInfinity);
    CHECK(physics.position(car).x == 0.0F);
    CHECK(physics.position(car).y == 0.0F);
    CHECK(physics.heading(car) == 0.0F);

    // addCarBody() turns bad numbers away and adds nothing.
    CHECK_FALSE(
        physics.owns(physics.addCarBody({kNaN, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true)));
    CHECK_FALSE(
        physics.owns(physics.addCarBody({0.0F, 0.0F}, kNaN, kCarHalfSize, kCarDensity, true)));
    CHECK_FALSE(
        physics.owns(physics.addCarBody({0.0F, 0.0F}, 0.0F, {0.0F, 0.9F}, kCarDensity, true)));
    CHECK_FALSE(
        physics.owns(physics.addCarBody({0.0F, 0.0F}, 0.0F, {2.2F, -0.9F}, kCarDensity, true)));
    CHECK_FALSE(physics.owns(physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, 0.0F, true)));
    CHECK_FALSE(
        physics.owns(physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kInfinity, true)));
    CHECK(physics.bodyCount() == 1);
    CHECK(physics.shapeCount() == 1);
}

TEST_CASE("touchesAnything is true for two bodies that touch, and false apart or off") {
    PhysicsWorld physics;
    const b2BodyId car = physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    const b2BodyId other = physics.addCarBody({10.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    physics.step(kStep);
    CHECK_FALSE(physics.touchesAnything(car)); // 10 m apart
    CHECK_FALSE(physics.touchesAnything(other));

    // End to end: they touch.
    physics.teleport(other, {2.0F * kCarHalfSize.x, 0.0F}, 0.0F);
    physics.step(kStep);
    CHECK(physics.touchesAnything(car));
    CHECK(physics.touchesAnything(other));

    // Turned off, a body has no contacts, and its old partner loses one.
    physics.setEnabled(other, false);
    physics.step(kStep);
    CHECK_FALSE(physics.touchesAnything(car));
    CHECK_FALSE(physics.touchesAnything(other));

    // A static wall counts too.
    physics.addStaticBox({0.0F, kCarHalfSize.y + 0.5F}, {5.0F, 0.5F});
    physics.step(kStep);
    CHECK(physics.touchesAnything(car));
    // A body that is not in this world touches nothing.
    CHECK_FALSE(physics.touchesAnything(b2BodyId{}));
}

TEST_CASE("pushedInLastStep sees a hit that ends inside the step, and no near miss") {
    PhysicsWorld physics;
    const b2BodyId still = physics.addCarBody({0.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    const float length = 2.0F * kCarHalfSize.x;
    const float width = 2.0F * kCarHalfSize.y;

    SUBCASE("a fast hit, and the cars part in the same step (#283)") {
        // A car 11 mm behind the still one, and 1.5 m to the side, at 29 m/s.
        const b2BodyId fast =
            physics.addCarBody({-length - 0.011F, 1.5F}, 0.0F, kCarHalfSize, kCarDensity, true);
        physics.setVelocity(fast, {29.0F, 0.0F});
        CHECK_FALSE(physics.pushedInLastStep(fast, still)); // no step yet
        physics.step(kStep);
        // The boxes, grown by 6 mm on every side, do not touch. So the cars
        // are more than 12 mm apart, but the still car got a hard push.
        const Vec2 grown{kCarHalfSize.x + 0.006F, kCarHalfSize.y + 0.006F};
        REQUIRE_FALSE(boxTouchesBox({physics.position(fast), grown, physics.heading(fast)},
                                    {physics.position(still), grown, physics.heading(still)}));
        REQUIRE(physics.velocity(still).x > 5.0F);
        CHECK(physics.pushedInLastStep(fast, still));
        CHECK(physics.pushedInLastStep(still, fast));
        // A body moved after the step does not change what happened in it.
        physics.moveKeepingSpeed(fast, {-50.0F, 0.0F}, 0.0F);
        CHECK(physics.pushedInLastStep(fast, still));
        physics.step(kStep);
        CHECK_FALSE(physics.pushedInLastStep(fast, still));
    }
    SUBCASE("a car that passes 12 mm from the still one") {
        const b2BodyId fast =
            physics.addCarBody({-1.0F, width + 0.012F}, 0.0F, kCarHalfSize, kCarDensity, true);
        physics.setVelocity(fast, {23.0F, 0.0F});
        physics.step(kStep);
        // Box2D already has a contact for the two, but nothing pushed.
        REQUIRE(physics.touchesAnything(fast));
        CHECK_FALSE(physics.pushedInLastStep(fast, still));
        CHECK_FALSE(physics.pushedInLastStep(still, fast));
    }
    SUBCASE("a body that sleeps, is off, or is not in this world pushes nobody") {
        const b2BodyId other =
            physics.addCarBody({length, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
        physics.setVelocity(other, {-1.0F, 0.0F});
        physics.step(kStep);
        REQUIRE(physics.pushedInLastStep(still, other));
        CHECK_FALSE(physics.pushedInLastStep(still, still));
        CHECK_FALSE(physics.pushedInLastStep(still, b2_nullBodyId));
        CHECK_FALSE(physics.pushedInLastStep(b2_nullBodyId, still));
        // Both cars rest and fall asleep, still pressed together.
        for (int i = 0; i < 120 && physics.awake(still); ++i) {
            physics.setVelocity(still, {0.0F, 0.0F});
            physics.setVelocity(other, {0.0F, 0.0F});
            physics.step(kStep);
        }
        REQUIRE_FALSE(physics.awake(still));
        CHECK_FALSE(physics.pushedInLastStep(still, other));
        physics.setEnabled(other, false);
        CHECK_FALSE(physics.pushedInLastStep(still, other));
    }
}

TEST_CASE("solidsNear finds static shapes next to a circle, and skips bodies that move") {
    PhysicsWorld physics;
    // A wall whose west face is at x = 5, and a static body with one trunk.
    physics.addStaticBox({5.5F, 0.0F}, {0.5F, 5.0F});
    const b2BodyId props = physics.addStaticBody();
    REQUIRE(physics.addCircleShape(props, {0.0F, -3.0F}, 0.2F, kPropCategory));
    constexpr float kRadius = 0.45F;
    // A car 2 cm north of the circle below, and a person 1 cm south of it.
    // They move, so they are not solids here.
    physics.addCarBody({2.75F, kRadius + 0.02F + kCarHalfSize.y}, 0.0F, kCarHalfSize, kCarDensity,
                       false);
    physics.addDynamicCircle({4.52F, -0.76F}, 0.3F);

    // A circle 3 cm west of the wall.
    const std::vector<NearSolid> near = physics.solidsNear({4.52F, 0.0F}, kRadius, 0.05F);
    REQUIRE(near.size() == 1);
    CHECK(near[0].out.x == doctest::Approx(-1.0F));
    CHECK(near[0].out.y == doctest::Approx(0.0F));
    CHECK(near[0].gap == doctest::Approx(0.03F).epsilon(0.001));

    // 3 cm is past a 2 cm margin. A circle 1 cm into the wall gets a
    // negative gap.
    CHECK(physics.solidsNear({4.52F, 0.0F}, kRadius, 0.02F).empty());
    const std::vector<NearSolid> sunk = physics.solidsNear({4.56F, 0.0F}, kRadius, 0.05F);
    REQUIRE(sunk.size() == 1);
    CHECK(sunk[0].gap == doctest::Approx(-0.01F).epsilon(0.001));

    // The trunk counts too: it is static, though cars drive through it.
    const std::vector<NearSolid> trunk = physics.solidsNear({0.0F, -2.33F}, kRadius, 0.05F);
    REQUIRE(trunk.size() == 1);
    CHECK(trunk[0].out.y == doctest::Approx(1.0F));
    CHECK(trunk[0].gap == doctest::Approx(0.02F).epsilon(0.001));

    // A center inside the wall has no clear way out, so it gets nothing.
    CHECK(physics.solidsNear({5.5F, 0.0F}, kRadius, 0.05F).empty());
    // Open ground, and values that are not finite, give nothing.
    CHECK(physics.solidsNear({-20.0F, 0.0F}, kRadius, 0.05F).empty());
    CHECK(physics.solidsNear({kNaN, 0.0F}, kRadius, 0.05F).empty());
    CHECK(physics.solidsNear({4.52F, 0.0F}, kInfinity, 0.05F).empty());
    CHECK(physics.solidsNear({4.52F, 0.0F}, kRadius, kNaN).empty());
}

TEST_CASE("pushOutOfSolids moves a sunk car out the short way, and nothing else") {
    // A wall whose west face is at x = 5, and a trunk on the open ground.
    PhysicsWorld physics;
    const b2BodyId solids = physics.addStaticBody();
    REQUIRE(physics.addBoxShape(solids, {10.0F, 0.0F}, {5.0F, 20.0F}));
    REQUIRE(physics.addCircleShape(solids, {-20.0F, 0.0F}, 0.3F, kPropCategory));
    // A car whose nose is `sink` meters inside the wall. It gets no speed,
    // so the step only makes the contact and pushes a little by itself.
    const auto carInWall = [&physics](float sink) {
        const b2BodyId car = physics.addCarBody({5.0F - kCarHalfSize.x + sink, 0.0F}, 0.0F,
                                                kCarHalfSize, kCarDensity, true);
        physics.step(kStep);
        return car;
    };
    // How deep the car's deepest corner is. The step also turns the car a
    // little, because Box2D pushes at one corner and then at the other.
    const auto sinkOf = [&physics](b2BodyId car) {
        const float heading = physics.heading(car);
        return physics.position(car).x + (kCarHalfSize.x * std::cos(heading)) +
               (kCarHalfSize.y * std::abs(std::sin(heading))) - 5.0F;
    };

    const b2BodyId car = carInWall(0.2F);
    const float before = sinkOf(car);
    REQUIRE(before > 0.1F);
    const Vec2 velocity = physics.velocity(car);
    const float heading = physics.heading(car);
    // At most maxMove at a time.
    CHECK(physics.pushOutOfSolids(car, 0.01F, 0.05F) == doctest::Approx(0.05F));
    CHECK(sinkOf(car) == doctest::Approx(before - 0.05F).epsilon(0.001));
    // Then all the way to the allowed sink, straight out of the wall.
    CHECK(physics.pushOutOfSolids(car, 0.01F, 1.0F) ==
          doctest::Approx(before - 0.06F).epsilon(0.001));
    CHECK(sinkOf(car) == doctest::Approx(0.01F).epsilon(0.01));
    CHECK(std::abs(physics.position(car).y) < 0.001F);
    // It changes the place, and nothing else.
    CHECK(physics.velocity(car).x == velocity.x);
    CHECK(physics.velocity(car).y == velocity.y);
    CHECK(physics.heading(car) == heading);
    // Now there is nothing left to do.
    CHECK(physics.pushOutOfSolids(car, 0.02F, 1.0F) == 0.0F);

    // A car over a trunk, and a car that touches another car, stay put.
    const b2BodyId overTrunk =
        physics.addCarBody({-20.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, true);
    const b2BodyId touching =
        physics.addCarBody({-20.0F, 1.7F}, 0.0F, kCarHalfSize, kCarDensity, true);
    physics.step(kStep);
    REQUIRE(physics.touchesAnything(overTrunk));
    CHECK(physics.pushOutOfSolids(overTrunk, 0.0F, 1.0F) == 0.0F);
    CHECK(physics.pushOutOfSolids(touching, 0.0F, 1.0F) == 0.0F);

    // Bad numbers, a round body and a body from nowhere do nothing.
    CHECK(physics.pushOutOfSolids(car, kNaN, 1.0F) == 0.0F);
    CHECK(physics.pushOutOfSolids(car, 0.0F, kNaN) == 0.0F);
    CHECK(physics.pushOutOfSolids(b2_nullBodyId, 0.0F, 1.0F) == 0.0F);
    const b2BodyId person = physics.addDynamicCircle({4.6F, 10.0F}, 0.45F);
    physics.step(kStep);
    REQUIRE(physics.touchesAnything(person));
    CHECK(physics.pushOutOfSolids(person, 0.0F, 1.0F) == 0.0F);
}

TEST_CASE("castRay stops at the first thing on its way") {
    // Five things stand apart from each other, each on its own line north of
    // the start line y = 0. Static shapes come first (see addStaticBody()).
    PhysicsWorld physics;
    const b2BodyId wall = physics.addStaticBox({0.0F, 10.0F}, {2.0F, 0.5F});
    const b2BodyId props = physics.addStaticBody();
    REQUIRE(physics.addCircleShape(props, {10.0F, 10.0F}, 0.25F, kPropCategory)); // a trunk
    const b2BodyId car = physics.addCarBody({20.0F, 10.0F}, 0.0F, kCarHalfSize, kCarDensity, false);
    const b2BodyId turned =
        physics.addCarBody({30.0F, 10.0F}, kPi / 2.0F, kCarHalfSize, kCarDensity, false);
    const b2BodyId person = physics.addDynamicCircle({40.0F, 10.0F}, kPedestrianRadius);

    struct Shot {
        b2BodyId target{};
        float x = 0.0F;     // the ray runs north along this line
        float faceY = 0.0F; // where the target's south side is
    };
    const std::array<Shot, 5> shots{{{wall, 0.0F, 9.5F},
                                     {props, 10.0F, 9.75F},
                                     {car, 20.0F, 10.0F - kCarHalfSize.y},
                                     {turned, 30.0F, 10.0F - kCarHalfSize.x},
                                     {person, 40.0F, 10.0F - kPedestrianRadius}}};
    for (const Shot& shot : shots) {
        CAPTURE(shot.x);
        const std::optional<RayHit> hit = physics.castRay({shot.x, 0.0F}, {shot.x, 40.0F});
        REQUIRE(hit);
        CHECK(B2_ID_EQUALS(hit->body, shot.target));
        CHECK(hit->point.x == doctest::Approx(shot.x));
        CHECK(hit->point.y == doctest::Approx(shot.faceY));
        // The side that was hit faces south, back to the start.
        CHECK(hit->normal.x == doctest::Approx(0.0F));
        CHECK(hit->normal.y == doctest::Approx(-1.0F));
        // A ray that ends just short of the target hits nothing.
        CHECK_FALSE(physics.castRay({shot.x, 0.0F}, {shot.x, shot.faceY - 0.01F}));
    }
    // The ray only looked. The cars still sleep, also after the next step.
    CHECK_FALSE(physics.awake(car));
    CHECK_FALSE(physics.awake(turned));
    physics.step(kStep);
    CHECK_FALSE(physics.awake(car));
    CHECK_FALSE(physics.awake(turned));

    // A ray along the row, from either end, stops at the closest thing.
    const std::optional<RayHit> fromWest = physics.castRay({-10.0F, 10.0F}, {50.0F, 10.0F});
    REQUIRE(fromWest);
    CHECK(B2_ID_EQUALS(fromWest->body, wall));
    CHECK(fromWest->point.x == doctest::Approx(-2.0F));
    const std::optional<RayHit> fromEast = physics.castRay({50.0F, 10.0F}, {-10.0F, 10.0F});
    REQUIRE(fromEast);
    CHECK(B2_ID_EQUALS(fromEast->body, person));
    CHECK(fromEast->point.x == doctest::Approx(40.0F + kPedestrianRadius));
    // Between the trunk and the car, the trunk is closest going west.
    const std::optional<RayHit> fromMiddle = physics.castRay({15.0F, 10.0F}, {-10.0F, 10.0F});
    REQUIRE(fromMiddle);
    CHECK(B2_ID_EQUALS(fromMiddle->body, props));

    // A free way, and a ray that points away from everything.
    CHECK_FALSE(physics.castRay({5.0F, 0.0F}, {5.0F, 40.0F}));
    CHECK_FALSE(physics.castRay({0.0F, 0.0F}, {0.0F, -40.0F}));
}

TEST_CASE("castRay skips the shape that it starts in") {
    // Box2D's closest-ray call does this today. A shot counts on it: it
    // starts at the player's center, and must not hit the player. This test
    // fails if a new Box2D version changes it.
    PhysicsWorld physics;
    const b2BodyId wall = physics.addStaticBox({5.0F, 0.0F}, {0.5F, 5.0F});
    const b2BodyId player = physics.addDynamicCircle({0.0F, 0.0F}, kPlayerRadius);
    // From the center, and from a spot inside, near the edge.
    for (const float startX : {0.0F, 0.4F, -0.4F}) {
        CAPTURE(startX);
        const std::optional<RayHit> hit = physics.castRay({startX, 0.0F}, {20.0F, 0.0F});
        REQUIRE(hit);
        CHECK(B2_ID_EQUALS(hit->body, wall));
        CHECK(hit->point.x == doctest::Approx(4.5F));
        // With nothing else on the way, the ray hits nothing at all.
        CHECK_FALSE(physics.castRay({startX, 0.0F}, {startX, 20.0F}));
        // A ray that ends inside the circle it starts in hits nothing.
        CHECK_FALSE(physics.castRay({startX, 0.0F}, {startX, 0.1F}));
    }
    // From outside, the same circle is hit.
    const std::optional<RayHit> outside = physics.castRay({-3.0F, 0.0F}, {20.0F, 0.0F});
    REQUIRE(outside);
    CHECK(B2_ID_EQUALS(outside->body, player));
}

TEST_CASE("castRay goes through a body that is turned off") {
    PhysicsWorld physics;
    const b2BodyId wall = physics.addStaticBox({10.0F, 0.0F}, {0.5F, 5.0F});
    const b2BodyId car = physics.addCarBody({5.0F, 0.0F}, 0.0F, kCarHalfSize, kCarDensity, false);
    const auto hitBody = [&physics] {
        const std::optional<RayHit> hit = physics.castRay({0.0F, 0.0F}, {20.0F, 0.0F});
        return hit ? hit->body : b2_nullBodyId;
    };
    CHECK(B2_ID_EQUALS(hitBody(), car));
    physics.setEnabled(car, false);
    CHECK(B2_ID_EQUALS(hitBody(), wall));
    physics.setEnabled(car, true);
    CHECK(B2_ID_EQUALS(hitBody(), car));
    // A body that was never on is not there either.
    physics.addDynamicCircle({1.0F, 0.0F}, kPedestrianRadius, 1.0F, BodyStart::Off);
    CHECK(B2_ID_EQUALS(hitBody(), car));
}

TEST_CASE("castRay hits nothing for a bad value or a line with no length") {
    PhysicsWorld physics;
    physics.addStaticBox({0.0F, 0.0F}, {5.0F, 5.0F});
    for (const float bad : {kNaN, kInfinity, -kInfinity}) {
        CAPTURE(bad);
        CHECK_FALSE(physics.castRay({bad, 0.0F}, {0.0F, 0.0F}));
        CHECK_FALSE(physics.castRay({-10.0F, bad}, {0.0F, 0.0F}));
        CHECK_FALSE(physics.castRay({-10.0F, 0.0F}, {bad, 0.0F}));
        CHECK_FALSE(physics.castRay({-10.0F, 0.0F}, {0.0F, bad}));
    }
    // Both ends are finite here, but the way between them is not.
    constexpr float kHuge = std::numeric_limits<float>::max();
    CHECK_FALSE(physics.castRay({-kHuge, 0.0F}, {kHuge, 0.0F}));
    // No length, outside the box, on its edge and inside it.
    CHECK_FALSE(physics.castRay({-10.0F, 0.0F}, {-10.0F, 0.0F}));
    CHECK_FALSE(physics.castRay({-5.0F, 0.0F}, {-5.0F, 0.0F}));
    CHECK_FALSE(physics.castRay({1.0F, 1.0F}, {1.0F, 1.0F}));
    // The same ray with good numbers does hit.
    CHECK(physics.castRay({-10.0F, 0.0F}, {0.0F, 0.0F}));
}

TEST_CASE("Cars and Pedestrians find the index of their own bodies, and of no others") {
    PhysicsWorld physics;
    const b2BodyId wall = physics.addStaticBox({50.0F, 0.0F}, {0.5F, 5.0F});
    Cars cars;
    cars.add(physics, std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1},
                                  ParkedCar{.center = {10.0F, 0.0F}, .heading = 0.0F, .look = 2}});
    cars.addTrafficPool(physics, 3, {0.0F, 20.0F});
    // One sidewalk, 200 m long, and people who walk on it.
    WalkLink link{.from = 0,
                  .to = 1,
                  .kind = WalkLinkKind::Sidewalk,
                  .points = {{-100.0F, -20.0F}, {100.0F, -20.0F}},
                  .length = 200.0F};
    Pedestrians people(physics, WalkNetwork{link.points, {link}}, {0.0F, -40.0F});
    const b2BodyId player = physics.addDynamicCircle({0.0F, 30.0F}, kPlayerRadius);

    // Every car, parked and traffic, finds its own index. No person does.
    REQUIRE(cars.count() == 5);
    for (std::size_t i = 0; i < cars.count(); ++i) {
        CAPTURE(i);
        CHECK(cars.indexOf(cars.body(i)) == i);
        CHECK_FALSE(people.indexOf(cars.body(i)));
    }

    // Put the people on the sidewalk, and shoot a ray at each of them.
    const auto nothingNear = [](Vec2, float) { return false; };
    const auto noLimit = [](std::span<const Vec2>, std::span<Vec2>) {};
    people.beforeStep(physics, {{0.0F, -20.0F}, kCameraStartDistance}, nothingNear, noLimit, {},
                      kStep);
    physics.step(kStep);
    people.afterStep(physics, {}, kStep);
    REQUIRE(people.activeCount() > 5);
    for (std::size_t i = 0; i < people.count(); ++i) {
        if (!people.active(i)) {
            continue;
        }
        CAPTURE(i);
        // They stand along the line, so a short ray from the south meets
        // nobody else on its way.
        const Vec2 at = people.position(i);
        const std::optional<RayHit> hit = physics.castRay({at.x, at.y - 0.4F}, at);
        REQUIRE(hit);
        CHECK(people.indexOf(hit->body) == i);
        CHECK_FALSE(cars.indexOf(hit->body));
    }

    // Any other body belongs to neither.
    for (const b2BodyId other : {wall, player, b2_nullBodyId}) {
        CHECK_FALSE(cars.indexOf(other));
        CHECK_FALSE(people.indexOf(other));
    }
    // A second physics world numbers its bodies the same way. Its bodies
    // are still not ours, even with the same number.
    PhysicsWorld elsewhere;
    elsewhere.addStaticBox({50.0F, 0.0F}, {0.5F, 5.0F});
    for (int k = 0; k < physics.bodyCount(); ++k) {
        const b2BodyId foreign = elsewhere.addDynamicCircle({0.0F, 0.0F}, 0.3F);
        CHECK_FALSE(cars.indexOf(foreign));
        CHECK_FALSE(people.indexOf(foreign));
    }
}

TEST_CASE("kSolidLookout reaches past the distance where Box2D makes a contact") {
    // Box2D's contact distance is a macro that reads a global, so it is not
    // known while the code compiles. A static_assert cannot check this.
    CHECK(kSolidLookout >= B2_SPECULATIVE_DISTANCE);
}
