#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// The test scene car a few meters from the player's start, and one in the
// open street east of the middle (see makeTestCars()).
constexpr std::size_t kNearCar = 0;
constexpr std::size_t kEastCar = 1;

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// True if some message in `broken` ends with `rule`. Car messages start
// with the car's number, such as "car 3 is inside a solid".
bool reports(const std::vector<std::string>& broken, const std::string& rule) {
    return std::ranges::any_of(
        broken, [&rule](const std::string& message) { return message.ends_with(rule); });
}

// Runs the world for `steps` steps with the same input. Stops early and
// returns the broken rules as soon as any rule breaks.
std::vector<std::string> runClean(World& world, const InputState& input, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(input);
        std::vector<std::string> broken = world.checkInvariants();
        if (!broken.empty()) {
            return broken;
        }
    }
    return {};
}

} // namespace

TEST_CASE("carFasterThanTopSpeed allows top speed and catches more") {
    const Vec2 from{10.0F, 20.0F};
    const float topStep = kCarTopSpeed * kStep;
    CHECK_FALSE(carFasterThanTopSpeed(from, from));
    CHECK_FALSE(carFasterThanTopSpeed(from, {from.x + topStep, from.y}));
    CHECK_FALSE(carFasterThanTopSpeed(from, {from.x, from.y - topStep}));
    const float tooFar = (kCarTopSpeed + kCarSpeedTolerance + 1.0F) * kStep;
    CHECK(carFasterThanTopSpeed(from, {from.x + tooFar, from.y}));
    CHECK(carFasterThanTopSpeed(from, {kNaN, from.y}));
    CHECK(carFasterThanTopSpeed({kNaN, 0.0F}, from));
}

TEST_CASE("the test scene has its parked cars, clear of every solid") {
    const World world;
    const std::vector<ParkedCar> expected = makeTestCars();
    REQUIRE(world.carCount() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        CAPTURE(i);
        CHECK(world.carPosition(i).x == doctest::Approx(expected[i].center.x));
        CHECK(world.carPosition(i).y == doctest::Approx(expected[i].center.y));
        // Box2D gives back a heading from -pi to pi, so pi may come back as
        // -pi. Compare the direction instead.
        CHECK(std::cos(world.carHeading(i)) == doctest::Approx(std::cos(expected[i].heading)));
        CHECK(std::sin(world.carHeading(i)) == doctest::Approx(std::sin(expected[i].heading)));
        CHECK(world.carLook(i) == expected[i].look);
        CHECK(world.previousCarPosition(i).x == world.carPosition(i).x);
        CHECK(world.previousCarHeading(i) == world.carHeading(i));
        CHECK_FALSE(
            world.boxTouchesSolid({world.carPosition(i), kCarHalfSize, world.carHeading(i)}));
    }
    // The first car is close to the start, but the player does not touch it.
    CHECK(distanceBetween(world.carPosition(kNearCar), kTestPlayerStart) < 10.0F);
    CHECK_FALSE(world.touchesCar(world.playerPosition(), kPlayerRadius));
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("parked cars stay put while nothing touches them") {
    World world;
    const std::vector<ParkedCar> parked = makeTestCars();
    CHECK(runClean(world, {}, 2 * kSimHz).empty());
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        CAPTURE(i);
        CHECK(world.carPosition(i).x == doctest::Approx(parked[i].center.x));
        CHECK(world.carPosition(i).y == doctest::Approx(parked[i].center.y));
        CHECK(world.carPosition(i).x == world.previousCarPosition(i).x);
        CHECK(world.carHeading(i) == world.previousCarHeading(i));
    }
}

TEST_CASE("the player walks into a parked car for 3 s and the car barely moves") {
    for (const bool runs : {false, true}) {
        CAPTURE(runs);
        World world;
        const Vec2 start = world.carPosition(kNearCar);
        // Stand 2 m east of the car's side and walk (or run) west into it.
        world.placePlayer({start.x + kCarHalfSize.y + 2.0F, start.y});
        InputState west;
        west.move.x = -1.0F;
        west.run = runs;
        bool touched = false;
        for (int i = 0; i < 3 * kSimHz; ++i) {
            world.update(west);
            touched = touched || world.touchesCar(world.playerPosition(), kPlayerRadius + 0.01F);
            const auto broken = world.checkInvariants();
            CHECK(broken.empty());
            if (!broken.empty()) {
                break; // one failure says enough
            }
        }
        CHECK(touched);
        CHECK(distanceBetween(start, world.carPosition(kNearCar)) < 0.05F);
        // The player stands at the car's side, not in it.
        CHECK(world.playerPosition().x > start.x + kCarHalfSize.y);
    }
}

TEST_CASE("limitApproach stops a circle at a car's side and keeps the slide along it") {
    PhysicsWorld physics;
    Cars cars;
    const std::vector<ParkedCar> one{{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 0}};
    cars.add(physics, one);
    constexpr float kRadius = 0.5F;
    // A circle 5 cm north of the car's left side.
    const Vec2 above{0.0F, kCarHalfSize.y + kRadius + 0.05F};

    // Heading south-east at (3, -6) m/s. In one step it may only close the
    // 5 cm gap: 3 m/s south. The eastward part stays.
    const Vec2 slowed = cars.limitApproach(above, kRadius, {3.0F, -6.0F}, kStep);
    CHECK(slowed.x == doctest::Approx(3.0F));
    CHECK(slowed.y == doctest::Approx(-0.05F / kStep));

    // Slow enough already, or heading away: no change.
    const Vec2 gentle = cars.limitApproach(above, kRadius, {1.0F, -2.0F}, kStep);
    CHECK(gentle.x == 1.0F);
    CHECK(gentle.y == -2.0F);
    const Vec2 away = cars.limitApproach(above, kRadius, {0.0F, 5.0F}, kStep);
    CHECK(away.y == 5.0F);

    // Touching the car: no speed into it at all.
    const Vec2 touching{0.0F, kCarHalfSize.y + kRadius};
    CHECK(cars.limitApproach(touching, kRadius, {2.0F, -6.0F}, kStep).y == doctest::Approx(0.0F));

    // Far away, nothing changes, even at a run.
    const Vec2 far = cars.limitApproach({0.0F, 30.0F}, kRadius, {0.0F, -14.0F}, kStep);
    CHECK(far.y == -14.0F);
    // No time step: nothing to stop.
    CHECK(cars.limitApproach(above, kRadius, {0.0F, -6.0F}, 0.0F).y == -6.0F);
}

TEST_CASE("touchesCar finds a circle at a car, and only there") {
    const World world;
    const Vec2 car = world.carPosition(kNearCar); // its nose points south
    CHECK(world.touchesCar(car, 0.1F));
    // Beside its east side: a 0.5 m circle just touches at 1.4 m.
    CHECK(world.touchesCar({car.x + kCarHalfSize.y + 0.49F, car.y}, 0.5F));
    CHECK_FALSE(world.touchesCar({car.x + kCarHalfSize.y + 0.51F, car.y}, 0.5F));
    // Past its nose.
    CHECK_FALSE(world.touchesCar({car.x, car.y + kCarHalfSize.x + 1.0F}, 0.5F));
    CHECK(world.touchesCar({kNaN, 0.0F}, 0.5F));
}

TEST_CASE("a car teleported into a solid is reported") {
    const std::string rule = "is inside a solid";
    World world;
    world.placeCar(kNearCar, world.buildings()[0].center, 0.0F);
    CHECK(reports(world.checkInvariants(), rule));

    // Box2D lets a car rest a few millimeters into a wall. That is fine.
    // The east face of the test area is at x = kTestAreaHalfSize.
    const float restX = kTestAreaHalfSize - kCarHalfSize.x + 0.01F;
    world.placeCar(kNearCar, {restX, 0.0F}, 0.0F);
    CHECK(world.checkInvariants().empty());
    // Deeper than the tolerance is not.
    world.placeCar(kNearCar, {restX + (2.0F * kSolidOverlapTolerance), 0.0F}, 0.0F);
    CHECK(reports(world.checkInvariants(), rule));
}

TEST_CASE("a car faster than top speed is reported") {
    const std::string rule = "moves faster than top speed";
    World world;
    const Vec2 at = world.carPosition(kEastCar);
    const float heading = world.carHeading(kEastCar); // west, along the street
    // At top speed along the open street: fine.
    world.placeCar(kEastCar, at, heading, {-kCarTopSpeed, 0.0F});
    world.update({});
    CHECK(world.checkInvariants().empty());
    // Far above it: broken.
    world.placeCar(kEastCar, at, heading, {-(kCarTopSpeed + 2.0F * kCarSpeedTolerance), 0.0F});
    world.update({});
    CHECK(reports(world.checkInvariants(), rule));
}

TEST_CASE("a car thrown at a wall stops at it, not in it") {
    // The east wall of the test area is at x = kTestAreaHalfSize. Each throw
    // starts the car closer than one step from the wall, at six different
    // gaps, so the step that reaches the wall ends at a different depth.
    for (const float speed : {1.0F, 2.0F, 3.0F, 5.0F, 8.0F, 15.0F, kCarTopSpeed}) {
        CAPTURE(speed);
        float deepest = -1.0F;
        for (int start = 0; start < 6; ++start) {
            World world;
            const float gap = static_cast<float>(start + 1) * speed * kStep / 6.0F;
            const float x = kTestAreaHalfSize - kCarHalfSize.x - gap - 0.01F;
            world.placeCar(kEastCar, {x, 8.0F}, 0.0F, {speed, 0.0F});
            for (int i = 0; i < kSimHz; ++i) {
                world.update({});
                const float front = world.carPosition(kEastCar).x + kCarHalfSize.x;
                deepest = std::max(deepest, front - kTestAreaHalfSize);
                const auto broken = world.checkInvariants();
                CHECK(broken.empty());
                if (!broken.empty()) {
                    break;
                }
            }
        }
        // The car stops at the wall, never more than a millimeter in.
        CHECK(deepest < 0.001F);
    }
}

TEST_CASE("a shoved parked car slides to a stop on its parking brake, then sleeps") {
    World world;
    const Vec2 at = world.carPosition(kEastCar);
    constexpr float kSpeed = 5.0F;
    world.placeCar(kEastCar, at, world.carHeading(kEastCar), {-kSpeed, 0.0F});
    CHECK(runClean(world, {}, 3 * kSimHz).empty());
    // It slid about speed^2 / (2 * brake) = 1.25 m, and stopped.
    const float slid = distanceBetween(at, world.carPosition(kEastCar));
    CHECK(slid == doctest::Approx(kSpeed * kSpeed / (2.0F * kCarParkingBrake)).epsilon(0.1));
    CHECK(world.carPosition(kEastCar).x == world.previousCarPosition(kEastCar).x);
    CHECK(world.carPosition(kEastCar).y == world.previousCarPosition(kEastCar).y);
}

TEST_CASE("a car that hits the player pushes it, and the invariants allow the push") {
    World world;
    // A car 8 m west of the standing player, thrown east at it at 20 m/s.
    // The player is pushed faster than a run. That is a push, not a bug.
    world.placeCar(kEastCar, {kTestPlayerStart.x - 8.0F, kTestPlayerStart.y}, 0.0F, {20.0F, 0.0F});
    float fastest = 0.0F;
    for (int i = 0; i < 2 * kSimHz; ++i) {
        world.update({});
        const Vec2 moved{world.playerPosition().x - world.previousPlayerPosition().x,
                         world.playerPosition().y - world.previousPlayerPosition().y};
        fastest = std::max(fastest, std::hypot(moved.x, moved.y) / kStep);
        const auto broken = world.checkInvariants();
        CHECK(broken.empty());
        if (!broken.empty()) {
            break;
        }
    }
    CHECK(fastest > kRunSpeed);
}

TEST_CASE("a turned car rests against a building corner without breaking a rule") {
    World world;
    // Block 5 of the test scene spans x -36..-9 and y -32..-13. Turn a car
    // 45 degrees and push it slowly at the block's north-east corner.
    const Vec2 corner{-9.0F, -13.0F};
    const float reach = kCarHalfSize.x + 0.5F;
    world.placeCar(kNearCar, {corner.x + reach, corner.y + reach}, kPi / 4.0F, {-3.0F, -3.0F});
    CHECK(runClean(world, {}, 2 * kSimHz).empty());
}
