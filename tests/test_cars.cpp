#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/traffic/driver.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <numeric>
#include <optional>
#include <span>
#include <string>
#include <utility>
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
    // The traffic pool comes after the parked cars.
    REQUIRE(world.carCount() == expected.size() + kMaxTrafficCars);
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
            world.carTouchesSolid({world.carPosition(i), kCarHalfSize, world.carHeading(i)}));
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
    for (std::size_t i = 0; i < parked.size(); ++i) {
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
        // A person cannot push a car (#237). It moves 0 mm today.
        CHECK(distanceBetween(start, world.carPosition(kNearCar)) < 0.01F);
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

TEST_CASE("a car that sinks into the player is reported") {
    const std::string rule = "a car sinks into the player";
    World world;
    const Vec2 p = kTestPlayerStart;
    world.placePlayer(p);
    // A car facing east, just north of the player. Its south side reaches
    // `depth` meters into the player's circle.
    const auto placeCarInto = [&world, p](float depth) {
        world.placeCar(kEastCar, {p.x, p.y + kPlayerRadius + kCarHalfSize.y - depth}, 0.0F);
    };
    // Box2D lets bodies rest a few millimeters into each other. That is fine.
    placeCarInto(kCarOverlapTolerance / 2.0F);
    CHECK(world.checkInvariants().empty());
    // Deeper than the tolerance is not.
    placeCarInto(2.0F * kCarOverlapTolerance);
    CHECK(reports(world.checkInvariants(), rule));

    // In a car, the player's position is that car's center, deep inside its
    // own box. The rule counts only a player on foot, so nothing is reported.
    const Vec2 near = world.carPosition(kNearCar);
    world.placePlayer({near.x + kCarHalfSize.y + 1.0F, near.y});
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar() == kNearCar);
    CHECK(world.checkInvariants().empty());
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

TEST_CASE("exitSpots stand level with the front seats, just clear of the car") {
    // A car at the origin, facing east. Its left side is north.
    const TurnedBox car{{0.0F, 0.0F}, kCarHalfSize, 0.0F};
    constexpr float kClearance = 0.65F;
    const std::array<Vec2, 2> spots = exitSpots(car, kClearance);
    const float out = kCarHalfSize.y + kClearance + kExitGap;
    CHECK(spots[0].x == doctest::Approx(kFrontSeatForward));
    CHECK(spots[0].y == doctest::Approx(out)); // the driver's side: left
    CHECK(spots[1].x == doctest::Approx(kFrontSeatForward));
    CHECK(spots[1].y == doctest::Approx(-out)); // the other side
    for (const Vec2 spot : spots) {
        CAPTURE(spot.y);
        CHECK_FALSE(circleTouchesBox(spot, kClearance, car));
        CHECK(distanceToBox(spot, car) == doctest::Approx(kClearance + kExitGap));
    }
    // A car facing south has its left side to the east.
    const std::array<Vec2, 2> south = exitSpots({{10.0F, 0.0F}, kCarHalfSize, -kPi / 2.0F}, 0.5F);
    CHECK(south[0].x == doctest::Approx(10.0F + kCarHalfSize.y + 0.5F + kExitGap));
    CHECK(south[0].y == doctest::Approx(-kFrontSeatForward));
}

TEST_CASE("Cars::nearest finds the closest car in range, and the lower index on a tie") {
    PhysicsWorld physics;
    Cars cars;
    // Two cars facing east, side by side, 6 m apart (north and south).
    const std::vector<ParkedCar> parked{
        ParkedCar{.center = {0.0F, 3.0F}, .heading = 0.0F, .look = 1},
        ParkedCar{.center = {0.0F, -3.0F}, .heading = 0.0F, .look = 2},
    };
    cars.add(physics, parked);
    // Halfway between them, each box is 3 - 0.9 = 2.1 m away.
    CHECK_FALSE(cars.nearest({0.0F, 0.0F}, 2.0F).has_value());
    CHECK(cars.nearest({0.0F, 0.0F}, 2.1F) == 0U); // a tie: the lower index
    CHECK(cars.nearest({0.0F, -0.1F}, 2.1F) == 1U);
    CHECK(cars.nearest({0.0F, 3.0F}, 0.0F) == 0U); // inside the box: 0 m away
    CHECK(cars.nearest({50.0F, 0.0F}, kEnterRange) == std::nullopt);
    CHECK(cars.nearest({kNaN, 0.0F}, kEnterRange) == std::nullopt);
}

TEST_CASE("a car at top speed that hits the standing player leaves every rule clean") {
    // The player cannot drive into themselves, so the test throws a car at
    // them, as fast as a car can go. The push allowance must cover the hit.
    World world;
    world.placeCar(kEastCar, {kTestPlayerStart.x - 8.0F, kTestPlayerStart.y}, 0.0F,
                   {kCarTopSpeed, 0.0F});
    CHECK(runClean(world, {}, 2 * kSimHz).empty());
    // The car really hit the player and threw them east.
    CHECK(world.playerPosition().x > kTestPlayerStart.x + 5.0F);
}

TEST_CASE("a car at top speed that pins the player against a wall leaves every rule clean") {
    // The player stands against block 5's east face (x = -9). A car comes
    // from the east at top speed and squeezes the player against the wall.
    // Each run hits the player at a different point of the car's nose, so
    // the player is squeezed out a different way.
    for (const float offset : {0.0F, 0.4F, 0.8F, 1.2F}) {
        CAPTURE(offset);
        World world;
        constexpr float kY = -22.0F;
        world.placePlayer({-9.0F + kPlayerRadius + 0.05F, kY});
        world.placeCar(kEastCar, {5.0F, kY + offset}, kPi, {-kCarTopSpeed, 0.0F});
        float nearestNose = std::numeric_limits<float>::infinity();
        bool clean = true;
        for (int i = 0; i < 2 * kSimHz && clean; ++i) {
            world.update({});
            nearestNose = std::min(nearestNose, world.carPosition(kEastCar).x - kCarHalfSize.x);
            const std::vector<std::string> broken = world.checkInvariants();
            const std::string first = broken.empty() ? std::string() : broken.front();
            CAPTURE(first);
            CHECK(broken.empty());
            clean = broken.empty();
        }
        // The car really reached the player at the wall. Each step also
        // checked that the car did not sink into the player.
        CHECK(nearestNose < -9.0F + (2.0F * kPlayerRadius));
    }
}

TEST_CASE("Cars::standingNear gives the boxes of the cars that stand still close by") {
    PhysicsWorld physics;
    Cars cars;
    cars.add(physics,
             std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.5F, .look = 1},
                         ParkedCar{.center = {10.0F, 0.0F}, .heading = 0.0F, .look = 2},
                         ParkedCar{.center = {200.0F, -50.0F}, .heading = 2.0F, .look = 3}});
    cars.addTrafficPool(physics, 2, {5.0F, 0.0F}); // inactive, so not there
    CHECK(cars.standingNear(physics, {}, 10.0F).size() == 2);
    CHECK(cars.standingNear(physics, {}, 9.9F).size() == 1);
    CHECK(cars.standingNear(physics, {kNaN, 0.0F}, 10.0F).empty());
    // One that drives is not standing. One that creeps still is.
    cars.place(physics, 1, {10.0F, 0.0F}, 0.0F, {kCarStopSpeed / 2.0F, 0.0F});
    CHECK(cars.standingNear(physics, {}, 10.0F).size() == 2);
    cars.place(physics, 1, {10.0F, 0.0F}, 0.0F, {2.0F * kCarStopSpeed, 0.0F});
    const std::vector<TurnedBox> boxes = cars.standingNear(physics, {}, 10.0F);
    REQUIRE(boxes.size() == 1);
    CHECK(boxes[0].center.x == 0.0F);
    CHECK(boxes[0].heading == doctest::Approx(0.5F));
}

TEST_CASE("Cars::overlapDepth measures how deep any circle reaches into a car") {
    PhysicsWorld physics;
    Cars cars;
    // One car at the origin, facing east: its box runs from x = -2.2 to 2.2
    // and from y = -0.9 to 0.9.
    cars.add(physics, std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1}});
    constexpr float kRadius = 0.3F; // a pedestrian, not only the player
    // Clear of the car, or just touching it: 0.
    CHECK(cars.overlapDepth({0.0F, 2.0F}, kRadius) == 0.0F);
    CHECK(cars.overlapDepth({0.0F, kCarHalfSize.y + kRadius}, kRadius) == doctest::Approx(0.0F));
    // 10 cm into the side, and 10 cm into the nose.
    CHECK(cars.overlapDepth({0.0F, kCarHalfSize.y + kRadius - 0.1F}, kRadius) ==
          doctest::Approx(0.1F));
    CHECK(cars.overlapDepth({kCarHalfSize.x + kRadius - 0.1F, 0.0F}, kRadius) ==
          doctest::Approx(0.1F));
    // A center 0.2 m inside the side reaches in by its radius and 0.2 m more.
    CHECK(cars.overlapDepth({0.0F, kCarHalfSize.y - 0.2F}, kRadius) ==
          doctest::Approx(kRadius + 0.2F));
    // A broken circle is never clear.
    CHECK(std::isnan(cars.overlapDepth({kNaN, 0.0F}, kRadius)));
    CHECK(std::isnan(cars.overlapDepth({0.0F, 0.0F}, kNaN)));
}

TEST_CASE("Cars::overlapDepths gives overlapDepth for each circle, in one pass") {
    PhysicsWorld physics;
    Cars cars;
    cars.add(physics,
             std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1},
                         ParkedCar{.center = {3.0F, 1.0F}, .heading = 0.7F, .look = 2},
                         ParkedCar{.center = {200.0F, -50.0F}, .heading = 2.0F, .look = 3}});
    // Inactive traffic cars wait right on the first car. They touch nobody.
    cars.addTrafficPool(physics, 2, {0.0F, 0.0F});
    constexpr float kRadius = 0.3F;
    // Clear, touching, a little in, deep in, between two cars, near the far
    // car, far from all of them, and broken.
    const std::vector<Vec2> centers{{0.0F, 2.0F},
                                    {0.0F, kCarHalfSize.y + kRadius},
                                    {kCarHalfSize.x + kRadius - 0.1F, 0.0F},
                                    {0.0F, kCarHalfSize.y - 0.2F},
                                    {1.9F, 0.9F},
                                    {201.0F, -50.0F},
                                    {-500.0F, 500.0F},
                                    {kNaN, 0.0F}};
    const std::vector<float> depths = cars.overlapDepths(centers, kRadius);
    REQUIRE(depths.size() == centers.size());
    for (std::size_t k = 0; k < centers.size(); ++k) {
        CAPTURE(k);
        const float one = cars.overlapDepth(centers[k], kRadius);
        if (std::isnan(one)) {
            CHECK(std::isnan(depths[k]));
        } else {
            // The same math on the same numbers gives the same bits.
            CHECK(depths[k] == one);
        }
    }
    CHECK(depths[3] == doctest::Approx(kRadius + 0.2F));
    CHECK(depths[4] > 0.0F); // the second car, turned, reaches this spot
    CHECK(depths[6] == 0.0F);
    // A broken radius breaks every entry. No circles give no entries.
    const std::vector<float> broken = cars.overlapDepths(centers, kNaN);
    CHECK(std::ranges::all_of(broken, [](float d) { return std::isnan(d); }));
    CHECK(cars.overlapDepths({}, kRadius).empty());
}

namespace {

// What the person has at their back when the car hits them.
enum class Backstop { Wall, ParkedCar };

// What happened when a car drove into a pinned person.
struct PinnedHit {
    float deepest = 0.0F; // the deepest any car got into the person, in meters
    bool reached = false; // the driven car came within 1 cm of the person
};

// A person stands with their back to a wall or to the side of a parked car.
// A car drives at them with the gas held to the floor for 2 s. It starts at
// top speed, its nose 0.3 m from the person, so it hits at 30 m/s. `side`
// moves the car sideways, so its nose hits the person at another point.
PinnedHit driveIntoPinnedPerson(Backstop backstop, float side) {
    PhysicsWorld physics;
    // The backstop's east face is at x = 0, and the person touches it.
    if (backstop == Backstop::Wall) {
        physics.addStaticBox({-1.0F, 0.0F}, {1.0F, 10.0F});
    }
    const b2BodyId person =
        physics.addDynamicCircle({kPlayerRadius, 0.0F}, kPlayerRadius, kPlayerDensity);
    REQUIRE(physics.setSafetyFactor(person, kPlayerSafetyFactor));
    // The driven car faces west, toward the person. It is car 0.
    const Vec2 start{(2.0F * kPlayerRadius) + 0.3F + kCarHalfSize.x, side};
    std::vector<ParkedCar> parked{ParkedCar{.center = start, .heading = kPi, .look = 1}};
    if (backstop == Backstop::ParkedCar) {
        // A car facing north, 1 cm west of the person.
        parked.push_back(
            ParkedCar{.center = {-kCarHalfSize.y - 0.01F, 0.0F}, .heading = kPi / 2.0F, .look = 2});
    }
    Cars cars;
    cars.add(physics, parked);
    cars.place(physics, 0, start, kPi, {-kCarTopSpeed, 0.0F});
    const std::array gas{Cars::Driver{.car = 0, .input = DriveInput{.throttle = 1.0F}}};
    PinnedHit hit;
    for (int i = 0; i < 2 * kSimHz; ++i) {
        physics.setVelocity(person, {}); // the person tries to stand still
        cars.beforeStep(physics, kStep, gas);
        physics.step(kStep);
        cars.afterStep(physics);
        const Vec2 at = physics.position(person);
        hit.deepest = std::max(hit.deepest, cars.overlapDepth(at, kPlayerRadius));
        const TurnedBox driven{cars.position(0), kCarHalfSize, cars.heading(0)};
        hit.reached = hit.reached || circleTouchesBox(at, kPlayerRadius + 0.01F, driven);
    }
    return hit;
}

} // namespace

TEST_CASE("a car with the gas held on stops at a pinned person, even at top speed") {
    // Every car is a Box2D bullet, so it stops at the person's side. Without
    // that, the car sank up to 34 cm into a person against a wall.
    for (const Backstop backstop : {Backstop::Wall, Backstop::ParkedCar}) {
        for (const float side : {0.0F, 0.4F, 0.8F, 1.2F}) {
            CAPTURE(backstop == Backstop::Wall);
            CAPTURE(side);
            const PinnedHit hit = driveIntoPinnedPerson(backstop, side);
            CHECK(hit.reached);
            CHECK(hit.deepest <= kCarOverlapTolerance);
        }
    }
}

namespace {

// The time of one physics step, in microseconds.
struct StepTimes {
    double median = 0.0;
    double mean = 0.0;
};

// Times the physics step with 3000 parked cars and `moving` cars that drive
// past them at 25 m/s. `bullets` makes every car a bullet, as Cars::add()
// does. Each moving car passes 5 cm from a row of parked cars. That is
// inside the margin Box2D keeps around each body. So Box2D finds the parked
// cars in each bullet's swept box. It then skips them, because they are
// bullets too. No person is near, so this does not time a sweep against a
// person. Pedestrians (#194) are not bullets, so that cost is still to
// measure.
StepTimes timeCarSteps(int moving, bool bullets) {
    constexpr int kRows = 30;
    constexpr int kPerRow = 100;
    constexpr float kRowGap = 8.0F; // meters between rows of parked cars
    constexpr float kCarGap = 5.0F; // meters between parked cars in a row
    constexpr float kLane = 1.85F;  // a moving car's center, north of a row
    constexpr float kSpeed = 25.0F; // meters per second
    constexpr int kWarmUp = 10;
    constexpr int kTimed = 300;
    PhysicsWorld physics;
    const auto addCar = [&physics, bullets](Vec2 at, bool awake) {
        const b2BodyId car = physics.addCarBody(at, 0.0F, kCarHalfSize, kCarDensity, awake);
        REQUIRE(physics.setSafetyFactor(car, kCarSafetyFactor));
        REQUIRE(physics.setBullet(car, bullets));
        return car;
    };
    for (int row = 0; row < kRows; ++row) {
        for (int i = 0; i < kPerRow; ++i) {
            addCar({static_cast<float>(i) * kCarGap, static_cast<float>(row) * kRowGap}, false);
        }
    }
    std::vector<b2BodyId> movers;
    for (int k = 0; k < moving; ++k) {
        const float x = 10.0F + (static_cast<float>(k / kRows) * 250.0F);
        const float y = (static_cast<float>(k % kRows) * kRowGap) + kLane;
        movers.push_back(addCar({x, y}, true));
    }
    std::vector<double> times;
    for (int i = 0; i < kWarmUp + kTimed; ++i) {
        for (const b2BodyId mover : movers) {
            physics.setVelocity(mover, {kSpeed, 0.0F});
        }
        const auto start = std::chrono::steady_clock::now();
        physics.step(kStep);
        const auto end = std::chrono::steady_clock::now();
        if (i >= kWarmUp) {
            times.push_back(std::chrono::duration<double, std::micro>(end - start).count());
        }
    }
    StepTimes result;
    result.mean = std::accumulate(times.begin(), times.end(), 0.0) / static_cast<double>(kTimed);
    std::ranges::sort(times);
    result.median = times[times.size() / 2];
    return result;
}

} // namespace

TEST_CASE("time car physics steps with and without bullets" * doctest::skip()) {
    // Run it in a release build: haganav_tests --no-skip -tc="time car physics*"
    for (const int moving : {1, 41}) {
        const StepTimes plain = timeCarSteps(moving, false);
        const StepTimes bullet = timeCarSteps(moving, true);
        MESSAGE(moving << " moving cars and 3000 parked, per step: plain " << plain.median
                       << " us (mean " << plain.mean << "), bullets " << bullet.median
                       << " us (mean " << bullet.mean << ")");
    }
    // The new invariant asks every car how deep it reaches into the player.
    PhysicsWorld physics;
    Cars cars;
    std::vector<ParkedCar> parked;
    for (int i = 0; i < 3000; ++i) {
        parked.push_back(ParkedCar{
            .center = {static_cast<float>(i % 100) * 5.0F, static_cast<float>(i / 100) * 8.0F},
            .heading = 0.0F,
            .look = 0});
    }
    cars.add(physics, parked);
    constexpr int kCalls = 1000;
    float sum = 0.0F;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < kCalls; ++i) {
        sum += cars.overlapDepth({static_cast<float>(i % 500), 2.5F}, kPlayerRadius);
    }
    const auto end = std::chrono::steady_clock::now();
    MESSAGE("overlapDepth with 3000 cars: "
            << std::chrono::duration<double, std::micro>(end - start).count() / kCalls
            << " us per call (sum " << sum << ")");
}

// --- The traffic pool --------------------------------------------------------

namespace {

// Two parked cars facing east, 20 m apart, and then a pool of traffic cars
// that wait at kRestSpot.
constexpr Vec2 kRestSpot{-100.0F, -100.0F};
constexpr std::size_t kParked = 2;

void addTwoParkedAndPool(PhysicsWorld& physics, Cars& cars, std::size_t poolSize) {
    cars.add(physics, std::vector{
                          ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1},
                          ParkedCar{.center = {0.0F, 20.0F}, .heading = 0.0F, .look = 2},
                      });
    cars.addTrafficPool(physics, poolSize, kRestSpot);
}

// One physics step with the cars, as World does it.
void stepCars(PhysicsWorld& physics, Cars& cars, std::span<const Cars::Driver> drivers) {
    cars.beforeStep(physics, kStep, drivers);
    physics.step(kStep);
    cars.afterStep(physics);
}

} // namespace

TEST_CASE("the traffic pool adds 40 bodies and 40 shapes, all turned off") {
    PhysicsWorld physics;
    Cars cars;
    cars.add(physics, std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1}});
    const int bodies = physics.bodyCount();
    const int shapes = physics.shapeCount();
    cars.addTrafficPool(physics, kMaxTrafficCars, kRestSpot);
    CHECK(kMaxTrafficCars == 40);
    CHECK(physics.bodyCount() == bodies + 40);
    CHECK(physics.shapeCount() == shapes + 40);
    REQUIRE(cars.count() == 1 + kMaxTrafficCars);
    REQUIRE(cars.trafficCars().size() == kMaxTrafficCars);
    // The parked car comes first, and it is on.
    CHECK(cars.active(0));
    CHECK_FALSE(cars.isTraffic(0));
    CHECK(physics.enabled(cars.body(0)));
    for (std::size_t i = 1; i < cars.count(); ++i) {
        CAPTURE(i);
        CHECK(cars.isTraffic(i));
        CHECK(cars.trafficCars()[i - 1] == i);
        CHECK_FALSE(cars.active(i));
        CHECK_FALSE(physics.enabled(cars.body(i)));
        CHECK(physics.shapesOn(cars.body(i)) == 1);
        CHECK(physics.bullet(cars.body(i))); // the same sweep as every car
        CHECK(cars.position(i).x == doctest::Approx(kRestSpot.x));
        CHECK(cars.position(i).y == doctest::Approx(kRestSpot.y));
        CHECK_FALSE(cars.bodyProblem(physics, i).has_value());
    }
    // Forty bodies on one spot, but they are off, so none of them moves.
    for (int i = 0; i < kSimHz; ++i) {
        stepCars(physics, cars, {});
    }
    CHECK(physics.movedBodies().empty());
    CHECK(cars.position(1).x == doctest::Approx(kRestSpot.x));
}

TEST_CASE("an inactive car is never touched, found or in the way, and an active one is") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    const std::size_t traffic = kParked;
    constexpr Vec2 kSpot{30.0F, 0.0F};
    // A circle next to the car's west end, heading east into it.
    constexpr Vec2 kNextTo{kSpot.x - kCarHalfSize.x - 0.5F, 0.0F};
    constexpr Vec2 kEast{5.0F, 0.0F};
    std::vector<MovingBody> pushers;

    const auto invisible = [&](Vec2 at) {
        CHECK_FALSE(cars.touches(at, 0.5F));
        CHECK(cars.overlapDepth(at, 0.5F) == 0.0F);
        CHECK_FALSE(cars.nearest(at, kEnterRange).has_value());
        const Vec2 limited =
            cars.limitApproach({at.x - kCarHalfSize.x - 0.5F, at.y}, 0.45F, kEast, kStep);
        CHECK(limited.x == kEast.x);
        pushers.clear();
        cars.addPushers(physics, pushers);
        CHECK(pushers.empty());
    };
    SUBCASE("at the rest spot") {
        invisible(kRestSpot);
    }
    SUBCASE("activated, then deactivated") {
        cars.activate(physics, traffic, kSpot, 0.0F, 7);
        CHECK(cars.active(traffic));
        CHECK(physics.enabled(cars.body(traffic)));
        CHECK(physics.bullet(cars.body(traffic)));
        CHECK(cars.look(traffic) == 7U);
        CHECK(cars.position(traffic).x == kSpot.x);
        CHECK(cars.previousPosition(traffic).x == kSpot.x);
        CHECK(cars.speed(physics, traffic) == 0.0F);
        CHECK(cars.moved(traffic));
        CHECK_FALSE(cars.bodyProblem(physics, traffic).has_value());

        CHECK(cars.touches(kSpot, 0.5F));
        CHECK(cars.overlapDepth(kSpot, 0.5F) > 0.0F);
        CHECK(cars.nearest(kSpot, kEnterRange) == traffic);
        // An AI drives an active traffic car, so it is not free to take.
        CHECK_FALSE(cars.nearest(kSpot, kEnterRange, Cars::Find::NoAiDriver).has_value());
        CHECK(cars.nearest({0.0F, 0.0F}, kEnterRange, Cars::Find::NoAiDriver) == 0U);
        // A circle 0.05 m from the car's end may only close that gap.
        const Vec2 limited = cars.limitApproach(kNextTo, 0.45F, kEast, kStep);
        CHECK(limited.x == doctest::Approx(0.05F / kStep));
        pushers.clear();
        cars.addPushers(physics, pushers);
        CHECK(pushers.size() == 1); // turned on, it is awake

        cars.deactivate(physics, traffic);
        CHECK_FALSE(cars.active(traffic));
        CHECK_FALSE(physics.enabled(cars.body(traffic)));
        CHECK_FALSE(cars.bodyProblem(physics, traffic).has_value());
        invisible(kSpot);
        // Box2D does not move it, and it stays out of the awake list.
        stepCars(physics, cars, {});
        pushers.clear();
        cars.addPushers(physics, pushers);
        CHECK(pushers.empty());
    }
}

TEST_CASE("activate() and deactivate() do nothing to a parked car") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    cars.activate(physics, 0, {50.0F, 50.0F}, 1.0F, 9);
    CHECK(cars.position(0).x == 0.0F);
    CHECK(cars.look(0) == 1U);
    cars.deactivate(physics, 0);
    CHECK(cars.active(0));
    CHECK(physics.enabled(cars.body(0)));
}

TEST_CASE("the police pool comes after the traffic pool, and every car has one role") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 3);
    CHECK(kMaxPoliceCars == 16);
    cars.addPolicePool(physics, kMaxPoliceCars, kRestSpot);
    constexpr std::size_t kFirstPolice = kParked + 3;
    REQUIRE(cars.count() == kFirstPolice + kMaxPoliceCars);
    CHECK(cars.parkedCount() == kParked);
    CHECK(cars.trafficCars().size() == 3); // the police cars are not in this list
    REQUIRE(cars.policeCars().size() == kMaxPoliceCars);
    for (std::size_t i = 0; i < cars.count(); ++i) {
        CAPTURE(i);
        CHECK(cars.isParked(i) == (i < kParked));
        CHECK(cars.isTraffic(i) == (i >= kParked && i < kFirstPolice));
        CHECK(cars.isPolice(i) == (i >= kFirstPolice));
        CHECK(cars.active(i) == (i < kParked));
        CHECK(physics.enabled(cars.body(i)) == (i < kParked));
        CHECK(physics.bullet(cars.body(i))); // the same sweep as every car
        if (i >= kFirstPolice) {
            CHECK(cars.policeCars()[i - kFirstPolice] == i);
        }
    }
}

TEST_CASE("activate() works for a police car, but it is never free to take") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    cars.addPolicePool(physics, 2, kRestSpot);
    const std::size_t police = cars.policeCars().front();
    constexpr Vec2 kSpot{30.0F, 0.0F};
    REQUIRE(cars.activate(physics, police, kSpot, 0.0F, 7));
    CHECK(cars.active(police));
    CHECK(physics.enabled(cars.body(police)));
    CHECK(cars.nearest(kSpot, kEnterRange) == police);
    // It has no driver here, and still the player may not have it.
    CHECK_FALSE(cars.nearest(kSpot, kEnterRange, Cars::Find::NoAiDriver).has_value());
    CHECK(cars.nearest(kSpot, 100.0F, Cars::Find::NoAiDriver) == 0U);
    // An active police car is not a parked car.
    CHECK(cars.parkedCount() == kParked);

    cars.deactivate(physics, police);
    CHECK_FALSE(cars.active(police));
    CHECK_FALSE(physics.enabled(cars.body(police)));
    CHECK_FALSE(cars.nearest(kSpot, kEnterRange).has_value());
}

TEST_CASE("bodyProblem reports an inactive car with its body on, and an active car with it off") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    const std::size_t traffic = kParked;
    physics.setEnabled(cars.body(traffic), true);
    CHECK(cars.bodyProblem(physics, traffic) == "is inactive, but its body is turned on");
    physics.setEnabled(cars.body(0), false);
    CHECK(cars.bodyProblem(physics, 0) == "is active, but its body is turned off");
    CHECK_FALSE(cars.bodyProblem(physics, 1).has_value());
}

TEST_CASE("two drivers in one step: each car follows its own input") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    const std::size_t traffic = kParked;
    cars.activate(physics, traffic, {0.0F, 40.0F}, 0.0F, 3);
    // Car 0 (the player's, say) has the gas. The traffic car has the brake,
    // which drives a stopped car backward. Car 1 has no driver.
    const std::array drivers{
        Cars::Driver{.car = 0, .input = DriveInput{.throttle = 1.0F}},
        Cars::Driver{.car = traffic, .input = DriveInput{.brake = 1.0F}},
        // A second entry for car 0 is skipped: the first one wins.
        Cars::Driver{.car = 0, .input = DriveInput{.brake = 1.0F}},
        // A bad index is skipped too.
        Cars::Driver{.car = 99, .input = DriveInput{.throttle = 1.0F}},
    };
    for (int i = 0; i < kSimHz; ++i) {
        stepCars(physics, cars, drivers);
    }
    CHECK(cars.position(0).x > 5.0F);        // forward, to the east
    CHECK(cars.position(traffic).x < -0.5F); // backward, to the west
    CHECK(cars.position(1).x == 0.0F);       // nobody drives it

    // The same gas for car 0 alone gives the very same drive: a second
    // driver does not change how the first car moves.
    PhysicsWorld alonePhysics;
    Cars alone;
    addTwoParkedAndPool(alonePhysics, alone, 1);
    alone.activate(alonePhysics, traffic, {0.0F, 40.0F}, 0.0F, 3);
    const std::array gas{Cars::Driver{.car = 0, .input = DriveInput{.throttle = 1.0F}}};
    for (int i = 0; i < kSimHz; ++i) {
        stepCars(alonePhysics, alone, gas);
    }
    CHECK(alone.position(0).x == cars.position(0).x);
    CHECK(alone.position(0).y == cars.position(0).y);
}

TEST_CASE("a driver for an inactive car is skipped") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    const std::size_t traffic = kParked;
    const std::array gas{Cars::Driver{.car = traffic, .input = DriveInput{.throttle = 1.0F}}};
    for (int i = 0; i < kSimHz; ++i) {
        stepCars(physics, cars, gas);
    }
    CHECK(cars.position(traffic).x == doctest::Approx(kRestSpot.x));
    CHECK(cars.speed(physics, traffic) == 0.0F);
    CHECK_FALSE(physics.enabled(cars.body(traffic)));
}

TEST_CASE("activate() says no to a place or heading that is not finite, and the car stays off") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    const std::size_t traffic = kParked;
    constexpr float kInfinity = std::numeric_limits<float>::infinity();
    CHECK_FALSE(cars.activate(physics, traffic, {kNaN, 0.0F}, 0.0F, 7));
    CHECK_FALSE(cars.activate(physics, traffic, {0.0F, kInfinity}, 0.0F, 7));
    CHECK_FALSE(cars.activate(physics, traffic, {30.0F, 0.0F}, kNaN, 7));
    // Box2D cannot put a body there. So the car stays off, at its rest spot,
    // instead of turning on there.
    CHECK_FALSE(cars.active(traffic));
    CHECK_FALSE(physics.enabled(cars.body(traffic)));
    CHECK(cars.position(traffic).x == doctest::Approx(kRestSpot.x));
    CHECK_FALSE(cars.bodyProblem(physics, traffic).has_value());
    // A parked car is always on, so it says no to that too.
    CHECK_FALSE(cars.activate(physics, 0, {50.0F, 50.0F}, 1.0F, 9));
    // A good place works.
    CHECK(cars.activate(physics, traffic, {30.0F, 0.0F}, 0.0F, 7));
    CHECK(cars.active(traffic));
}

TEST_CASE("touchesBox finds a turned box that touches an active car, and a broken box") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    // Car 0 stands at the origin, facing east. A box of the same size,
    // turned north, just past its east end, touches nothing.
    const float clear = kCarHalfSize.x + kCarHalfSize.y + 0.01F;
    CHECK_FALSE(cars.touchesBox({{clear, 0.0F}, kCarHalfSize, kPi / 2.0F}));
    CHECK(cars.touchesBox({{clear - 0.02F, 0.0F}, kCarHalfSize, kPi / 2.0F}));
    // Turned 45 degrees, the box reaches farther, so it touches from
    // farther away.
    CHECK(cars.touchesBox({{clear, 0.0F}, kCarHalfSize, kPi / 4.0F}));
    // An inactive car is out of the world.
    CHECK_FALSE(cars.touchesBox({kRestSpot, kCarHalfSize, 0.0F}));
    // A box with a value that is not a number is never called free.
    CHECK(cars.touchesBox({{kNaN, 0.0F}, kCarHalfSize, 0.0F}));
    CHECK(cars.touchesBox({{500.0F, 0.0F}, kCarHalfSize, kNaN}));
}

TEST_CASE("limitApproach stops a circle wedged between two cars") {
    // Car 0 faces east at the origin. Car 2, turned 45 degrees, stands
    // north-east of it, so their sides make a wedge that opens to the west.
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    const std::size_t turned = kParked;
    constexpr Vec2 kTurnedAt{3.5F, 3.2F};
    REQUIRE(cars.activate(physics, turned, kTurnedAt, kPi / 4.0F, 3));
    constexpr float kRadius = 0.45F;
    // In the wedge: just touching car 0's north side, and 1 cm from car 2.
    const Vec2 center{1.58F, kCarHalfSize.y + kRadius};
    REQUIRE(cars.overlapDepth(center, kRadius) <= 0.001F);
    // Whatever way the circle runs, it may not head into either car faster
    // than it can close the gap to that car in one step.
    const std::array<TurnedBox, 2> boxes{TurnedBox{{0.0F, 0.0F}, kCarHalfSize, 0.0F},
                                         TurnedBox{kTurnedAt, kCarHalfSize, kPi / 4.0F}};
    for (int k = 0; k < 16; ++k) {
        const float angle = static_cast<float>(k) * kPi / 8.0F;
        const Vec2 wanted{7.0F * std::cos(angle), 7.0F * std::sin(angle)};
        const Vec2 limited = cars.limitApproach(center, kRadius, wanted, kStep);
        CAPTURE(k);
        for (const TurnedBox& box : boxes) {
            const Vec2 nearest = nearestOnBox(center, box);
            const Vec2 away{center.x - nearest.x, center.y - nearest.y};
            const float distance = std::hypot(away.x, away.y);
            const float inward = -((limited.x * away.x) + (limited.y * away.y)) / distance;
            CHECK(inward <= (std::max(distance - kRadius, 0.0F) / kStep) + 0.01F);
        }
    }
}

namespace {

// Cars::limitApproaches() for people of one size, with no solids. It slows
// velocities[k], for the person at centers[k], in place.
void limitAll(const Cars& cars, std::span<const Vec2> centers, float radius,
              std::span<Vec2> velocities) {
    std::vector<Cars::Person> people;
    for (std::size_t k = 0; k < centers.size(); ++k) {
        people.push_back({.center = centers[k], .radius = radius, .velocity = velocities[k]});
    }
    cars.limitApproaches(people, kStep);
    for (std::size_t k = 0; k < centers.size(); ++k) {
        velocities[k] = people[k].velocity;
    }
}

} // namespace

TEST_CASE("limitApproaches gives limitApproach for each person, in one pass") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    // Beside car 0, beside car 1, far from both, one that is not a number,
    // and one beside car 0 with a wall next to it. The first two are 5 cm
    // and 2 cm from a car. Each has their own size.
    const std::array<NearSolid, 1> wall{NearSolid{.out = {0.578F, -0.816F}, .gap = 0.0F}};
    const std::vector<Cars::Person> wanted{
        {.center = {-kCarHalfSize.x - 0.35F, 0.0F}, .radius = 0.3F, .velocity = {6.0F, 0.0F}},
        {.center = {0.0F, 20.0F + kCarHalfSize.y + 0.32F},
         .radius = 0.3F,
         .velocity = {1.0F, -5.0F}},
        {.center = {200.0F, 200.0F}, .radius = 0.45F, .velocity = {-3.0F, 2.0F}},
        {.center = {kNaN, 0.0F}, .radius = 0.3F, .velocity = {4.0F, 0.0F}},
        {.center = {1.0F, kCarHalfSize.y + 0.45F + 0.04F},
         .radius = 0.45F,
         .velocity = {-10.0F, 0.0F},
         .solids = wall},
    };
    std::vector<Cars::Person> people = wanted;
    cars.limitApproaches(people, kStep);
    for (std::size_t k = 0; k < people.size(); ++k) {
        CAPTURE(k);
        // The same arithmetic, so the same bits.
        const Cars::Person& p = wanted[k];
        const Vec2 one = cars.limitApproach(p.center, p.radius, p.velocity, kStep, p.solids);
        CHECK(people[k].velocity.x == one.x);
        CHECK(people[k].velocity.y == one.y);
    }
    // The first two and the last were slowed. The other two kept their
    // velocity.
    CHECK(people[0].velocity.x < wanted[0].velocity.x);
    CHECK(people[1].velocity.y > wanted[1].velocity.y);
    CHECK(people[2].velocity.x == wanted[2].velocity.x);
    CHECK(people[3].velocity.x == wanted[3].velocity.x);
    CHECK(people[4].velocity.x > wanted[4].velocity.x);
}

TEST_CASE("limitApproaches stops a circle at the back of one that leans on a car") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    constexpr float kRadius = 0.3F;
    constexpr float kTouching = 2.0F * kRadius; // from center to center
    // A line of circles east of car 0, all heading west, into the car. The
    // gaps between them, from the car back: 0, 5 mm, 4 cm, 5 mm, 4 cm and
    // 8 cm. Each moves 10 cm in one step at 6 m/s, but only 1.7 cm at 1 m/s.
    std::vector<Vec2> centers{{kCarHalfSize.x + kRadius, 0.0F}};
    for (const float gap : {0.005F, 0.04F, 0.005F, 0.04F, 0.08F}) {
        centers.push_back({centers.back().x + kTouching + gap, 0.0F});
    }
    // The first also heads north, along the car's end. The fifth is slow.
    std::vector<Vec2> velocities{{-6.0F, 3.0F}, {-6.0F, 0.0F}, {-6.0F, 0.0F},
                                 {-6.0F, 0.0F}, {-1.0F, 0.0F}, {-6.0F, 0.0F}};
    limitAll(cars, centers, kRadius, velocities);

    // The first may not go into the car, but it may slide along it.
    CHECK(velocities[0].x == doctest::Approx(0.0F));
    CHECK(velocities[0].y == doctest::Approx(3.0F));
    // The first leans on the car, so the second may only close its 5 mm.
    CHECK(velocities[1].x == doctest::Approx(-0.005F / kStep));
    // The second leans on the first, so it stops the third the same way.
    CHECK(velocities[2].x == doctest::Approx(-0.04F / kStep));
    // The third can reach the second in this step, so it leans too. Then
    // the fourth may only close its 5 mm to the third.
    CHECK(velocities[3].x == doctest::Approx(-0.005F / kStep));
    // The slow fifth cannot reach the fourth in this step. The sixth can
    // push it on by 2 cm, and that is not enough either. So the fifth needs
    // no cut, and it does not lean. Then nothing stops the sixth.
    CHECK(velocities[4].x == -1.0F);
    CHECK(velocities[5].x == -6.0F);

    // With the sixth 5 mm behind the fifth, it can push the fifth on by
    // 9.5 cm, into the fourth. So the fifth leans after all, and the sixth
    // may only close its 5 mm. The fifth's own move is still allowed.
    centers[5].x = centers[4].x + kTouching + 0.005F;
    std::vector<Vec2> closer{{-6.0F, 3.0F}, {-6.0F, 0.0F}, {-6.0F, 0.0F},
                             {-6.0F, 0.0F}, {-1.0F, 0.0F}, {-6.0F, 0.0F}};
    limitAll(cars, centers, kRadius, closer);
    CHECK(closer[4].x == -1.0F);
    CHECK(closer[5].x == doctest::Approx(-0.005F / kStep));

    // With no car, nobody leans, and nobody is slowed.
    const Cars none;
    std::vector<Vec2> unlimited(centers.size(), Vec2{-6.0F, 0.0F});
    limitAll(none, centers, kRadius, unlimited);
    for (const Vec2 v : unlimited) {
        CHECK(v.x == -6.0F);
    }

    // A circle that is not a number keeps its velocity, and it changes
    // nothing for the others.
    const std::vector<Vec2> withBroken{centers[0], {kNaN, kNaN}, centers[1]};
    std::vector<Vec2> moves(withBroken.size(), Vec2{-6.0F, 0.0F});
    limitAll(cars, withBroken, kRadius, moves);
    CHECK(moves[0].x == doctest::Approx(0.0F));
    CHECK(moves[1].x == -6.0F);
    CHECK(moves[2].x == doctest::Approx(-0.005F / kStep));
}

TEST_CASE("limitApproaches stops people of two sizes at each other's backs") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    // East of car 0, heading west into it: someone just touching the car,
    // and someone else behind them. The gap between their edges is 5 mm.
    // The gap counts from the edges, so it is the same for every pair of
    // sizes.
    const auto behind = [&cars](float front, float back) {
        const float frontAt = kCarHalfSize.x + front;
        std::array<Cars::Person, 2> people{
            Cars::Person{.center = {frontAt, 0.0F}, .radius = front, .velocity = {-1.0F, 0.0F}},
            Cars::Person{.center = {frontAt + front + back + 0.005F, 0.0F},
                         .radius = back,
                         .velocity = {-7.0F, 0.0F}}};
        cars.limitApproaches(people, kStep);
        return people;
    };
    for (const auto& [front, back] :
         {std::pair{kPedestrianRadius, kPlayerRadius}, std::pair{kPlayerRadius, kPedestrianRadius},
          std::pair{kPedestrianRadius, kPedestrianRadius}}) {
        CAPTURE(front);
        CAPTURE(back);
        const std::array<Cars::Person, 2> people = behind(front, back);
        // The one at the car stops. The one behind may only close the 5 mm.
        CHECK(people[0].velocity.x == doctest::Approx(0.0F));
        CHECK(people[1].velocity.x == doctest::Approx(-0.005F / kStep));
    }
}

namespace {

// What happened while people walked into a standing car (see walkIntoCar()).
struct CarPush {
    float carMoved = 0.0F;   // how far the car's center moved, in meters
    float closestGap = 0.0F; // the closest any person came to the car, in meters
    float deepest = 0.0F;    // the deepest any person sank into the car, in meters
    // The closest any two people came to each other, in meters between
    // their edges. Below 0 means they pressed into each other.
    float closestPair = 0.0F;
};

// One person in pushCar(): a pedestrian, or the player on foot.
struct Pusher {
    Vec2 start;
    float speed = 0.0F;  // how fast they walk west, in meters per second
    bool player = false; // the player's bigger body, not a pedestrian's
};

// People walk west into the nose of a standing car for `seconds` (#237).
// The car stands at the origin, nose east. With `held`, it is an AI car
// whose driver holds it still with both pedals (kHoldStop). Otherwise it
// is a parked car with its parking brake on. Each person starts at their
// spot and walks west at their speed. Each step goes as in World: the car
// gets its pedals or its brake, one limit cuts everyone's velocity, the
// player's too, and then Box2D moves everyone.
CarPush pushCar(bool held, std::span<const Pusher> pushers, float seconds) {
    PhysicsWorld physics;
    Cars cars;
    std::vector<Cars::Driver> drivers;
    if (held) {
        cars.addTrafficPool(physics, 1, kRestSpot);
        REQUIRE(cars.activate(physics, 0, {0.0F, 0.0F}, 0.0F, 1));
        drivers.push_back({.car = 0, .input = kHoldStop});
    } else {
        cars.add(physics,
                 std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1}});
    }
    std::vector<b2BodyId> bodies;
    std::vector<Cars::Person> people;
    for (const Pusher& pusher : pushers) {
        // The same body that World gives the player, or Pedestrians gives
        // each person.
        const float radius = pusher.player ? kPlayerRadius : kPedestrianRadius;
        const float density = pusher.player ? kPlayerDensity : kPedestrianDensity;
        const b2BodyId body =
            physics.addDynamicCircle(pusher.start, radius, density, BodyStart::Awake);
        physics.setSafetyFactor(body, kPlayerSafetyFactor);
        bodies.push_back(body);
        people.push_back({.radius = radius});
    }
    constexpr float kInf = std::numeric_limits<float>::infinity();
    CarPush push{.closestGap = kInf, .closestPair = kInf};
    const int steps = static_cast<int>(seconds * static_cast<float>(kSimHz));
    for (int step = 0; step < steps; ++step) {
        cars.beforeStep(physics, kStep, drivers);
        for (std::size_t k = 0; k < people.size(); ++k) {
            people[k].center = physics.position(bodies[k]);
            people[k].velocity = {-pushers[k].speed, 0.0F};
        }
        cars.limitApproaches(people, kStep);
        for (std::size_t k = 0; k < people.size(); ++k) {
            physics.setVelocity(bodies[k], people[k].velocity);
        }
        physics.step(kStep);
        cars.afterStep(physics);
        const TurnedBox box{cars.position(0), kCarHalfSize, cars.heading(0)};
        for (std::size_t k = 0; k < people.size(); ++k) {
            const Vec2 at = physics.position(bodies[k]);
            const float radius = people[k].radius;
            push.closestGap = std::min(push.closestGap, distanceToBox(at, box) - radius);
            push.deepest = std::max(push.deepest, cars.overlapDepth(at, radius));
            for (std::size_t j = 0; j < k; ++j) {
                const float apart = distanceBetween(at, physics.position(bodies[j]));
                push.closestPair = std::min(push.closestPair, apart - radius - people[j].radius);
            }
        }
    }
    push.carMoved = std::hypot(cars.position(0).x, cars.position(0).y);
    return push;
}

// pushCar() for pedestrians alone, who all walk at `speed`.
CarPush walkIntoCar(bool held, std::span<const Vec2> starts, float speed, float seconds) {
    std::vector<Pusher> pushers;
    for (const Vec2 start : starts) {
        pushers.push_back({.start = start, .speed = speed});
    }
    return pushCar(held, pushers, seconds);
}

// A start `row` places east of the car's nose, `y` meters north of its
// middle. The first row is 30 cm from the nose. The rows are 2 cm apart.
Vec2 inFront(int row, float y) {
    const float spacing = (2.0F * kPedestrianRadius) + 0.02F;
    return {kCarHalfSize.x + kPedestrianRadius + 0.3F + (static_cast<float>(row) * spacing), y};
}

// The fastest walk a person may have, and the run of a person who flees.
constexpr std::array<float, 2> kPushSpeeds{kPedestrianMinWalkSpeed + kPedestrianWalkSpeedRange,
                                           kPedestrianRunSpeed};

} // namespace

TEST_CASE("one person who walks into a standing car for 5 s does not move it") {
    for (const bool held : {true, false}) {
        for (const float speed : kPushSpeeds) {
            // Into the middle of the nose, near its corner, and onto the
            // corner itself, where the person slides off along the side.
            for (const float y : {0.0F, 0.7F, 1.1F}) {
                CAPTURE(held);
                CAPTURE(speed);
                CAPTURE(y);
                const std::array<Vec2, 1> one{inFront(0, y)};
                const CarPush push = walkIntoCar(held, one, speed, 5.0F);
                CHECK(push.closestGap < 0.01F); // they reached the car
                CHECK(push.carMoved < 0.01F);
                CHECK(push.deepest < 0.005F);
            }
        }
    }
}

TEST_CASE("a line or a crowd of people who walk into a standing car do not move it") {
    // Found in #237: a second person walked into the back of one who stood
    // at an AI car's nose, and pushed them and the car along at 0.2 m/s.
    // In #227 a crowd of about 13 people pushed an AI car 1.6 m.
    std::vector<Vec2> line;
    for (int row = 0; row < 3; ++row) {
        line.push_back(inFront(row, 0.0F));
    }
    std::vector<Vec2> crowd;
    for (int row = 0; row < 4; ++row) {
        for (const float y : {-0.62F, 0.0F, 0.62F}) {
            crowd.push_back(inFront(row, y));
        }
    }
    const std::array<std::span<const Vec2>, 2> groups{line, crowd};
    for (const bool held : {true, false}) {
        for (const float speed : kPushSpeeds) {
            for (const std::span<const Vec2> people : groups) {
                CAPTURE(held);
                CAPTURE(speed);
                CAPTURE(people.size());
                const CarPush push = walkIntoCar(held, people, speed, 3.0F);
                CHECK(push.closestGap < 0.01F);
                CHECK(push.carMoved < 0.01F);
                CHECK(push.deepest < 0.005F);
            }
        }
    }
}

TEST_CASE("the player cannot push a car through a person, nor a person through the player") {
    // Found in #239. The player walked into the back of a person at an AI
    // car's nose and pushed the car 3.0 m in 3 s (2.1 m at a run). A person
    // who walked into the player at the car's nose pushed it 0.24 m.
    // Whoever stands at the nose starts 2 mm from it. They stand still, or
    // keep walking into the car.
    const float personAtNose = kCarHalfSize.x + kPedestrianRadius + 0.002F;
    const float playerAtNose = kCarHalfSize.x + kPlayerRadius + 0.002F;
    const float bothRadii = kPlayerRadius + kPedestrianRadius;
    for (const bool held : {true, false}) {
        for (const float leaning : {0.0F, kPushSpeeds[0]}) {
            // The player walks or runs into the person's back from 1 m away.
            for (const float speed : {kWalkSpeed, kRunSpeed}) {
                CAPTURE(held);
                CAPTURE(leaning);
                CAPTURE(speed);
                const std::array<Pusher, 2> playerBehind{
                    Pusher{.start = {personAtNose, 0.0F}, .speed = leaning},
                    Pusher{.start = {personAtNose + bothRadii + 1.0F, 0.0F},
                           .speed = speed,
                           .player = true}};
                const CarPush push = pushCar(held, playerBehind, 3.0F);
                CHECK(push.closestPair < 0.01F); // the player reached them
                CHECK(push.carMoved < 0.01F);
                CHECK(push.deepest < 0.005F);
            }
            // A person walks or runs into the player's back from 30 cm away.
            for (const float speed : kPushSpeeds) {
                CAPTURE(held);
                CAPTURE(leaning);
                CAPTURE(speed);
                const std::array<Pusher, 2> personBehind{
                    Pusher{.start = {playerAtNose, 0.0F}, .speed = leaning, .player = true},
                    Pusher{.start = {playerAtNose + bothRadii + 0.3F, 0.0F}, .speed = speed}};
                const CarPush push = pushCar(held, personBehind, 3.0F);
                CHECK(push.closestPair < 0.01F); // the person reached the player
                CHECK(push.carMoved < 0.01F);
                CHECK(push.deepest < 0.005F);
            }
        }
    }
}

TEST_CASE("the player cannot shove a person who stands near a car into it") {
    // The person stands still a little way off the car's nose, so on their
    // own they do not lean on it. The player walks or runs into their back
    // from 1 m away. Before pushes passed on (see pushReach() in cars.cpp),
    // a run into a person 2 cm off the nose pushed the car 9 m in 3 s. A run
    // into a person 20 cm off it pressed them 15 cm into the car.
    const float bothRadii = kPlayerRadius + kPedestrianRadius;
    for (const bool held : {true, false}) {
        for (const float gap : {0.02F, 0.1F, 0.4F}) {
            for (const float speed : {kWalkSpeed, kRunSpeed}) {
                CAPTURE(held);
                CAPTURE(gap);
                CAPTURE(speed);
                const float personAt = kCarHalfSize.x + kPedestrianRadius + gap;
                const std::array<Pusher, 2> shove{
                    Pusher{.start = {personAt, 0.0F}},
                    Pusher{.start = {personAt + bothRadii + 1.0F, 0.0F},
                           .speed = speed,
                           .player = true}};
                const CarPush push = pushCar(held, shove, 3.0F);
                CHECK(push.closestPair < 0.01F); // the player reached them
                CHECK(push.carMoved < 0.01F);
                CHECK(push.deepest < 0.005F);
            }
        }
    }
}

namespace {

// What Box2D's contact with a solid does to a velocity in a step: it takes
// away the speed into the solid, and keeps the rest.
Vec2 slideAlong(const NearSolid& solid, Vec2 velocity) {
    const float into = -((velocity.x * solid.out.x) + (velocity.y * solid.out.y));
    if (into <= 0.0F) {
        return velocity;
    }
    return {velocity.x + (solid.out.x * into), velocity.y + (solid.out.y * into)};
}

} // namespace

TEST_CASE("limitApproach keeps a wall's slide from turning a circle into a car") {
    PhysicsWorld physics;
    Cars cars;
    addTwoParkedAndPool(physics, cars, 1);
    constexpr float kRadius = 0.45F;
    // A circle 4 cm north of car 0's north side. A wall touches it from the
    // north-west. The wall's face and the car's side make a gap that closes
    // up to the west.
    const Vec2 center{1.0F, kCarHalfSize.y + kRadius + 0.04F};
    const std::array<NearSolid, 1> wall{NearSolid{.out = {0.578F, -0.816F}, .gap = 0.0F}};
    const Vec2 wanted{-10.0F, 0.0F}; // west, a little into the wall

    // Without the wall, the car needs no cut: the circle runs along it. But
    // in the step, Box2D slides it along the wall, and that turns it into
    // the car at 4.7 m/s. It may only close the 4 cm gap: 2.4 m/s.
    const Vec2 carOnly = cars.limitApproach(center, kRadius, wanted, kStep);
    CHECK(carOnly.x == wanted.x);
    CHECK(carOnly.y == wanted.y);
    CHECK(-slideAlong(wall[0], carOnly).y > 4.0F);

    // With the wall, the answer heads into neither one too fast. It is the
    // corner where both limits meet: along the wall, at 2.4 m/s toward the
    // car. Box2D's slide then leaves it as it is.
    const Vec2 limited = cars.limitApproach(center, kRadius, wanted, kStep, wall);
    CHECK(limited.y == doctest::Approx(-0.04F / kStep).epsilon(0.001));
    CHECK(limited.x == doctest::Approx(-0.816F / 0.578F * 0.04F / kStep).epsilon(0.001));
    const Vec2 slid = slideAlong(wall[0], limited);
    CHECK(slid.x == doctest::Approx(limited.x));
    CHECK(slid.y == doctest::Approx(limited.y));

    // Touching both, with no gap left, the circle is wedged and stops.
    const Vec2 wedged{1.0F, kCarHalfSize.y + kRadius};
    const Vec2 stopped = cars.limitApproach(wedged, kRadius, wanted, kStep, wall);
    CHECK(stopped.x == doctest::Approx(0.0F));
    CHECK(stopped.y == doctest::Approx(0.0F));

    // With no car in reach, the wall changes nothing: Box2D handles it alone.
    const Vec2 far = cars.limitApproach({1.0F, 10.0F}, kRadius, wanted, kStep, wall);
    CHECK(far.x == wanted.x);
    CHECK(far.y == wanted.y);
}

TEST_CASE("a player who runs along a wall into the gap beside a parked car stops at its side") {
    // Found in Rosh HaAyin (#225). Block 5's east face is a wall at x = -9.
    // A car stands nose-in at 36 degrees to it, its front corner 2.4 cm
    // from the wall. So the gap between the wall and the car's side closes
    // up to the south. The player runs south-west, hits the wall, and
    // slides south along it into that gap. Box2D's slide along the wall
    // turned the player into the car, and it sank 6 cm in. Then the wall
    // kept pressing it into the car, and it shoved the car 0.5 m.
    // Each run starts a little farther north, so the player meets the car at
    // a different point of a step.
    constexpr Vec2 kCarAt{-6.946F, -25.174F};
    constexpr float kCarHeading = -2.207F; // the nose points 36 degrees west of south
    InputState run;
    run.move = {-0.578F, -0.816F};
    run.run = true;
    for (const float shift : {0.0F, 0.06F, 0.12F, 0.18F}) {
        CAPTURE(shift);
        World world;
        world.placeCar(kNearCar, kCarAt, kCarHeading);
        world.placePlayer({-7.197F, -16.8F + shift});
        bool touched = false;
        bool clean = true;
        for (int i = 0; i < 2 * kSimHz && clean; ++i) {
            world.update(run);
            touched = touched || world.touchesCar(world.playerPosition(), kPlayerRadius + 0.01F);
            const std::vector<std::string> broken = world.checkInvariants();
            const std::string first = broken.empty() ? std::string() : broken.front();
            CAPTURE(first);
            CHECK(broken.empty());
            clean = broken.empty();
        }
        // The player reached the car and slid along the wall to it. The car
        // stayed put: a person cannot push a car.
        CHECK(touched);
        CHECK(world.touchesSolid(world.playerPosition(), kPlayerRadius + 0.01F));
        CHECK(distanceBetween(kCarAt, world.carPosition(kNearCar)) < 0.01F);
    }
}

namespace {

// Drives a car east from the origin at 8.4 m/s for one step, 14 cm. Then it
// calls stopAtPeople() with one person at `at`. In Box2D there is no person,
// so nothing else stops the car. Returns the car's box after that.
struct StoppedCar {
    TurnedBox before; // where the physics step left the car
    TurnedBox after;  // where stopAtPeople() left it
    float speed = 0.0F;
};
StoppedCar stopOneCarAt(Vec2 at, float speed = 8.4F) {
    PhysicsWorld physics;
    Cars cars;
    cars.add(physics, std::vector{ParkedCar{.center = {0.0F, 0.0F}, .heading = 0.0F, .look = 1}});
    cars.place(physics, 0, {0.0F, 0.0F}, 0.0F, {speed, 0.0F});
    cars.beforeStep(physics, kStep);
    physics.step(kStep);
    cars.afterStep(physics);
    StoppedCar result;
    result.before = {cars.position(0), kCarHalfSize, cars.heading(0)};
    const std::array people{Cars::Person{.center = at, .radius = kPlayerRadius}};
    cars.stopAtPeople(physics, people);
    result.after = {cars.position(0), kCarHalfSize, cars.heading(0)};
    result.speed = physics.velocity(cars.body(0)).x;
    // The body and the car's own record must agree.
    CHECK(physics.position(cars.body(0)).x == cars.position(0).x);
    return result;
}

float depthOfPlayer(Vec2 at, const TurnedBox& box) {
    return kPlayerRadius - signedDistanceToBox(at, box);
}

} // namespace

TEST_CASE("stopAtPeople moves a car back out of a person who came into its way") {
    constexpr TurnedBox kStart{{0.0F, 0.0F}, kCarHalfSize, 0.0F};
    // A spot ahead of the nose of the car as it stood before the step. A
    // person there overlaps that nose by `depth`.
    const auto ahead = [](float depth) {
        return Vec2{kCarHalfSize.x + kPlayerRadius - depth, 0.0F};
    };

    SUBCASE("7 mm into the start of the step, as in #294") {
        const Vec2 at = ahead(0.007F);
        const StoppedCar car = stopOneCarAt(at);
        CHECK(depthOfPlayer(at, car.before) > 2.0F * kCarOverlapTolerance);
        CHECK(depthOfPlayer(at, car.after) <= kPersonRestDepth + 0.0001F);
        // It used the part of the step that it could, and it keeps its speed.
        CHECK(car.after.center.x > 0.002F);
        CHECK(car.speed > 8.0F);
    }
    SUBCASE("deeper than that before the step: the car stays where it was") {
        const Vec2 at = ahead(0.03F);
        const StoppedCar car = stopOneCarAt(at);
        CHECK(depthOfPlayer(at, car.after) <= depthOfPlayer(at, kStart) + 0.0001F);
        CHECK(car.after.center.x < 0.001F);
    }
    SUBCASE("a car that backs away from a person is not held") {
        const StoppedCar car = stopOneCarAt(ahead(0.03F), -8.4F);
        CHECK(car.before.center.x < -0.1F);
        CHECK(car.after.center.x == car.before.center.x);
    }
    SUBCASE("a person beside the car, or one that is not a number, stops nothing") {
        for (const Vec2 at : {Vec2{0.0F, kCarHalfSize.y + kPlayerRadius}, Vec2{kNaN, 0.0F}}) {
            const StoppedCar car = stopOneCarAt(at);
            CHECK(car.before.center.x > 0.1F);
            CHECK(car.after.center.x == car.before.center.x);
        }
    }
}

TEST_CASE("the player who runs in between two passing cars sinks into neither") {
    // The scene of #294. Two traffic cars pass each other. The player runs
    // north, hits the nose of car B, and slides along it into the way of
    // car A. Car B rolls at them and shoves them a little too. So in one step
    // the player can go from a few centimeters ahead of car A to just inside
    // the place where it stood. Box2D's sweep misses that. Without
    // Cars::stopAtPeople(), car A sank up to 10 cm into the player in 8 of
    // these 300 runs.
    std::size_t carB = 0;
    {
        const World world;
        while (!world.carIsTraffic(carB)) {
            ++carB;
        }
    }
    const std::size_t carA = carB + 1;
    constexpr Vec2 kPlayerAt{0.0F, 45.9F}; // an open crossing of the test scene
    constexpr float kHeadingA = 2.009F;    // north-west
    constexpr float kHeadingB = -1.144F;   // south-east
    InputState north;
    north.move = {0.0F, 1.0F};
    north.run = true;
    int reachedA = 0;
    for (int k = 0; k < 300; ++k) {
        CAPTURE(k);
        World world;
        // Puts car `i` `back` meters behind `at`, driving toward it.
        const auto start = [&world](std::size_t i, Vec2 at, float heading, float back,
                                    float speed) {
            const Vec2 way{std::cos(heading), std::sin(heading)};
            const Vec2 from{at.x - (way.x * back), at.y - (way.y * back)};
            world.activateCar(i, from, heading, 1);
            world.placeCar(i, from, heading, {way.x * speed, way.y * speed});
        };
        world.placePlayer(kPlayerAt);
        start(carB, {-1.396F, 49.22F}, kHeadingB, 0.8F, 5.0F);
        // Each run starts car A 1 cm farther back, so it comes a little later.
        start(carA, {2.77F, 45.6F}, kHeadingA, 2.0F + (0.01F * static_cast<float>(k)), 11.7F);
        bool touchedA = false;
        for (int step = 0; step < 40; ++step) {
            world.update(north);
            const std::vector<std::string> broken = world.checkInvariants();
            CAPTURE(step);
            CAPTURE(broken);
            REQUIRE(broken.empty());
            const TurnedBox box{world.carPosition(carA), kCarHalfSize, world.carHeading(carA)};
            touchedA = touchedA || depthOfPlayer(world.playerPosition(), box) > -0.01F;
        }
        reachedA += touchedA ? 1 : 0;
    }
    // The scene is only worth something if car A often gets to the player.
    CHECK(reachedA > 100);
}
