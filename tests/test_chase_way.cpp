#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/input.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/math.hpp"
#include "core/police/chase_way.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kStep = 1.0F / 60.0F;

ChaseWay wayOf(const std::vector<Vec2>& points) {
    return ChaseWay(points);
}

// 100 m east, and then 100 m after a turn to the left.
ChaseWay cornerWay(float turn, float first = 100.0F) {
    return wayOf({{0.0F, 0.0F},
                  {first, 0.0F},
                  {first + (100.0F * std::cos(turn)), 100.0F * std::sin(turn)}});
}

// A circle to the left, as a line with a point every 2 m.
ChaseWay circleWay(float radius) {
    std::vector<Vec2> points;
    for (float angle = 0.0F; angle < 5.0F; angle += 2.0F / radius) {
        points.push_back({radius * std::sin(angle), radius * (1.0F - std::cos(angle))});
    }
    return wayOf(points);
}

CarMotion driving(float heading, float speed) {
    return {.velocity = {speed * std::cos(heading), speed * std::sin(heading)}, .heading = heading};
}

// The simplest pedals that keep to a speed cap.
DriveInput pedalsFor(float speed, float cap) {
    if (cap <= 0.0F && speed <= kCarStopSpeed) {
        return {.throttle = 1.0F, .brake = 1.0F}; // hold, and do not reverse
    }
    if (speed > cap) {
        return {.brake = 1.0F};
    }
    return {.throttle = 1.0F};
}

// One step of a car that nothing touches.
void stepCar(CarMotion& motion, Vec2& position, DriveInput input) {
    motion = stepCarMotion(motion, input, true, kStep);
    position = {position.x + (motion.velocity.x * kStep), position.y + (motion.velocity.y * kStep)};
    motion.heading += motion.turnRate * kStep;
}

} // namespace

// --- The way ----------------------------------------------------------------------

TEST_CASE("a way gives the point at each station, and goes on straight past its ends") {
    const ChaseWay way = wayOf({{0.0F, 0.0F}, {10.0F, 0.0F}, {10.0F, 0.0F}, {10.0F, 20.0F}});
    CHECK(way.points().size() == 3); // the same point twice counts once
    CHECK(way.length() == doctest::Approx(30.0F));

    const auto check = [&way](float station, Vec2 expected) {
        CAPTURE(station);
        CHECK(way.at(station).x == doctest::Approx(expected.x));
        CHECK(way.at(station).y == doctest::Approx(expected.y));
    };
    check(-5.0F, {-5.0F, 0.0F});
    check(0.0F, {0.0F, 0.0F});
    check(4.0F, {4.0F, 0.0F});
    check(10.0F, {10.0F, 0.0F});
    check(15.0F, {10.0F, 5.0F});
    check(30.0F, {10.0F, 20.0F});
    check(37.0F, {10.0F, 27.0F});
}

TEST_CASE("project gives the station and the distance") {
    const ChaseWay way = wayOf({{0.0F, 0.0F}, {10.0F, 0.0F}, {10.0F, 20.0F}});
    const auto check = [&way](Vec2 place, float station, float distance) {
        CAPTURE(place.x);
        CAPTURE(place.y);
        const std::optional<WayPlace> found = way.project(place);
        REQUIRE(found);
        CHECK(found->station == doctest::Approx(station));
        CHECK(found->distance == doctest::Approx(distance));
    };
    check({4.0F, 3.0F}, 4.0F, 3.0F);
    check({4.0F, -3.0F}, 4.0F, 3.0F);   // the other side: still a plus
    check({13.0F, 12.0F}, 22.0F, 3.0F); // the second piece
    check({13.0F, -4.0F}, 10.0F, 5.0F); // outside the corner: the corner itself
    check({12.0F, 27.0F}, 37.0F, 2.0F); // past the last point
    check({-5.0F, 1.0F}, -5.0F, 1.0F);  // before the first point
}

TEST_CASE("the line past the last point does not catch a car at the start") {
    // Around a block. Straight on from the last point, the line runs right
    // through the place of the car, 1 m beside the start.
    const ChaseWay way =
        wayOf({{0.0F, 0.0F}, {40.0F, 0.0F}, {40.0F, 30.0F}, {1.0F, 30.0F}, {1.0F, 20.0F}});
    const std::optional<WayPlace> found = way.project({1.0F, 1.0F});
    REQUIRE(found);
    CHECK(found->station == doctest::Approx(1.0F));
    CHECK(found->distance == doctest::Approx(1.0F));
}

TEST_CASE("the earlier part of the way wins a tie") {
    // A hairpin. The place is 2 m from both of its long sides.
    const ChaseWay way = wayOf({{0.0F, 0.0F}, {20.0F, 0.0F}, {20.0F, 4.0F}, {0.0F, 4.0F}});
    const std::optional<WayPlace> found = way.project({10.0F, 2.0F});
    REQUIRE(found);
    CHECK(found->station == doctest::Approx(10.0F));
}

TEST_CASE("a way of one point, no points, or broken points") {
    const ChaseWay one = wayOf({{3.0F, 4.0F}});
    CHECK(one.length() == 0.0F);
    CHECK(one.at(7.0F).x == 3.0F);
    CHECK(one.at(7.0F).y == 4.0F);
    const std::optional<WayPlace> found = one.project({0.0F, 0.0F});
    REQUIRE(found);
    CHECK(found->station == 0.0F);
    CHECK(found->distance == doctest::Approx(5.0F));
    CHECK(speedCap(one, 0.0F) == 0.0F); // the car is there
    CHECK_FALSE(one.project({kNan, 0.0F}));

    for (const ChaseWay& way :
         {ChaseWay{}, wayOf({}), wayOf({{0.0F, 0.0F}, {kNan, 0.0F}, {9.0F, 0.0F}}),
          wayOf({{kInf, 0.0F}}), wayOf({{0.0F, 0.0F}, {1.0e30F, 0.0F}})}) {
        CHECK(way.points().empty());
        CHECK(way.length() == 0.0F);
        CHECK(way.at(5.0F).x == 0.0F);
        CHECK_FALSE(way.project({1.0F, 1.0F}));
        CHECK(speedCap(way, 0.0F) == 0.0F);
        CHECK(steerAlong(way, 0.0F, {1.0F, 1.0F}, driving(0.0F, 5.0F)) == 0.0F);
    }
}

// --- The speed cap ----------------------------------------------------------------

TEST_CASE("a straight way has no speed cap but the car's own") {
    const ChaseWay way = wayOf({{0.0F, 0.0F}, {50.0F, 0.0F}, {120.0F, 0.0F}});
    for (const float station : {-10.0F, 0.0F, 33.3F, 119.0F, 500.0F, 1.0e30F}) {
        CAPTURE(station);
        CHECK(speedCap(way, station) == kCarTopSpeed);
    }
    CHECK(speedCap(way, kNan) == 0.0F);
    CHECK(speedCap(way, kInf) == 0.0F);
}

TEST_CASE("the speed cap leaves room to brake before a right-angle corner") {
    // The corner is at 99 m, right on a spot. So the numbers are exact.
    const ChaseWay way = cornerWay(kPi / 2.0F, 99.0F);
    CHECK(speedCap(way, 20.0F) == kCarTopSpeed);
    // 32 m before it, 2 of them are margin.
    CHECK(speedCap(way, 67.0F) == doctest::Approx(std::sqrt(16.0F + (18.0F * 30.0F))));
    CHECK(speedCap(way, 97.0F) == doctest::Approx(kChaseMinTurnSpeed));
    CHECK(speedCap(way, 99.0F) == doctest::Approx(kChaseMinTurnSpeed));
    CHECK(speedCap(way, 110.0F) == kCarTopSpeed);
}

TEST_CASE("a corner right before the end of the way still counts past the end") {
    const ChaseWay way = wayOf({{0.0F, 0.0F}, {97.0F, 0.0F}, {97.0F, 1.0F}});
    CHECK(speedCap(way, 99.0F) < 10.0F);
    CHECK(speedCap(way, 103.0F) == kCarTopSpeed);
}

TEST_CASE("the speed cap never rises toward a corner") {
    for (const float degrees : {5.0F, 20.0F, 45.0F, 70.0F, 90.0F, 120.0F, 180.0F}) {
        // Where the corner lies between two spots must not matter.
        for (const float corner : {90.0F, 90.4F, 91.0F, 91.5F, 92.0F, 92.9F}) {
            CAPTURE(degrees);
            CAPTURE(corner);
            const ChaseWay way = cornerWay(degrees * kPi / 180.0F, corner);
            float last = kCarTopSpeed;
            float largestRise = 0.0F;
            for (float station = 0.0F; station <= corner; station += 0.1F) {
                const float cap = speedCap(way, station);
                largestRise = std::max(largestRise, cap - last);
                last = cap;
            }
            CHECK(largestRise < 1.0e-3F);
            CHECK(last < 25.0F); // it did see the corner
        }
    }
}

TEST_CASE("the speed cap in a wide curve follows its radius") {
    for (const float radius : {15.0F, 30.0F, 60.0F}) {
        CAPTURE(radius);
        const ChaseWay way = circleWay(radius);
        const float expected = std::sqrt(kChaseLateral * radius);
        for (float station = 10.0F; station < 40.0F; station += 1.7F) {
            CHECK(speedCap(way, station) == doctest::Approx(expected).epsilon(0.05));
        }
    }
    // So wide that the turn counts as straight.
    CHECK(speedCap(circleWay(200.0F), 50.0F) == kCarTopSpeed);
}

// --- The stop before a player on foot ---------------------------------------------

TEST_CASE("the cap for a player on foot") {
    CHECK(stopShortCap(-1.0F) == 0.0F);
    CHECK(stopShortCap(6.4F) == 0.0F);
    CHECK(stopShortCap(6.6F) > 2.0F);
    CHECK(stopShortCap(20.0F) == doctest::Approx(14.0F));
    CHECK(stopShortCap(1000.0F) == kCarTopSpeed);
    CHECK(stopShortCap(kInf) == kCarTopSpeed);
    CHECK(stopShortCap(kNan) == 0.0F);
}

TEST_CASE("a car stops 6 m short of a player on foot") {
    const float player = 90.0F;
    for (const float speed : {5.0F, 10.0F, 20.0F, 30.0F}) {
        CAPTURE(speed);
        CarMotion motion = driving(0.0F, speed);
        Vec2 position;
        for (int i = 0; i < 900; ++i) {
            const float cap = stopShortCap(player - position.x);
            stepCar(motion, position, pedalsFor(motion.velocity.x, cap));
        }
        CHECK(motion.velocity.x == doctest::Approx(0.0F));
        CHECK(player - position.x > kStopShort - 0.2F);
        CHECK(player - position.x < kStopShort + kStopShortSlack);
    }
}

// --- The wheel --------------------------------------------------------------------

TEST_CASE("the wheel turns toward the way, and fully if the way is behind") {
    const ChaseWay way = wayOf({{0.0F, 0.0F}, {100.0F, 0.0F}});
    const CarMotion east = driving(0.0F, 10.0F);
    const CarMotion west = driving(kPi, 10.0F);
    CHECK(steerAlong(way, 20.0F, {20.0F, 0.0F}, east) == doctest::Approx(0.0F));

    const float toLeft = steerAlong(way, 20.0F, {20.0F, -1.0F}, east);
    CHECK(toLeft < 0.0F); // -1 is full left
    CHECK(toLeft > -1.0F);
    CHECK(steerAlong(way, 20.0F, {20.0F, 1.0F}, east) == doctest::Approx(-toLeft));

    // The car faces the other way. The way is on its right, then on its left.
    CHECK(steerAlong(way, 20.0F, {20.0F, -3.0F}, west) == 1.0F);
    CHECK(steerAlong(way, 20.0F, {20.0F, 3.0F}, west) == -1.0F);
    CHECK(std::abs(steerAlong(way, 20.0F, {20.0F, 0.0F}, west)) == 1.0F);
}

TEST_CASE("a faster car looks farther ahead") {
    // A corner to the left, 12 m ahead. At 5 m/s the car looks 6.75 m ahead,
    // and at 20 m/s 15 m.
    const ChaseWay way = cornerWay(kPi / 2.0F);
    const Vec2 position{88.0F, 0.0F};
    CHECK(steerAlong(way, 88.0F, position, driving(0.0F, 5.0F)) == doctest::Approx(0.0F));
    CHECK(steerAlong(way, 88.0F, position, driving(0.0F, 20.0F)) < -0.1F);
}

TEST_CASE("the wheel for a way of one point, and for broken values") {
    const ChaseWay one = wayOf({{10.0F, 0.0F}});
    const CarMotion east = driving(0.0F, 5.0F);
    CHECK(steerAlong(one, 0.0F, {0.0F, -2.0F}, east) < 0.0F);
    CHECK(steerAlong(one, 0.0F, {0.0F, 2.0F}, east) > 0.0F);
    CHECK(steerAlong(one, 0.0F, {20.0F, 2.0F}, east) == 1.0F); // behind, on the right
    CHECK(steerAlong(one, 0.0F, {10.0F, 0.0F}, east) == 0.0F); // right on it

    CHECK(steerAlong(one, kNan, {0.0F, 2.0F}, east) == 0.0F);
    CHECK(steerAlong(one, 0.0F, {0.0F, kNan}, east) == 0.0F);
    CHECK(steerAlong(one, 0.0F, {0.0F, 2.0F}, driving(kNan, 5.0F)) == 0.0F);
    CHECK(steerAlong(one, 0.0F, {0.0F, 2.0F}, {.velocity = {kInf, 0.0F}}) == 0.0F);
}

TEST_CASE("a car that keeps to the cap and the wheel gets around two corners") {
    // Left, and then right, with the corners rounded as on a real way.
    const ChaseWay way = wayOf({{0.0F, 0.0F},
                                {76.0F, 0.0F},
                                {79.0F, 1.0F},
                                {80.0F, 4.0F},
                                {80.0F, 36.0F},
                                {81.0F, 39.0F},
                                {84.0F, 40.0F},
                                {160.0F, 40.0F}});
    CarMotion motion = driving(0.0F, 25.0F);
    Vec2 position;
    float farthest = 0.0F;
    float station = 0.0F;
    int steps = 0;
    for (; steps < 1200 && station < way.length(); ++steps) {
        const std::optional<WayPlace> place = way.project(position);
        REQUIRE(place);
        station = place->station;
        farthest = std::max(farthest, place->distance);
        const float speed = forwardSpeed(motion.velocity, motion.heading);
        DriveInput input = pedalsFor(speed, speedCap(way, station));
        input.steer = steerAlong(way, station, position, motion);
        stepCar(motion, position, input);
    }
    CHECK(station >= way.length());
    CHECK(farthest < 2.2F); // it cuts the corners by about 1.8 m
    CHECK(steps < 900);     // 15 s for 193 m
}

// --- The straight way -------------------------------------------------------------

TEST_CASE("buildings and garden walls block the straight way, trunks do not") {
    CollisionMap solids({-100.0F, -100.0F}, {100.0F, 100.0F});
    solids.addPolygon(
        std::vector<Vec2>{{10.0F, 0.0F}, {20.0F, 0.0F}, {20.0F, 10.0F}, {10.0F, 10.0F}});
    solids.addPolygon(wallOutline({.a = {0.0F, 40.0F}, .b = {0.0F, 60.0F}, .height = 1.0F}));
    solids.addCircle({0.0F, -20.0F}, 0.3F);

    const auto check = [&solids](Vec2 a, Vec2 b, bool expected) {
        CAPTURE(a.x);
        CAPTURE(a.y);
        CHECK(straightIsFree(solids, a, b) == expected);
        CHECK(straightIsFree(solids, b, a) == expected);
    };
    check({0.0F, 5.0F}, {30.0F, 5.0F}, false);       // through the building
    check({0.0F, 15.0F}, {30.0F, -5.0F}, false);     // the same, at an angle
    check({0.0F, -0.8F}, {30.0F, -0.8F}, false);     // the car's side scrapes it
    check({0.0F, -1.0F}, {30.0F, -1.0F}, true);      // 10 cm of room
    check({-20.0F, 50.0F}, {20.0F, 50.0F}, false);   // a garden wall, 0.3 m thick
    check({-20.0F, 65.0F}, {20.0F, 65.0F}, true);    // past its end
    check({-20.0F, -20.0F}, {20.0F, -20.0F}, true);  // a trunk
    check({0.0F, 5.0F}, {9.0F, 5.0F}, true);         // a wall right behind the player
    check({80.0F, -50.0F}, {110.0F, -50.0F}, false); // the city edge

    CHECK(straightIsFree(solids, {0.0F, 5.0F}, {0.0F, 5.0F})); // no way to go at all
    CHECK_FALSE(straightIsFree(solids, {15.0F, 5.0F}, {15.0F, 5.0F}));
    CHECK_FALSE(straightIsFree(solids, {0.0F, -50.0F}, {kNan, -50.0F}));
    CHECK_FALSE(straightIsFree(solids, {0.0F, -50.0F}, {kInf, -50.0F}));
}
