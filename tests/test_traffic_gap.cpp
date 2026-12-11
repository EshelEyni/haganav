#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/path.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// A straight path east along y = 0, from x = 0 to x = 100, a point every
// meter, like a lane path.
std::vector<PathPoint> straightPath() {
    std::vector<PathPoint> path;
    for (int x = 0; x <= 100; ++x) {
        path.push_back({.point = {static_cast<float>(x), 0.0F}, .maxSpeed = 10.0F});
    }
    return path;
}

// East along y = 0 to x = 20, a quarter turn left on a 10 m circle, then
// north along x = 30 to y = 60.
std::vector<PathPoint> turningPath() {
    std::vector<PathPoint> path;
    for (int x = 0; x < 20; ++x) {
        path.push_back({.point = {static_cast<float>(x), 0.0F}, .maxSpeed = 10.0F});
    }
    constexpr int kArcPoints = 16; // about a meter apart
    for (int k = 0; k < kArcPoints; ++k) {
        const float angle = (kPi / 2.0F) * static_cast<float>(k) / kArcPoints;
        path.push_back(
            {.point = {20.0F + (10.0F * std::sin(angle)), 10.0F - (10.0F * std::cos(angle))},
             .maxSpeed = 5.0F});
    }
    for (int y = 10; y <= 60; ++y) {
        path.push_back({.point = {30.0F, static_cast<float>(y)}, .maxSpeed = 10.0F});
    }
    return path;
}

// A car at x = 10 on the straight path, looking `lookAhead` meters ahead.
// Its front bumper is at x = 12.2.
GapCorridor straightCorridor(float lookAhead = kMaxGapLookAhead) {
    return {straightPath(), {10.0F, 0.0F}, {.from = 8.0F, .to = 15.0F}, lookAhead};
}

constexpr float kFront = 10.0F + kCarHalfSize.x;

TurnedBox carAt(Vec2 center, float heading = 0.0F) {
    return {center, kCarHalfSize, heading};
}

} // namespace

TEST_CASE("gapLookAhead grows with the speed, between 20 and 60 m") {
    CHECK(gapLookAhead(0.0F) == doctest::Approx(kMinGapLookAhead));
    CHECK(gapLookAhead(-5.0F) == doctest::Approx(kMinGapLookAhead));
    // 10 m/s: 100 / 7 = 14.3 m to stop at 3.5 m/s per second, plus 15 m.
    CHECK(gapLookAhead(10.0F) == doctest::Approx(29.29F).epsilon(0.001));
    CHECK(gapLookAhead(30.0F) == doctest::Approx(kMaxGapLookAhead));
    CHECK(gapLookAhead(kNaN) == doctest::Approx(kMaxGapLookAhead));
    CHECK(gapLookAhead(std::numeric_limits<float>::infinity()) ==
          doctest::Approx(kMaxGapLookAhead));
}

TEST_CASE("the gap to a car in the lane runs from the front bumper to its rear bumper") {
    const GapCorridor corridor = straightCorridor();
    REQUIRE_FALSE(corridor.empty());
    // A car 20 m ahead, center to center: its rear bumper is at x = 27.8.
    const std::optional<float> gap = corridor.gapTo(carAt({30.0F, 0.0F}));
    REQUIRE(gap);
    CHECK(*gap == doctest::Approx(27.8F - kFront));
    // The same car turned the other way, or a little off the line.
    CHECK(corridor.gapTo(carAt({30.0F, 0.0F}, kPi)).value_or(-1.0F) ==
          doctest::Approx(27.8F - kFront));
    CHECK(corridor.gapTo(carAt({30.0F, 0.5F})).value_or(-1.0F) == doctest::Approx(27.8F - kFront));
}

TEST_CASE("a car parked beside the lane is not in the corridor, but one that sticks out is") {
    const GapCorridor corridor = straightCorridor();
    // #184: a parked car's side stays at least 1.125 m from the lane line.
    const float parkedCenter = 1.125F + kCarHalfSize.y;
    CHECK_FALSE(corridor.gapTo(carAt({30.0F, -parkedCenter})));
    CHECK_FALSE(corridor.gapTo(carAt({30.0F, parkedCenter})));
    // Its side 1.0 m from the line: inside the 1.05 m corridor.
    const std::optional<float> gap = corridor.gapTo(carAt({30.0F, -(1.0F + kCarHalfSize.y)}));
    REQUIRE(gap);
    CHECK(*gap == doctest::Approx(27.8F - kFront));
    // A car in the other lane of a 6 m street, 3 m away, coming the other
    // way, is not in the corridor.
    CHECK_FALSE(corridor.gapTo(carAt({30.0F, 3.0F}, kPi)));
}

TEST_CASE("a car across the lane counts from its near side") {
    const GapCorridor corridor = straightCorridor();
    // Turned north, its long side across the corridor. It reaches from
    // y = 0.3 to y = 4.7, so its corner pokes 0.75 m into the corridor.
    const std::optional<float> gap = corridor.gapTo(carAt({30.0F, 2.5F}, kPi / 2.0F));
    REQUIRE(gap);
    CHECK(*gap == doctest::Approx(30.0F - kCarHalfSize.y - kFront));
    // Turned 45 degrees, right on the line. Its nearest corner is at
    // x = 30 - 2.2 cos 45 - 0.9 sin 45 = 27.81.
    const float corner = 30.0F - ((kCarHalfSize.x + kCarHalfSize.y) * std::sqrt(0.5F));
    CHECK(corridor.gapTo(carAt({30.0F, 0.0F}, kPi / 4.0F)).value_or(-1.0F) ==
          doctest::Approx(corner - kFront).epsilon(0.001));
    // Right across the line: every corner is 2.2 m out, so only the edges
    // that cross the corridor's sides find it.
    CHECK(corridor.gapTo(carAt({30.0F, 0.0F}, kPi / 2.0F)).value_or(-1.0F) ==
          doctest::Approx(30.0F - kCarHalfSize.y - kFront));
}

TEST_CASE("only the part between the front bumper and the look-ahead counts") {
    const GapCorridor corridor = straightCorridor(20.0F);
    // Wholly behind the front bumper: beside the car, or behind it.
    CHECK_FALSE(corridor.gapTo(carAt({9.0F, 1.5F})));
    CHECK_FALSE(corridor.gapTo(carAt({2.0F, 0.0F})));
    // Over the front bumper: the gap is 0.
    CHECK(corridor.gapTo(carAt({13.0F, 0.0F})).value_or(-1.0F) == doctest::Approx(0.0F));
    // The look-ahead ends at x = 32.2.
    CHECK(corridor.gapTo(carAt({33.0F, 0.0F})));
    CHECK_FALSE(corridor.gapTo(carAt({34.5F, 0.0F})));
    CHECK(straightCorridor(40.0F).gapTo(carAt({34.5F, 0.0F})));
}

TEST_CASE("a person counts while any part of them is in the corridor") {
    const GapCorridor corridor = straightCorridor();
    constexpr float kRadius = 0.25F;
    // In the lane: the gap ends at the near side of the person.
    CHECK(corridor.gapTo({25.0F, 0.5F}, kRadius).value_or(-1.0F) ==
          doctest::Approx(25.0F - kRadius - kFront));
    // 1.2 m off the line, the circle pokes 0.1 m into the corridor. The
    // part inside is a chord 0.4 m long: 0.2 m on each side of x = 25.
    CHECK(corridor.gapTo({25.0F, -1.2F}, kRadius).value_or(-1.0F) ==
          doctest::Approx(25.0F - 0.2F - kFront).epsilon(0.001));
    // On the curb, 1.4 m off: clear of the corridor.
    CHECK_FALSE(corridor.gapTo({25.0F, -1.4F}, kRadius));
    // Lying right in front of the bumper.
    CHECK(corridor.gapTo({12.3F, 0.0F}, kRadius).value_or(-1.0F) == doctest::Approx(0.0F));
}

TEST_CASE("on a turning path the gap follows the curve") {
    const std::vector<PathPoint> path = turningPath();
    // The car at x = 5, heading east. Its front bumper is at station 7.2.
    const GapCorridor corridor(path, {5.0F, 0.0F}, {.from = 3.0F, .to = 10.0F}, kMaxGapLookAhead);
    REQUIRE_FALSE(corridor.empty());
    // A car standing on the north leg at y = 30. Its rear is at y = 27.8:
    // 20 m east, a quarter circle of 10 m, then 17.8 m north.
    const float rear = 20.0F + (kPi * 10.0F / 2.0F) + 17.8F;
    CHECK(corridor.gapTo(carAt({30.0F, 30.0F}, kPi / 2.0F)).value_or(-1.0F) ==
          doctest::Approx(rear - 7.2F).epsilon(0.01));
    // Parked beside the north leg, it does not count.
    CHECK_FALSE(corridor.gapTo(carAt({30.0F + 1.125F + kCarHalfSize.y, 30.0F}, kPi / 2.0F)));
    // A person in the middle of the curve.
    const Vec2 onCurve{20.0F + (10.0F * std::sin(kPi / 4.0F)),
                       10.0F - (10.0F * std::cos(kPi / 4.0F))};
    CHECK(corridor.gapTo(onCurve, 0.25F).value_or(-1.0F) ==
          doctest::Approx(20.0F + (kPi * 10.0F / 4.0F) - 0.25F - 7.2F).epsilon(0.01));
}

TEST_CASE("a broken corridor or a broken obstacle never counts") {
    const std::vector<PathPoint> path = straightPath();
    CHECK(GapCorridor({}, {10.0F, 0.0F}, {}, 30.0F).empty());
    CHECK(GapCorridor(path, {kNaN, 0.0F}, {}, 30.0F).empty());
    CHECK(GapCorridor(path, {10.0F, 0.0F}, {}, kNaN).empty());
    CHECK(GapCorridor(path, {10.0F, 0.0F}, {}, 0.0F).empty());
    const GapCorridor empty({}, {10.0F, 0.0F}, {}, 30.0F);
    CHECK_FALSE(empty.gapTo(carAt({20.0F, 0.0F})));
    CHECK_FALSE(empty.gapTo({20.0F, 0.0F}, 0.25F));

    const GapCorridor corridor = straightCorridor();
    CHECK_FALSE(corridor.gapTo(carAt({kNaN, 0.0F})));
    CHECK_FALSE(corridor.gapTo(carAt({20.0F, 0.0F}, kNaN)));
    CHECK_FALSE(corridor.gapTo({kNaN, 0.0F}, 0.25F));
    CHECK_FALSE(corridor.gapTo({20.0F, 0.0F}, kNaN));
}

TEST_CASE("a car past the end of its path looks straight on") {
    // The car stands 5 m past the last point of a 100 m path.
    const GapCorridor corridor(straightPath(), {105.0F, 0.0F}, {.from = 95.0F, .to = 110.0F},
                               30.0F);
    REQUIRE_FALSE(corridor.empty());
    CHECK(corridor.gapTo(carAt({120.0F, 0.0F})).value_or(-1.0F) ==
          doctest::Approx(117.8F - 107.2F));
}

TEST_CASE("the car grid lists the cars near a box, and follows the ones that move") {
    PhysicsWorld physics;
    Cars cars;
    cars.add(physics,
             std::vector{ParkedCar{.center = {10.0F, 10.0F}, .heading = 0.0F, .look = 1},
                         ParkedCar{.center = {200.0F, 10.0F}, .heading = 0.0F, .look = 2}});
    cars.addTrafficPool(physics, 1, {-50.0F, -50.0F});
    CarGrid grid(GrowingBox{{-100.0F, -100.0F}, {300.0F, 300.0F}});
    grid.update(cars);

    const auto near = [&grid](Vec2 p) {
        std::vector<std::size_t> found;
        grid.carsNear(GrowingBox{p, p}.grown(5.0F), found);
        return found;
    };
    CHECK(near({10.0F, 10.0F}) == std::vector<std::size_t>{0});
    CHECK(near({200.0F, 10.0F}) == std::vector<std::size_t>{1});
    // The pool car is off, so the grid does not hold it.
    CHECK(near({-50.0F, -50.0F}).empty());

    // Car 0 moves, and the pool car turns on.
    cars.place(physics, 0, {100.0F, 100.0F}, 0.0F, {});
    REQUIRE(cars.activate(physics, 2, {120.0F, 100.0F}, 0.0F, 3));
    grid.update(cars);
    CHECK(near({10.0F, 10.0F}).empty());
    CHECK(near({100.0F, 100.0F}) == std::vector<std::size_t>{0});
    std::vector<std::size_t> both;
    grid.carsNear(GrowingBox{{95.0F, 95.0F}, {125.0F, 105.0F}}, both);
    std::ranges::sort(both);
    CHECK(both == std::vector<std::size_t>{0, 2});

    // A car outside the grid's area is filed in the nearest edge cell.
    cars.place(physics, 1, {500.0F, 10.0F}, 0.0F, {});
    cars.deactivate(physics, 2);
    grid.update(cars);
    CHECK(near({500.0F, 10.0F}) == std::vector<std::size_t>{1});
    CHECK(near({120.0F, 100.0F}).empty());
}

TEST_CASE("a car that stands behind an obstacle that does not move is blocked after 15 s") {
    StandingWait wait;
    const Obstacle ahead{.gap = kStandstillGap + 0.4F, .center = {30.0F, 0.0F}};
    for (int step = 1; step < kBlockedSteps; ++step) {
        noteWait(wait, true, ahead);
        REQUIRE(wait.steps == step);
    }
    CHECK_FALSE(isBlocked(wait));
    noteWait(wait, true, ahead);
    CHECK(isBlocked(wait));
    // It stays blocked, and the count never grows past the limit.
    noteWait(wait, true, ahead);
    CHECK(wait.steps == kBlockedSteps);

    SUBCASE("an obstacle that shifts a little is the same one") {
        noteWait(wait, true, Obstacle{.gap = ahead.gap, .center = {30.3F, 0.2F}});
        CHECK(isBlocked(wait));
    }
    SUBCASE("an obstacle that moves on starts a new wait") {
        noteWait(wait, true, Obstacle{.gap = ahead.gap, .center = {30.6F, 0.0F}});
        CHECK(wait.steps == 1);
        CHECK_FALSE(isBlocked(wait));
    }
    SUBCASE("a car that drives on, or has room ahead, does not wait") {
        noteWait(wait, false, ahead);
        CHECK(wait.steps == 0);
        noteWait(wait, true, ahead);
        noteWait(wait, true, Obstacle{.gap = kWaitGap + 0.1F, .center = ahead.center});
        CHECK(wait.steps == 0);
        noteWait(wait, true, ahead);
        noteWait(wait, true, std::nullopt);
        CHECK(wait.steps == 0);
        noteWait(wait, true, Obstacle{.gap = kNaN, .center = ahead.center});
        CHECK(wait.steps == 0);
    }
}

TEST_CASE("cornersOutside measures how far a car's front corners reach past its corridor") {
    // On its line, the sides are kGapSideMargin inside.
    CHECK(cornersOutside(0.0F, 0.0F) == doctest::Approx(-kGapSideMargin));
    // Off its line, either way.
    CHECK(cornersOutside(1.0F, 0.0F) == doctest::Approx(1.0F - kGapSideMargin));
    CHECK(cornersOutside(-1.0F, 0.0F) == doctest::Approx(1.0F - kGapSideMargin));
    // Turned: half a car ahead swings out by sin, half a car aside by cos.
    const float turn = 30.0F * kPi / 180.0F;
    CHECK(cornersOutside(0.0F, turn) ==
          doctest::Approx((kCarHalfSize.x * 0.5F) + (kCarHalfSize.y * std::cos(turn)) -
                          kGapCorridorHalfWidth));
    CHECK(cornersOutside(0.0F, kPi / 2.0F) ==
          doctest::Approx(kCarHalfSize.x - kGapCorridorHalfWidth));
    // Turned right around, it is as wide as on its line.
    CHECK(cornersOutside(0.0F, kPi) == doctest::Approx(-kGapSideMargin).epsilon(1e-4));
    CHECK(std::isnan(cornersOutside(kNaN, 0.0F)));
}
