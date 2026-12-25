#include "core/car.hpp"
#include "core/fixed_timestep.hpp"
#include "core/math.hpp"
#include "core/traffic/detour.hpp"
#include "core/traffic/driver.hpp"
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

// A straight path east along y = 0, from x = 0 to x = 100, a point every
// meter, like a lane path.
std::vector<PathPoint> straightPath() {
    std::vector<PathPoint> path;
    for (int x = 0; x <= 100; ++x) {
        path.push_back({.point = {static_cast<float>(x), 0.0F}, .maxSpeed = 10.0F});
    }
    return path;
}

// East along y = 0 to x = 20, then a quarter turn left on a circle of
// `radius`, then north. Points about a meter apart.
std::vector<PathPoint> turningPath(float radius) {
    std::vector<PathPoint> path;
    for (int x = 0; x < 20; ++x) {
        path.push_back({.point = {static_cast<float>(x), 0.0F}, .maxSpeed = 10.0F});
    }
    const int arcPoints = std::max(2, static_cast<int>(radius * kPi / 2.0F));
    for (int k = 0; k < arcPoints; ++k) {
        const float angle = (kPi / 2.0F) * static_cast<float>(k) / static_cast<float>(arcPoints);
        path.push_back(
            {.point = {20.0F + (radius * std::sin(angle)), radius - (radius * std::cos(angle))},
             .maxSpeed = 5.0F});
    }
    for (int y = 0; y <= 40; ++y) {
        path.push_back(
            {.point = {20.0F + radius, radius + static_cast<float>(y)}, .maxSpeed = 10.0F});
    }
    return path;
}

// A pass shape on the straight path: out by 2 m from x = 20 to 26, back in
// from x = 40 to 48.
constexpr OffsetShape kPass{.start = 20.0F,
                            .startOffset = 0.0F,
                            .riseEnd = 26.0F,
                            .offset = 2.0F,
                            .fallStart = 40.0F,
                            .end = 48.0F};

} // namespace

TEST_CASE("offsetAt rises in a smooth S, holds, and falls back to 0") {
    CHECK(offsetAt(kPass, 0.0F) == 0.0F);
    CHECK(offsetAt(kPass, 20.0F) == 0.0F);
    // Halfway up the S, it is halfway out.
    CHECK(offsetAt(kPass, 23.0F) == doctest::Approx(1.0F));
    // The S starts and ends flat: a tenth of the way in, it is out by only
    // 3 percent of the way (3t^2 - 2t^3).
    CHECK(offsetAt(kPass, 20.6F) == doctest::Approx(2.0F * 0.028F).epsilon(0.01));
    CHECK(offsetAt(kPass, 26.0F) == 2.0F);
    CHECK(offsetAt(kPass, 33.0F) == 2.0F);
    CHECK(offsetAt(kPass, 44.0F) == doctest::Approx(1.0F));
    CHECK(offsetAt(kPass, 48.0F) == 0.0F);
    CHECK(offsetAt(kPass, 90.0F) == 0.0F);

    // A rejoin starts out at its offset, with no rise at all.
    const OffsetShape rejoin = rejoinShape(10.0F, -2.5F, 4.0F);
    CHECK(offsetAt(rejoin, 0.0F) == -2.5F);
    CHECK(offsetAt(rejoin, 10.0F) == -2.5F);
    CHECK(offsetAt(rejoin, 14.0F) == -2.5F);
    CHECK(offsetAt(rejoin, rejoin.end) == 0.0F);
}

TEST_CASE("offsetPath moves each point to the left by the offset, and caps the speed") {
    const std::vector<PathPoint> path = straightPath();
    const std::vector<PathPoint> moved = offsetPath(path, kPass);
    REQUIRE(moved.size() == path.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
        const float x = path[i].point.x;
        // East is the direction, so the left is north: +y.
        CHECK(moved[i].point.x == doctest::Approx(x));
        CHECK(moved[i].point.y == doctest::Approx(offsetAt(kPass, x)));
        const bool onDetour = x >= kPass.start && x <= kPass.end;
        CHECK(moved[i].maxSpeed == (onDetour ? kDetourSpeed : 10.0F));
    }

    // To the right, the offset is below zero.
    OffsetShape right = kPass;
    right.offset = -2.0F;
    CHECK(offsetPath(path, right)[30].point.y == doctest::Approx(-2.0F));
}

TEST_CASE("offsetPath moves points out along a bend, but refuses a fold on its inside") {
    const std::vector<PathPoint> path = turningPath(10.0F);
    const OffsetShape wide{.start = 5.0F,
                           .startOffset = 0.0F,
                           .riseEnd = 12.0F,
                           .offset = 3.0F,
                           .fallStart = 45.0F,
                           .end = 52.0F};
    // 3 m to the left is the inside of this left bend. The bend's circle is
    // 10 m across, so the moved path still bends on a 7 m circle.
    const std::vector<PathPoint> inside = offsetPath(path, wide);
    REQUIRE(inside.size() == path.size());
    const std::vector<float> stations = pathStations(path);
    for (std::size_t i = 0; i < path.size(); ++i) {
        const float off = offsetAt(wide, stations[i]);
        CHECK(
            std::hypot(inside[i].point.x - path[i].point.x, inside[i].point.y - path[i].point.y) ==
            doctest::Approx(std::abs(off)).epsilon(0.02));
    }
    // On a 2 m circle, a point 3 m inside lies past the circle's center:
    // the moved path would fold over itself.
    CHECK(offsetPath(turningPath(2.0F), wide).empty());
    // Outward is fine on any bend.
    OffsetShape outward = wide;
    outward.offset = -3.0F;
    CHECK(offsetPath(turningPath(2.0F), outward).size() == turningPath(2.0F).size());
}

TEST_CASE("offsetPath gives an empty path for a path it cannot move") {
    CHECK(offsetPath({}, kPass).empty());
    const std::vector<PathPoint> one{{.point = {0.0F, 0.0F}, .maxSpeed = 10.0F}};
    CHECK(offsetPath(one, kPass).empty());
    const std::vector<PathPoint> same{{.point = {1.0F, 1.0F}, .maxSpeed = 10.0F},
                                      {.point = {1.0F, 1.0F}, .maxSpeed = 10.0F}};
    CHECK(offsetPath(same, kPass).empty());
}

TEST_CASE("extentOnPath finds where a car stands, seen from the path") {
    const std::vector<PathPoint> path = straightPath();
    // A car at x = 40, 0.5 m left of the path, facing along it.
    const std::optional<PathExtent> along =
        extentOnPath(path, {{40.0F, 0.5F}, kCarHalfSize, 0.0F}, {.from = 0.0F, .to = 100.0F});
    REQUIRE(along);
    CHECK(along->near == doctest::Approx(40.0F - kCarHalfSize.x));
    CHECK(along->far == doctest::Approx(40.0F + kCarHalfSize.x));
    CHECK(along->left == doctest::Approx(0.5F + kCarHalfSize.y));
    CHECK(along->right == doctest::Approx(0.5F - kCarHalfSize.y));
    // The same car across the path: it is long to the sides, and short
    // along the path.
    const std::optional<PathExtent> across =
        extentOnPath(path, {{40.0F, 0.0F}, kCarHalfSize, kPi / 2.0F}, {.from = 0.0F, .to = 100.0F});
    REQUIRE(across);
    CHECK(across->far - across->near == doctest::Approx(2.0F * kCarHalfSize.y));
    CHECK(across->left == doctest::Approx(kCarHalfSize.x));
    CHECK(across->right == doctest::Approx(-kCarHalfSize.x));
    // No path, no extent.
    CHECK_FALSE(extentOnPath({}, {{40.0F, 0.0F}, kCarHalfSize, 0.0F}, {}));

    const PathExtent both = merged(*along, *across);
    CHECK(both.near == along->near);
    CHECK(both.far == along->far);
    CHECK(both.left == across->left);
    CHECK(both.right == across->right);
}

TEST_CASE("passOffsets tries the nearest side first, and never past kMaxDetourOffset") {
    const float clear = kCarHalfSize.y + kDetourSideGap;
    // A car in the middle of the lane: both sides are as near, so left is
    // first.
    const std::vector<float> middle =
        passOffsets({.near = 40.0F, .far = 44.4F, .right = -0.9F, .left = 0.9F}, 0.0F);
    REQUIRE(middle.size() == 4);
    CHECK(middle[0] == doctest::Approx(0.9F + clear));
    CHECK(middle[1] == doctest::Approx(-0.9F - clear));
    CHECK(middle[2] == doctest::Approx(0.9F + clear + kDetourExtraOffset));
    CHECK(middle[3] == doctest::Approx(-0.9F - clear - kDetourExtraOffset));

    // A car that sticks into the lane from the right: a small move left.
    const std::vector<float> fromRight =
        passOffsets({.near = 40.0F, .far = 44.4F, .right = -2.5F, .left = -0.7F}, 0.0F);
    REQUIRE_FALSE(fromRight.empty());
    CHECK(fromRight.front() == doctest::Approx(-0.7F + clear));

    // A car across the lane, far to the left: only the right side is near
    // enough.
    const std::vector<float> wide =
        passOffsets({.near = 40.0F, .far = 42.0F, .right = -1.0F, .left = 4.0F}, 0.0F);
    REQUIRE(wide.size() == 2);
    CHECK(wide[0] == doctest::Approx(-1.0F - clear));
    CHECK(wide[1] == doctest::Approx(-1.0F - clear - kDetourExtraOffset));
    for (const float offset : wide) {
        CHECK(std::abs(offset) <= kMaxDetourOffset);
    }
}

TEST_CASE("passOffsets lets a car that is clear of the still car already stay where it is") {
    const float clear = kCarHalfSize.y + kDetourSideGap;
    const PathExtent still{.near = 40.0F, .far = 44.4F, .right = -0.2F, .left = 3.8F};
    // A push left this car 2 m to the right of its line. Its side is 0.9 m
    // from the still car: it may drive straight on.
    const std::vector<float> pushed = passOffsets(still, -2.0F);
    REQUIRE(pushed.size() == 3);
    CHECK(pushed[0] == -2.0F);
    // Then the least move: in to the least offset, and out by 1 m more.
    CHECK(pushed[1] == doctest::Approx(-0.2F - clear));
    CHECK(pushed[2] == doctest::Approx(-0.2F - clear - kDetourExtraOffset));

    // A car 1 m to the right is not clear yet. It must move out.
    const std::vector<float> notYet = passOffsets(still, -1.0F);
    REQUIRE_FALSE(notYet.empty());
    CHECK(notYet[0] == doctest::Approx(-0.2F - clear));
}

TEST_CASE("passShape is out before the still car and back in after it") {
    const PathExtent still{.near = 40.0F, .far = 44.4F, .right = -0.9F, .left = 0.9F};
    const float offset = 2.2F;
    const OffsetShape shape = passShape(still, offset, 30.0F, 0.0F);
    // The car's front bumper reaches the still car just as it is all the
    // way out.
    CHECK(shape.riseEnd + kCarHalfSize.x == doctest::Approx(still.near));
    CHECK(shape.riseEnd - shape.start == doctest::Approx(detourRoom(offset)));
    // Its rear bumper is kDetourPastGap past the still car before it pulls
    // back in.
    CHECK(shape.fallStart - kCarHalfSize.x == doctest::Approx(still.far + kDetourPastGap));
    CHECK(shape.end > shape.fallStart);
    CHECK(shape.offset == offset);
    CHECK(shape.startOffset == 0.0F);
    // More offset needs more room.
    CHECK(detourRoom(3.0F) > detourRoom(2.0F));
    CHECK(detourRoom(-3.0F) == detourRoom(3.0F));

    // A car 1 m to the left of its line steers out from there. It needs
    // the room for the rest of the way only.
    const OffsetShape fromLeft = passShape(still, offset, 30.0F, 1.0F);
    CHECK(fromLeft.startOffset == 1.0F);
    CHECK(fromLeft.riseEnd - fromLeft.start == doctest::Approx(detourRoom(offset - 1.0F)));
    CHECK(offsetAt(fromLeft, 30.0F) == 1.0F);

    // A car out by the offset already drives straight on from where it
    // is, even with its nose beside the still car.
    const OffsetShape flat = passShape(still, -2.0F, 39.0F, -2.0F);
    CHECK(flat.start == 39.0F);
    CHECK(flat.riseEnd == 39.0F);
    CHECK(offsetAt(flat, 39.0F) == -2.0F);
    CHECK(offsetAt(flat, flat.fallStart) == -2.0F);
    CHECK(offsetAt(flat, flat.end) == 0.0F);
}

TEST_CASE("sweptBoxes follows a car that drives along its path") {
    const std::vector<PathPoint> path = straightPath();
    const std::vector<TurnedBox> boxes =
        sweptBoxes(path, {10.0F, 0.0F}, 0.0F, {.from = 5.0F, .to = 15.0F}, 4.0F);
    // The first box is the car as it stands. Then there is one every
    // kSweepStep.
    REQUIRE(boxes.size() == 1 + static_cast<std::size_t>(4.0F / kSweepStep));
    for (std::size_t k = 0; k < boxes.size(); ++k) {
        CHECK(boxes[k].center.x == doctest::Approx(10.0F + (kSweepStep * static_cast<float>(k))));
        CHECK(boxes[k].center.y == doctest::Approx(0.0F));
        CHECK(boxes[k].heading == doctest::Approx(0.0F));
        CHECK(boxes[k].halfSize.x == kCarHalfSize.x);
        CHECK(boxes[k].halfSize.y == kCarHalfSize.y);
    }
    // With no path to follow, there is only the car itself.
    CHECK(sweptBoxes({}, {10.0F, 0.0F}, 0.0F, {.from = 5.0F, .to = 15.0F}, 4.0F).size() == 1);
}

TEST_CASE("sweptBoxes shows a car that points away from its path swing out before it turns back") {
    // A car 2 m left of the path, its nose 35 degrees farther left. It
    // cannot turn on the spot, so it drives on out while it turns back.
    const std::vector<PathPoint> path = straightPath();
    const float away = 35.0F * kPi / 180.0F;
    const std::vector<TurnedBox> boxes =
        sweptBoxes(path, {10.0F, 2.0F}, away, {.from = 5.0F, .to = 15.0F}, 20.0F);
    const float maxTurn = std::tan(maxSteerAngle(kMinTurnSpeed)) / kCarWheelbase * kSweepStep;
    float farthest = 0.0F;
    for (std::size_t k = 1; k < boxes.size(); ++k) {
        farthest = std::max(farthest, boxes[k].center.y);
        // The wheel turns no farther than it can at the slowest turn speed.
        CHECK(std::abs(boxes[k].heading - boxes[k - 1].heading) <= maxTurn + 1e-5F);
    }
    CHECK(farthest > 2.5F);
    // By the end it is back near the path, and faces along it.
    CHECK(std::abs(boxes.back().center.y) < 0.5F);
    CHECK(std::abs(boxes.back().heading) < 0.2F);
}

TEST_CASE("sweptBoxes swings about as wide in a tight turn as the real car") {
    // A corner far too tight for the car, driven at the speed of a detour.
    // Both the sweep and the car go wide there. The sweep once used the wheel
    // lock of a car that stands still. A moving car has less lock, so it went
    // much wider than the sweep said (#277).
    std::vector<PathPoint> path = turningPath(1.0F);
    for (PathPoint& point : path) {
        point.maxSpeed = kDetourSpeed;
    }
    const Vec2 start{10.0F, 0.0F};
    const PathRange search{.from = 5.0F, .to = 15.0F};
    // How far each of them strays from the path.
    const auto strays = [&path](Vec2 position) {
        const std::optional<PathProjection> here = closestOnPath(path, position);
        REQUIRE(here);
        return std::abs(here->lateralError);
    };
    float sweepStrays = 0.0F;
    for (const TurnedBox& box : sweptBoxes(path, start, 0.0F, search, 25.0F)) {
        sweepStrays = std::max(sweepStrays, strays(box.center));
    }

    constexpr float kNeverStops = std::numeric_limits<float>::infinity();
    constexpr float kStep = 1.0F / static_cast<float>(kSimHz);
    CarMotion car{.velocity = {kDetourSpeed, 0.0F}, .heading = 0.0F};
    Vec2 position = start;
    float carStrays = 0.0F;
    for (int step = 0; step < 10 * kSimHz; ++step) {
        const DriverCommand command = drivePath(car, position, path, kNeverStops, {});
        car = stepCarMotion(car, command.input, true, kStep);
        position = {position.x + (car.velocity.x * kStep), position.y + (car.velocity.y * kStep)};
        car.heading += car.turnRate * kStep; // in the game, Box2D turns the body
        carStrays = std::max(carStrays, strays(position));
    }
    MESSAGE("the sweep strays " << sweepStrays << " m, the car " << carStrays << " m");
    CHECK(carStrays > 0.5F); // the turn is tight enough to matter
    CHECK(std::abs(carStrays - sweepStrays) < 0.3F);
}
