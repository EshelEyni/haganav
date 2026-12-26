#include "core/car.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/path.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// 50 km/h, a city street's limit, in meters per second.
constexpr float kCitySpeed = 13.9F;

// The gap between path points. The route code (a later issue) samples its
// paths about this often.
constexpr float kSpacing = 1.0F; // meters

int stepsFor(float seconds) {
    return static_cast<int>(std::lround(seconds / kStep));
}

// --- Building paths -------------------------------------------------------------

// A path that starts at `start`, with one point.
std::vector<PathPoint> startPath(Vec2 start, float maxSpeed) {
    return {{.point = start, .maxSpeed = maxSpeed}};
}

// The point where two pieces join belongs to both. It keeps the lower cap,
// so a corner's cap starts right where the corner starts.
void lowerLastCap(std::vector<PathPoint>& path, float maxSpeed) {
    path.back().maxSpeed = std::min(path.back().maxSpeed, maxSpeed);
}

// Adds a straight line from the path's last point to `to`.
void lineTo(std::vector<PathPoint>& path, Vec2 to, float maxSpeed) {
    lowerLastCap(path, maxSpeed);
    const Vec2 from = path.back().point;
    const float length = std::hypot(to.x - from.x, to.y - from.y);
    const int count = std::max(1, static_cast<int>(std::ceil(length / kSpacing)));
    for (int i = 1; i <= count; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(count);
        path.push_back({.point = lerp(from, to, t), .maxSpeed = maxSpeed});
    }
}

// Adds a circular arc that carries on from the path's last segment. It
// turns by `turn` radians: positive turns left, negative turns right.
void arcBy(std::vector<PathPoint>& path, float radius, float turn, float maxSpeed) {
    lowerLastCap(path, maxSpeed);
    const Vec2 end = path.back().point;
    const Vec2 before = path[path.size() - 2].point;
    const float heading = std::atan2(end.y - before.y, end.x - before.x);
    // The circle's center is to the left of the path for a left turn, and
    // to the right for a right turn.
    const float side = turn > 0.0F ? kPi / 2.0F : -kPi / 2.0F;
    const Vec2 center{end.x + (radius * std::cos(heading + side)),
                      end.y + (radius * std::sin(heading + side))};
    const float startAngle = std::atan2(end.y - center.y, end.x - center.x);
    const int count = std::max(1, static_cast<int>(std::ceil(std::abs(turn) * radius / kSpacing)));
    for (int i = 1; i <= count; ++i) {
        const float angle = startAngle + (turn * static_cast<float>(i) / static_cast<float>(count));
        path.push_back({.point = {center.x + (radius * std::cos(angle)),
                                  center.y + (radius * std::sin(angle))},
                        .maxSpeed = maxSpeed});
    }
}

// The cap a corner of this radius gets in the route code (a later issue):
// the speed that gives a sideways pull of 2.5 m/s^2.
float cornerCap(float radius) {
    return std::sqrt(2.5F * radius);
}

// --- The test car ---------------------------------------------------------------

// A car that drivePath() drives on open ground. Each step it calls
// stepCarMotion(), then moves and turns the car by the result, the way
// Box2D would. There is no Box2D here, so nothing can get in the way.
// It also watches the driver for things it must never do.
struct AiCar {
    CarMotion motion;
    Vec2 position;
    float slowestForward = 0.0F;     // the lowest forward speed so far
    bool brakeAloneWhenSlow = false; // the brake without the gas at or below kCarStopSpeed
    bool pulledHandbrake = false;

    AiCar(Vec2 start, float heading, float speed) : position(start) {
        motion.heading = heading;
        motion.velocity = {speed * std::cos(heading), speed * std::sin(heading)};
    }

    [[nodiscard]] float forward() const { return forwardSpeed(motion.velocity, motion.heading); }

    DriverCommand step(std::span<const PathPoint> path, float stopDistance = kInf) {
        const DriverCommand command = drivePath(motion, position, path, stopDistance);
        const DriveInput& input = command.input;
        if (input.brake > 0.0F && input.throttle <= 0.0F && forward() <= kCarStopSpeed) {
            brakeAloneWhenSlow = true;
        }
        if (input.handbrake != 0.0F) {
            pulledHandbrake = true;
        }
        motion = stepCarMotion(motion, input, true, kStep);
        position.x += motion.velocity.x * kStep;
        position.y += motion.velocity.y * kStep;
        motion.heading += motion.turnRate * kStep;
        slowestForward = std::min(slowestForward, forward());
        return command;
    }
};

// Where the car is on the path, after its last step.
PathProjection whereOnPath(std::span<const PathPoint> path, const AiCar& car) {
    const std::optional<PathProjection> here = closestOnPath(path, car.position);
    REQUIRE(here);
    return *here;
}

// The rules every run must keep: no reversing, no brake alone at a crawl
// (that would select reverse), and no handbrake.
void checkDrivingRules(const AiCar& car) {
    CHECK(car.slowestForward >= -0.1F);
    CHECK_FALSE(car.brakeAloneWhenSlow);
    CHECK_FALSE(car.pulledHandbrake);
}

// A held stop: both pedals, so the brake wins and never reverses.
void checkHeldStop(const DriverCommand& command) {
    CHECK(command.input.throttle > 0.0F);
    CHECK(command.input.brake == doctest::Approx(1.0F));
    CHECK(command.input.handbrake == 0.0F);
    CHECK(std::isfinite(command.input.steer));
    CHECK(std::isfinite(command.lateralError));
    CHECK(std::isfinite(command.targetSpeed));
}

} // namespace

// --- Single steps -----------------------------------------------------------------

TEST_CASE("drivePath steers right toward a path on the right, and left toward one on the left") {
    const AiCar car({0.0F, 0.0F}, 0.0F, 5.0F); // facing east
    std::vector<PathPoint> left = startPath({-10.0F, 2.0F}, kCitySpeed);
    lineTo(left, {50.0F, 2.0F}, kCitySpeed);
    std::vector<PathPoint> right = startPath({-10.0F, -2.0F}, kCitySpeed);
    lineTo(right, {50.0F, -2.0F}, kCitySpeed);

    const DriverCommand toLeft = drivePath(car.motion, car.position, left, kInf);
    CHECK(toLeft.input.steer < 0.0F);                     // steer -1 is full left
    CHECK(toLeft.lateralError == doctest::Approx(-2.0F)); // the car is right of the path

    const DriverCommand toRight = drivePath(car.motion, car.position, right, kInf);
    CHECK(toRight.input.steer > 0.0F);
    CHECK(toRight.lateralError == doctest::Approx(2.0F));
}

TEST_CASE("drivePath looks for the car only in its search") {
    // A hairpin: 30 m east, 3 m north, and 30 m back west. The car faces
    // east, 1.8 m north of the first leg. The way back is nearer: 1.2 m.
    const AiCar car({10.0F, 1.8F}, 0.0F, 5.0F);
    std::vector<PathPoint> hairpin = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(hairpin, {30.0F, 0.0F}, kCitySpeed);
    lineTo(hairpin, {30.0F, 3.0F}, kCitySpeed);
    lineTo(hairpin, {0.0F, 3.0F}, kCitySpeed);

    const DriverCommand whole = drivePath(car.motion, car.position, hairpin, kInf);
    CHECK(whole.lateralError == doctest::Approx(1.2F)); // on the way back

    // A search of the first leg keeps the car there. It steers right, back
    // toward that leg.
    const DriverCommand firstLeg =
        drivePath(car.motion, car.position, hairpin, kInf, {.from = 5.0F, .to = 15.0F});
    CHECK(firstLeg.lateralError == doctest::Approx(1.8F));
    CHECK(firstLeg.input.steer > 0.0F);

    // An empty search gives a held stop.
    checkHeldStop(drivePath(car.motion, car.position, hairpin, kInf, {.from = 5.0F, .to = 4.0F}));
}

TEST_CASE("drivePath slows down early for a lower cap ahead") {
    const AiCar car({0.0F, 0.0F}, 0.0F, 0.0F); // at rest, so no plan-ahead
    std::vector<PathPoint> path = startPath({-5.0F, 0.0F}, kCitySpeed);
    lineTo(path, {10.0F, 0.0F}, kCitySpeed);
    lineTo(path, {30.0F, 0.0F}, 5.0F); // the cap drops to 5 m/s 10 m ahead
    const DriverCommand command = drivePath(car.motion, car.position, path, kInf);
    // A car at this speed can brake to 5 m/s in 10 m at kComfortBrake.
    const float expected = std::sqrt((5.0F * 5.0F) + (2.0F * kComfortBrake * 10.0F));
    CHECK(command.targetSpeed == doctest::Approx(expected));
    CHECK(command.input.throttle > 0.0F);
}

TEST_CASE("drivePath never aims above top speed") {
    const AiCar car({0.0F, 0.0F}, 0.0F, 0.0F);
    // A cap far above what the car can do. (Caps must be finite.)
    constexpr float kHugeCap = 100.0F; // meters per second
    std::vector<PathPoint> path = startPath({-5.0F, 0.0F}, kHugeCap);
    lineTo(path, {100.0F, 0.0F}, kHugeCap);
    CHECK(drivePath(car.motion, car.position, path, kInf).targetSpeed ==
          doctest::Approx(kCarTopSpeed));
}

TEST_CASE("drivePath holds a stopped car at its stop with both pedals") {
    const AiCar car({0.0F, 0.0F}, 0.0F, 0.0F);
    std::vector<PathPoint> path = startPath({-5.0F, 0.0F}, kCitySpeed);
    lineTo(path, {100.0F, 0.0F}, kCitySpeed);
    checkHeldStop(drivePath(car.motion, car.position, path, 0.0F));
    checkHeldStop(drivePath(car.motion, car.position, path, -3.0F));
    // With no stop, it drives off with the gas alone.
    const DriverCommand go = drivePath(car.motion, car.position, path, kInf);
    CHECK(go.input.throttle > 0.0F);
    CHECK(go.input.brake == 0.0F);
}

TEST_CASE("drivePath gives a held stop for an empty path or NaN input") {
    const AiCar car({0.0F, 0.0F}, 0.0F, 5.0F);
    std::vector<PathPoint> path = startPath({-5.0F, 0.0F}, kCitySpeed);
    lineTo(path, {100.0F, 0.0F}, kCitySpeed);

    checkHeldStop(drivePath(car.motion, car.position, std::span<const PathPoint>{}, kInf));
    checkHeldStop(drivePath(car.motion, car.position, std::span(path).first(1), kInf));
    checkHeldStop(drivePath(car.motion, {kNaN, 0.0F}, path, kInf));
    checkHeldStop(drivePath(car.motion, car.position, path, kNaN));

    CarMotion badVelocity = car.motion;
    badVelocity.velocity.x = kNaN;
    checkHeldStop(drivePath(badVelocity, car.position, path, kInf));
    CarMotion badHeading = car.motion;
    badHeading.heading = kNaN;
    checkHeldStop(drivePath(badHeading, car.position, path, kInf));

    std::vector<PathPoint> badPoint = path;
    badPoint[3].point.y = kNaN;
    checkHeldStop(drivePath(car.motion, car.position, badPoint, kInf));
    std::vector<PathPoint> badCap = path;
    badCap[3].maxSpeed = kNaN;
    checkHeldStop(drivePath(car.motion, car.position, badCap, kInf));
}

TEST_CASE("drivePath gives a held stop for a path with an infinite cap") {
    // An infinite cap is broken input, like a NaN one. Between two caps the
    // path code would compute inf - inf, which is NaN.
    const AiCar car({0.0F, 0.0F}, 0.0F, 5.0F);
    std::vector<PathPoint> path = startPath({-5.0F, 0.0F}, kCitySpeed);
    lineTo(path, {100.0F, 0.0F}, kCitySpeed);
    path[3].maxSpeed = kInf;
    CHECK_FALSE(closestOnPath(path, car.position));
    checkHeldStop(drivePath(car.motion, car.position, path, kInf));

    // Every cap infinite: still a held stop, not a car that never stops.
    std::vector<PathPoint> uncapped = startPath({-5.0F, 0.0F}, kInf);
    lineTo(uncapped, {100.0F, 0.0F}, kInf);
    CHECK_FALSE(closestOnPath(uncapped, car.position));
    checkHeldStop(drivePath(car.motion, car.position, uncapped, kInf));
}

TEST_CASE("drivePath slows to a crawl for a turn its wheel cannot make") {
    // The car stands on its path, but faces east while the path runs north.
    // The arc to the goal needs more wheel than the car has even at
    // kMinTurnSpeed. The caps alone would allow the city speed.
    const AiCar car({0.0F, 0.0F}, 0.0F, 0.0F);
    std::vector<PathPoint> path = startPath({0.0F, -5.0F}, kCitySpeed);
    lineTo(path, {0.0F, 100.0F}, kCitySpeed);
    const DriverCommand command = drivePath(car.motion, car.position, path, kInf);
    CHECK(command.targetSpeed == doctest::Approx(kMinTurnSpeed));
    CHECK(command.input.steer == doctest::Approx(-1.0F)); // full left
    CHECK(command.input.throttle > 0.0F);
}

TEST_CASE("drivePath drives slowly while the car is off its line") {
    std::vector<PathPoint> path = startPath({-10.0F, 0.0F}, kCitySpeed);
    lineTo(path, {100.0F, 0.0F}, kCitySpeed);
    // At rest beside the path, facing along it. The wheel can make these
    // gentle arcs, so only the off-line rule slows the car.
    for (const float offset : {1.0F, -0.5F}) {
        CAPTURE(offset);
        const AiCar car({0.0F, offset}, 0.0F, 0.0F);
        const DriverCommand command = drivePath(car.motion, car.position, path, kInf);
        CHECK(command.targetSpeed ==
              doctest::Approx(kMinTurnSpeed + (kOffLineSpeedGain / std::abs(offset))));
    }
    // On the line, the cap rules.
    const AiCar onLine({0.0F, 0.0F}, 0.0F, 0.0F);
    CHECK(drivePath(onLine.motion, onLine.position, path, kInf).targetSpeed ==
          doctest::Approx(kCitySpeed));
}

// --- Driving runs -----------------------------------------------------------------
// Each run drives the car at 60 Hz with stepCarMotion(), as the game does.

TEST_CASE("on a straight path the car gets up to speed and onto the line") {
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {200.0F, 0.0F}, kCitySpeed);

    // Start 0.5 m to the left of the path, then 0.5 m to the right.
    for (const float offset : {0.5F, -0.5F}) {
        CAPTURE(offset);
        AiCar car({0.0F, offset}, 0.0F, 0.0F);
        float fastest = 0.0F;
        float worstError = 0.0F; // after the first 3 s
        for (int i = 1; i <= stepsFor(12.0F); ++i) {
            car.step(path);
            fastest = std::max(fastest, car.forward());
            if (i > stepsFor(3.0F)) {
                worstError = std::max(worstError, std::abs(whereOnPath(path, car).lateralError));
            }
        }
        CHECK(fastest >= 13.0F);
        CHECK(fastest <= kCitySpeed + 0.1F);
        // A lane beside parked cars leaves only about 0.22 m on each side.
        CHECK(worstError < 0.1F);
        checkDrivingRules(car);
    }
}

TEST_CASE("on a gentle bend the car stays close to the path") {
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {30.0F, 0.0F}, kCitySpeed);
    arcBy(path, 60.0F, kPi / 2.0F, kCitySpeed); // a quarter circle to the left
    lineTo(path, {90.0F, 120.0F}, kCitySpeed);

    AiCar car({0.0F, 0.0F}, 0.0F, kCitySpeed);
    float worstError = 0.0F;
    for (int i = 0; i < stepsFor(12.0F); ++i) {
        car.step(path);
        worstError = std::max(worstError, std::abs(whereOnPath(path, car).lateralError));
    }
    // The car got round the bend and onto the straight after it.
    CHECK(whereOnPath(path, car).distance > 30.0F + (60.0F * kPi / 2.0F) + 10.0F);
    CHECK(worstError < 0.25F);
    checkDrivingRules(car);
}

TEST_CASE("at a sharp corner the car slows to the corner's cap and keeps to the path") {
    const float radius = 8.0F;
    const float cap = cornerCap(radius);
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {60.0F, 0.0F}, kCitySpeed);
    const float cornerStart = pathLength(path);
    arcBy(path, radius, -kPi / 2.0F, cap); // a quarter circle to the right
    const float cornerEnd = pathLength(path);
    lineTo(path, {60.0F + radius, -radius - 60.0F}, kCitySpeed);

    AiCar car({0.0F, 0.0F}, 0.0F, 0.0F);
    float worstError = 0.0F;
    float slowestInCorner = kInf;
    float fastestInCorner = 0.0F;
    for (int i = 0; i < stepsFor(14.0F); ++i) {
        car.step(path);
        const PathProjection here = whereOnPath(path, car);
        worstError = std::max(worstError, std::abs(here.lateralError));
        if (here.distance >= cornerStart && here.distance <= cornerEnd) {
            slowestInCorner = std::min(slowestInCorner, car.forward());
            fastestInCorner = std::max(fastestInCorner, car.forward());
        }
    }
    // The car went all the way round.
    CHECK(whereOnPath(path, car).distance > cornerEnd + 20.0F);
    CHECK(fastestInCorner <= cap + 0.5F);
    CHECK(slowestInCorner >= cap - 0.5F);
    CHECK(worstError < 1.0F);
    checkDrivingRules(car);
}

TEST_CASE("through an S-bend the car keeps to the path") {
    const float radius = 20.0F;
    const float cap = cornerCap(radius);
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {30.0F, 0.0F}, kCitySpeed);
    arcBy(path, radius, kPi / 2.0F, cap);  // left, now facing north
    arcBy(path, radius, -kPi / 2.0F, cap); // right, facing east again
    const float bendEnd = pathLength(path);
    lineTo(path, {30.0F + (2.0F * radius) + 60.0F, 2.0F * radius}, kCitySpeed);

    AiCar car({0.0F, 0.0F}, 0.0F, 0.0F);
    float worstError = 0.0F;
    for (int i = 0; i < stepsFor(16.0F); ++i) {
        car.step(path);
        worstError = std::max(worstError, std::abs(whereOnPath(path, car).lateralError));
    }
    CHECK(whereOnPath(path, car).distance > bendEnd + 10.0F);
    CHECK(worstError < 1.0F);
    checkDrivingRules(car);
}

TEST_CASE("the car stops just before a stop point and stays there") {
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {200.0F, 0.0F}, kCitySpeed);

    // Once from rest, and once from the city speed.
    for (const float startSpeed : {0.0F, kCitySpeed}) {
        CAPTURE(startSpeed);
        AiCar car({0.0F, 0.0F}, 0.0F, startSpeed);
        // The stop point is 50 m ahead of the front bumper, along the path.
        const float stopAt = kCarHalfSize.x + 50.0F;
        // The bumper's gap to the stop point, along the path.
        const auto gap = [&] {
            return stopAt - (whereOnPath(path, car).distance + kCarHalfSize.x);
        };

        int stoppedAt = -1;
        for (int i = 0; i < stepsFor(20.0F) && stoppedAt < 0; ++i) {
            car.step(path, gap());
            if (std::hypot(car.motion.velocity.x, car.motion.velocity.y) < 0.001F) {
                stoppedAt = i;
            }
        }
        REQUIRE(stoppedAt > 0);
        const float stopGap = gap();
        CHECK(stopGap >= 0.0F);
        CHECK(stopGap <= 1.0F);

        // It stays still for 5 s.
        const Vec2 stoppedPosition = car.position;
        for (int i = 0; i < stepsFor(5.0F); ++i) {
            const DriverCommand command = car.step(path, gap());
            CHECK(command.input.throttle > 0.0F); // both pedals: a held stop
            CHECK(command.input.brake > 0.0F);
        }
        CHECK(car.position.x == doctest::Approx(stoppedPosition.x));
        CHECK(car.position.y == doctest::Approx(stoppedPosition.y));
        checkDrivingRules(car);
    }
}

TEST_CASE("a slow car past its stop point keeps the brake fully down until it stops") {
    // The traffic's stop distance is the gap ahead minus kStandstillGap
    // (2.5 m, gap.hpp). So a car 2 m behind something gets -0.5 m: it is
    // already past its stop point. With a target of zero, the usual brake
    // pedal is less than full below 2.8 m/s, and it eases off as the car
    // slows. Then the car would roll on toward what is ahead.
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {200.0F, 0.0F}, kCitySpeed);

    for (const float startSpeed : {2.5F, 1.0F}) {
        CAPTURE(startSpeed);
        AiCar car({0.0F, 0.0F}, 0.0F, startSpeed);
        const float startAlong = whereOnPath(path, car).distance;
        // The stop point is 0.5 m behind the front bumper's start.
        const float stopAt = startAlong + kCarHalfSize.x - 0.5F;
        const auto stopDistance = [&] {
            return stopAt - (whereOnPath(path, car).distance + kCarHalfSize.x);
        };
        const auto moving = [&car] {
            return std::hypot(car.motion.velocity.x, car.motion.velocity.y) >= 0.001F;
        };

        for (int i = 0; i < stepsFor(1.0F) && moving(); ++i) {
            const bool rolling = car.forward() > kCarStopSpeed;
            const DriverCommand command = car.step(path, stopDistance());
            if (rolling) {
                // The brake fully down, and no gas.
                CHECK(command.input.brake == 1.0F);
                CHECK(command.input.throttle == 0.0F);
            } else {
                // Both pedals: the brake is still fully down, and the car
                // never backs up.
                checkHeldStop(command);
            }
        }
        CHECK_FALSE(moving());

        // A full brake stops the car in v^2 / (2 * kCarBrakeDeceleration):
        // 0.22 m from 2.5 m/s. One step's roll is the slack. The eased pedal
        // takes about twice as far.
        const float rolled = whereOnPath(path, car).distance - startAlong;
        const float fullBrakeRoll =
            (startSpeed * startSpeed / (2.0F * kCarBrakeDeceleration)) + (startSpeed * kStep);
        CHECK(rolled <= fullBrakeRoll);
        checkDrivingRules(car);
    }
}

TEST_CASE("a car that starts 1 m off its line gets back on it before it speeds up") {
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {200.0F, 0.0F}, kCitySpeed);
    AiCar car({0.0F, 1.0F}, 0.0F, 0.0F);
    // The speed over the off-line limit, while the car is at least 0.2 m
    // off. (Closer in, the limit is 7 m/s or more, and the pedals take a
    // moment to follow it.)
    float worstOverLimit = -kInf;
    for (int i = 0; i < stepsFor(12.0F); ++i) {
        const float error = std::abs(whereOnPath(path, car).lateralError);
        if (error >= 0.2F) {
            const float limit = kMinTurnSpeed + (kOffLineSpeedGain / error);
            worstOverLimit = std::max(worstOverLimit, car.forward() - limit);
        }
        car.step(path);
    }
    MESSAGE("the speed passed the off-line limit by at most " << worstOverLimit << " m/s");
    CHECK(worstOverLimit <= 0.5F);
    CHECK(std::abs(whereOnPath(path, car).lateralError) < 0.05F);
    CHECK(car.forward() > kCitySpeed - 0.5F);
    checkDrivingRules(car);
}

TEST_CASE("at a corner tighter than its wheel can make, the car slows down and keeps close") {
    // A 90 degree right corner of radius 3 m, like a right turn at a
    // junction of two small streets. Its cap is 3 m/s, as the route code
    // would give it. But even at rest the car cannot turn tighter than about
    // 3.7 m, and at 3 m/s its wheel only makes about 5.5 m.
    const float radius = 3.0F;
    const float cap = 3.0F;
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {60.0F, 0.0F}, kCitySpeed);
    const float cornerStart = pathLength(path);
    arcBy(path, radius, -kPi / 2.0F, cap);
    const float cornerEnd = pathLength(path);
    lineTo(path, {60.0F + radius, -radius - 60.0F}, kCitySpeed);

    AiCar car({0.0F, 0.0F}, 0.0F, kCitySpeed);
    float worstError = 0.0F;
    float worstErrorAfter = 0.0F; // more than 10 m past the corner
    float slowestInCorner = kInf;
    for (int i = 0; i < stepsFor(16.0F); ++i) {
        car.step(path);
        const PathProjection here = whereOnPath(path, car);
        worstError = std::max(worstError, std::abs(here.lateralError));
        if (here.distance >= cornerStart && here.distance <= cornerEnd) {
            slowestInCorner = std::min(slowestInCorner, car.forward());
        }
        if (here.distance > cornerEnd + 10.0F) {
            worstErrorAfter = std::max(worstErrorAfter, std::abs(here.lateralError));
        }
    }
    MESSAGE("slowest in the corner " << slowestInCorner << " m/s; worst error " << worstError
                                     << " m, " << worstErrorAfter << " m from 10 m past it");
    CHECK(whereOnPath(path, car).distance > cornerEnd + 20.0F); // it went round
    CHECK(slowestInCorner <= kMinTurnSpeed + 0.5F);             // below the 3 m/s cap
    CHECK(slowestInCorner >= kMinTurnSpeed - 0.5F);
    CHECK(worstError < 1.0F);
    CHECK(worstErrorAfter < 0.3F);
    checkDrivingRules(car);
}

TEST_CASE("secondsAlongPath counts with the engine, the speed caps and the brake") {
    std::vector<PathPoint> street = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(street, {60.0F, 0.0F}, kCitySpeed);
    const std::vector<float> stations = pathStations(street);
    const PathRange stretch{.from = 10.0F, .to = 40.0F};

    // At the cap already: 30 m at 13.9 m/s.
    const float cruising = secondsAlongPath(street, stations, stretch, kCitySpeed);
    CHECK(cruising == doctest::Approx(30.0F / kCitySpeed).epsilon(0.01));
    // From a stop it takes longer, but far less than at a crawl.
    const float fromStop = secondsAlongPath(street, stations, stretch, 0.0F);
    CHECK(fromStop > cruising + 0.4F);
    CHECK(fromStop < 3.5F);

    // A ring with a cap of 5 m/s holds the car to that speed.
    std::vector<PathPoint> ring = startPath({0.0F, 0.0F}, 5.0F);
    lineTo(ring, {60.0F, 0.0F}, 5.0F);
    CHECK(secondsAlongPath(ring, pathStations(ring), stretch, 5.0F) ==
          doctest::Approx(6.0F).epsilon(0.01));
    // A car that comes to it too fast brakes first. So it is there sooner
    // than one that drives at the cap, but it does not slow down at once.
    const float tooFast = secondsAlongPath(ring, pathStations(ring), stretch, kCitySpeed);
    CHECK(tooFast < 4.5F);
    CHECK(tooFast > cruising);

    // A lower cap at the end of the stretch slows the car down before it.
    std::vector<PathPoint> toRing = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(toRing, {40.0F, 0.0F}, kCitySpeed);
    lineTo(toRing, {60.0F, 0.0F}, 5.0F);
    CHECK(secondsAlongPath(toRing, pathStations(toRing), stretch, kCitySpeed) > cruising + 0.4F);
}

TEST_CASE("a car that drives its path is never much sooner than secondsAlongPath says") {
    // A straight street, then a slow part. The car starts from a stop.
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {30.0F, 0.0F}, kCitySpeed);
    lineTo(path, {60.0F, 0.0F}, 5.0F);
    const float guess =
        secondsAlongPath(path, pathStations(path), {.from = 0.0F, .to = 45.0F}, 0.0F);
    AiCar car({0.0F, 0.0F}, 0.0F, 0.0F);
    int steps = 0;
    while (car.position.x < 45.0F && steps < stepsFor(30.0F)) {
        car.step(path);
        ++steps;
    }
    const float real = static_cast<float>(steps) * kStep;
    CAPTURE(guess);
    CAPTURE(real);
    CHECK(real > guess - 0.2F);
    CHECK(real < guess + 2.0F);
}

TEST_CASE("secondsAlongPath gives 0 for an empty stretch, and NaN for bad input") {
    std::vector<PathPoint> path = startPath({0.0F, 0.0F}, kCitySpeed);
    lineTo(path, {20.0F, 0.0F}, kCitySpeed);
    const std::vector<float> stations = pathStations(path);
    CHECK(secondsAlongPath(path, stations, {.from = 5.0F, .to = 5.0F}, 3.0F) == 0.0F);
    CHECK(secondsAlongPath(path, stations, {.from = 5.0F, .to = 2.0F}, 3.0F) == 0.0F);
    // Only the 20 m of the path count.
    CHECK(secondsAlongPath(path, stations, {.from = -1e30F, .to = 1e30F}, 3.0F) ==
          secondsAlongPath(path, stations, {.from = 0.0F, .to = 20.0F}, 3.0F));
    CHECK(secondsAlongPath(path, stations, {.from = 1e30F, .to = 2e30F}, 3.0F) == 0.0F);
    CHECK(std::isnan(secondsAlongPath({}, {}, {.from = 0.0F, .to = 5.0F}, 3.0F)));
    CHECK(std::isnan(secondsAlongPath(path, {}, {.from = 0.0F, .to = 5.0F}, 3.0F)));
    CHECK(std::isnan(secondsAlongPath(path, stations, {}, 3.0F)));
    CHECK(std::isnan(secondsAlongPath(path, stations, {.from = 0.0F, .to = 5.0F}, kNaN)));
}
