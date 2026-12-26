#include "core/traffic/driver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace haganav::core {

namespace {

constexpr DriverCommand kHeldStop{.input = kHoldStop, .lateralError = 0.0F, .targetSpeed = 0.0F};

// True when the driver can trust the path: every point and every speed cap
// is a finite number. An infinite cap counts as broken, as it does in
// closestOnPath(), because the cap between two points would come out NaN.
bool isUsable(std::span<const PathPoint> path) {
    return std::ranges::all_of(
        path, [](const PathPoint& p) { return isFinite(p.point) && std::isfinite(p.maxSpeed); });
}

// The highest speed from which a car can still slow down to `endSpeed` in
// `room` meters, braking at kComfortBrake. It comes from the physics rule
// v^2 = u^2 + 2 * a * d.
float approachSpeed(float endSpeed, float room) {
    return std::sqrt((endSpeed * endSpeed) + (2.0F * kComfortBrake * std::max(room, 0.0F)));
}

// The wheel angle that drives the car along an arc through the point
// `lookAhead` meters along the path, in radians. Positive turns left.
float pursuitWheelAngle(const CarMotion& now, Vec2 position, std::span<const PathPoint> path,
                        const PathProjection& here, float speed) {
    const float lookAhead =
        std::clamp(kLookAheadBase + (kLookAheadPerSpeed * speed), kMinLookAhead, kMaxLookAhead);
    const Vec2 goal = pointAlongPath(path, here.distance + lookAhead);
    const Vec2 toGoal{goal.x - position.x, goal.y - position.y};

    // alpha: the angle from the car's nose to the goal. Positive when the
    // goal is to the left. atan2 of the "cross" and the "dot" with the nose
    // direction gives the angle with the right sign, from -pi to pi.
    const float noseX = std::cos(now.heading);
    const float noseY = std::sin(now.heading);
    const float alpha = std::atan2((noseX * toGoal.y) - (noseY * toGoal.x),
                                   (noseX * toGoal.x) + (noseY * toGoal.y));

    // Pure pursuit: the arc that leaves the car along its nose and passes
    // through the goal has a curvature of 2 * sin(alpha) / distance. The
    // look-ahead stands in for the straight-line distance to the goal. On a
    // gentle path the two are almost the same. The bicycle model turns at
    // a curvature of tan(wheel angle) / wheelbase, so this wheel angle
    // drives that arc.
    return std::atan(2.0F * kCarWheelbase * std::sin(alpha) / lookAhead);
}

// The steer input for a wheel angle. The wheel angle is positive for a left
// turn (counter-clockwise), like every angle in the game. But the steer
// input works the other way: steer +1 turns right (see stepCarMotion()). So
// the sign flips, and a goal on the left gives a negative steer. The car's
// largest wheel angle at this speed is maxSteerAngle(speed), so that is
// steer 1.
float steerFor(float wheelAngle, float speed) {
    return std::clamp(-wheelAngle / maxSteerAngle(speed), -1.0F, 1.0F);
}

// The highest speed at which the wheel still turns as far as `wheelAngle`,
// but no less than kMinTurnSpeed and no more than kCarTopSpeed.
// maxSteerAngle(v) = kCarMaxSteerAngle * fade / (fade + v). Solve that for
// v, and the speed is fade * (kCarMaxSteerAngle / angle - 1).
float steerReachSpeed(float wheelAngle) {
    const float angle = std::abs(wheelAngle);
    if (angle >= maxSteerAngle(kMinTurnSpeed)) {
        return kMinTurnSpeed; // too tight even at a crawl
    }
    if (!(angle > 0.0F)) {
        return kCarTopSpeed; // a straight wheel: any speed will do
    }
    // A tiny angle gives a huge speed, or even infinity. The min() keeps it
    // finite.
    return std::min(kCarTopSpeed, kCarSteerFadeSpeed * ((kCarMaxSteerAngle / angle) - 1.0F));
}

// The highest speed for a car `lateralError` meters off its line. See
// kOffLineSpeedGain. A car right on the line gets kCarTopSpeed.
float offLineSpeed(float lateralError) {
    const float error = std::abs(lateralError);
    if (!(error > kOffLineSpeedGain / (kCarTopSpeed - kMinTurnSpeed))) {
        return kCarTopSpeed; // so close that the limit would be above top speed
    }
    return kMinTurnSpeed + (kOffLineSpeedGain / error);
}

// The speed the car should go at right now. See drivePath() in the header.
float targetSpeed(std::span<const PathPoint> path, const PathProjection& here, float speed,
                  float stopDistance) {
    // The stop point first. Its margin makes the car stop a little short.
    float target = std::min(kCarTopSpeed, approachSpeed(0.0F, stopDistance - kStopMargin));
    target = std::min(target, std::max(here.maxSpeed, 0.0F));

    // The caps ahead, read from where the car will be kPlanAheadSeconds
    // from now. A car that rolls backward plans from where it is.
    const float planAhead = std::max(speed, 0.0F) * kPlanAheadSeconds;
    float along = 0.0F; // the distance along the path to point i
    for (std::size_t i = 1; i < path.size(); ++i) {
        const Vec2 step{path[i].point.x - path[i - 1].point.x,
                        path[i].point.y - path[i - 1].point.y};
        along += std::hypot(step.x, step.y);
        const float ahead = along - here.distance;
        if (ahead < 0.0F) {
            continue; // this point is behind the car
        }
        const float room = ahead - planAhead;
        // A car at `target` needs target^2 / (2 * kComfortBrake) meters to
        // stop. A point farther than that cannot ask for a lower target,
        // and nor can any point after it. So the loop can end here.
        if (room * 2.0F * kComfortBrake > target * target) {
            break;
        }
        target = std::min(target, approachSpeed(std::max(path[i].maxSpeed, 0.0F), room));
    }
    return target;
}

// The pedals that move the car from `speed` toward `target`, and the wheel.
// `pastStop` is true when the front bumper is already past the stop point.
DriveInput driveInput(float speed, float target, float steer, bool pastStop) {
    if (target < kHoldTargetSpeed && speed <= kCarStopSpeed) {
        // Stop and stay stopped. The brake pedal alone would drive a car
        // this slow backward, so press both: then the brake only brakes.
        // "<=" matches stepCarMotion(), which reverses at kCarStopSpeed and
        // below.
        return {.throttle = 1.0F, .brake = 1.0F, .steer = steer, .handbrake = 0.0F};
    }
    if (pastStop) {
        // The car is already past the point where it must stop. It is too
        // close to what is ahead, or over its stop line. The pedal below
        // eases off as the car slows: with a target of zero, it is less
        // than full under 2.8 m/s. Then the car would roll on for longer.
        // Here every bit of room counts, so brake fully. Once the car is
        // down to kCarStopSpeed, the held stop above takes over. That is a
        // full brake too, and it never drives the car backward.
        return {.throttle = 0.0F, .brake = 1.0F, .steer = steer, .handbrake = 0.0F};
    }
    // Only one of the two can be above zero: the gas needs the car to be
    // slower than the target, and the brake needs it to be faster.
    return {.throttle = std::clamp(kThrottleGain * (target - speed), 0.0F, 1.0F),
            .brake = std::clamp(kBrakeGain * (speed - target - kBrakeSlack), 0.0F, 1.0F),
            .steer = steer,
            .handbrake = 0.0F};
}

bool allFinite(const DriverCommand& command) {
    const DriveInput& input = command.input;
    return std::isfinite(input.throttle) && std::isfinite(input.brake) &&
           std::isfinite(input.steer) && std::isfinite(command.lateralError) &&
           std::isfinite(command.targetSpeed);
}

} // namespace

DriverCommand drivePath(const CarMotion& now, Vec2 position, std::span<const PathPoint> path,
                        float stopDistance, PathRange search) {
    // A NaN stop distance means "we do not know where to stop", so stop.
    // Infinity is fine: it means "no stop".
    if (!isFinite(now.velocity) || !std::isfinite(now.heading) || !isFinite(position) ||
        std::isnan(stopDistance) || !isUsable(path)) {
        return kHeldStop;
    }
    const std::optional<PathProjection> here = closestOnPath(path, position, search);
    if (!here) {
        return kHeldStop; // an empty path or search, or a path with no direction
    }

    const float speed = forwardSpeed(now.velocity, now.heading);
    const float wheelAngle = pursuitWheelAngle(now, position, path, *here, speed);
    const float steer = steerFor(wheelAngle, speed);
    const float target = std::min({targetSpeed(path, *here, speed, stopDistance),
                                   steerReachSpeed(wheelAngle), offLineSpeed(here->lateralError)});
    const DriverCommand command{.input = driveInput(speed, target, steer, stopDistance < 0.0F),
                                .lateralError = here->lateralError,
                                .targetSpeed = target};
    // A last safety net: a huge but finite input can still overflow a
    // float on the way. A held stop is always safe.
    return allFinite(command) ? command : kHeldStop;
}

float secondsAlongPath(std::span<const PathPoint> path, std::span<const float> stations,
                       PathRange range, float speed) {
    if (path.empty() || stations.size() != path.size() || !isUsable(path) ||
        !std::isfinite(range.from) || !std::isfinite(range.to) || !std::isfinite(speed)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    // Only the part on the path counts. So a wild range cannot ask for a huge
    // number of steps below.
    const float end = stations.back();
    const float from = std::clamp(range.from, 0.0F, end);
    const float length = std::clamp(range.to, 0.0F, end) - from;
    if (length <= 0.0F) {
        return 0.0F;
    }
    // Cut the stretch into short steps, about as long as the path's own.
    constexpr float kStepLength = 1.0F; // meters
    const auto count = static_cast<std::size_t>(std::ceil(length / kStepLength));
    const float step = length / static_cast<float>(count);

    // The speed cap at the end of each step. The walk goes along the path
    // once, so `next` never moves back.
    std::vector<float> limits(count);
    std::size_t next = 0;
    for (std::size_t k = 0; k < count; ++k) {
        const float at = from + (static_cast<float>(k + 1) * step);
        while (next + 1 < path.size() && stations[next] < at) {
            ++next;
        }
        limits[k] = std::clamp(path[next].maxSpeed, kMinTurnSpeed, kCarTopSpeed);
    }
    // From the end back: the car must already be slow enough to brake for
    // the caps that come after.
    for (std::size_t k = count - 1; k > 0; --k) {
        limits[k - 1] = std::min(limits[k - 1], approachSpeed(limits[k], step));
    }
    // From the start on: drive it. The rule v^2 = u^2 + 2 * a * d gives the
    // speed after each step. A car that is too fast now only slows down as
    // hard as it brakes.
    float seconds = 0.0F;
    float now = std::max(speed, 0.0F);
    for (const float limit : limits) {
        const float fastest = std::sqrt((now * now) + (2.0F * kCarEngineAcceleration * step));
        const float slowest =
            std::sqrt(std::max((now * now) - (2.0F * kComfortBrake * step), 0.0F));
        const float then = std::max(std::min(fastest, limit), slowest);
        seconds += 2.0F * step / (now + then); // at the average of the two speeds
        now = then;
    }
    return seconds;
}

} // namespace haganav::core
