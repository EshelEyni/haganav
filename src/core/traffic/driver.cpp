#include "core/traffic/driver.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

namespace haganav::core {

namespace {

// Both pedals down and the wheel straight. The brake wins over the gas, so
// the car brakes to a stop and stays there (see stepCarMotion()).
constexpr DriveInput kHoldStop{.throttle = 1.0F, .brake = 1.0F, .steer = 0.0F, .handbrake = 0.0F};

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

// The wheel, from -1 (full left) to +1 (full right), that drives the car
// along an arc through the point `lookAhead` meters along the path.
float pursuitSteer(const CarMotion& now, Vec2 position, std::span<const PathPoint> path,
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
    const float wheelAngle = std::atan(2.0F * kCarWheelbase * std::sin(alpha) / lookAhead);

    // This wheel angle is positive for a left turn (counter-clockwise), like
    // every angle in the game. But the steer input works the other way:
    // steer +1 turns right (see stepCarMotion()). So the sign flips, and a
    // goal on the left gives a negative steer. The car's largest wheel
    // angle at this speed is maxSteerAngle(speed), so that is steer 1.
    return std::clamp(-wheelAngle / maxSteerAngle(speed), -1.0F, 1.0F);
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
DriveInput driveInput(float speed, float target, float steer) {
    if (target < kHoldTargetSpeed && speed <= kCarStopSpeed) {
        // Stop and stay stopped. The brake pedal alone would drive a car
        // this slow backward, so press both: then the brake only brakes.
        // "<=" matches stepCarMotion(), which reverses at kCarStopSpeed and
        // below.
        return {.throttle = 1.0F, .brake = 1.0F, .steer = steer, .handbrake = 0.0F};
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
                        float stopDistance) {
    // A NaN stop distance means "we do not know where to stop", so stop.
    // Infinity is fine: it means "no stop".
    if (!isFinite(now.velocity) || !std::isfinite(now.heading) || !isFinite(position) ||
        std::isnan(stopDistance) || !isUsable(path)) {
        return kHeldStop;
    }
    const std::optional<PathProjection> here = closestOnPath(path, position);
    if (!here) {
        return kHeldStop; // an empty path, or one with no direction
    }

    const float speed = forwardSpeed(now.velocity, now.heading);
    const float steer = pursuitSteer(now, position, path, *here, speed);
    const float target = targetSpeed(path, *here, speed, stopDistance);
    const DriverCommand command{.input = driveInput(speed, target, steer),
                                .lateralError = here->lateralError,
                                .targetSpeed = target};
    // A last safety net: a huge but finite input can still overflow a
    // float on the way. A held stop is always safe.
    return allFinite(command) ? command : kHeldStop;
}

} // namespace haganav::core
