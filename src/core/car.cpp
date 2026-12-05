#include "core/car.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core {

namespace {

// Moves `value` toward `target` by at most `maxStep`, and never past it.
// Brakes, drag, and grip all use it: each one may only take so much speed
// away in one step.
float moveToward(float value, float target, float maxStep) {
    const float gap = target - value;
    if (std::abs(gap) <= maxStep) {
        return target;
    }
    return value + std::copysign(maxStep, gap);
}

// The same idea for a vector: shrinks its length by at most `maxStep`.
Vec2 shrink(Vec2 v, float maxStep) {
    const float length = std::hypot(v.x, v.y);
    if (length <= maxStep) {
        return {};
    }
    const float scale = (length - maxStep) / length;
    return {v.x * scale, v.y * scale};
}

// How much of an engine's full push is left at this forward speed. It is 1 at rest
// and 0 at `limit`, so the car speeds up quickly at first and never passes
// the limit. Past the limit (after a crash throws the car), the value grows
// again. moveToward() then pulls the speed back down to the limit, so the
// engine cannot hold the car above its top speed.
float pushShare(float forward, float limit) {
    const float ratio = forward / limit;
    return std::abs(1.0F - (ratio * ratio));
}

// Shortens `v` to `limit` if it is longer. Otherwise it stays as it is.
Vec2 capLength(Vec2 v, float limit) {
    const float length = std::hypot(v.x, v.y);
    if (length <= limit) {
        return v;
    }
    const float scale = limit / length;
    return {v.x * scale, v.y * scale};
}

// The new forward speed after one step of the gas and the brake pedal.
// `forward` is negative when the car rolls backward.
float pedalForwardSpeed(float forward, DriveInput input, float dt) {
    const bool gas = input.throttle > 0.0F;
    const bool brake = input.brake > 0.0F;
    if (gas && brake) {
        // Both pedals: the brake wins, and it only brakes. It does not drive
        // backward, so the car stops and stays stopped.
        return moveToward(forward, 0.0F, kCarBrakeDeceleration * input.brake * dt);
    }
    if (brake) {
        if (forward > kCarStopSpeed) {
            return moveToward(forward, 0.0F, kCarBrakeDeceleration * input.brake * dt);
        }
        const float push =
            kCarReverseAcceleration * input.brake * pushShare(forward, kCarReverseSpeed);
        return moveToward(forward, -kCarReverseSpeed, push * dt);
    }
    if (gas) {
        if (forward < -kCarStopSpeed) {
            // Rolling backward: the gas pedal brakes first, like the brake
            // pedal does for a car that rolls forward.
            return moveToward(forward, 0.0F, kCarBrakeDeceleration * input.throttle * dt);
        }
        const float push =
            kCarEngineAcceleration * input.throttle * pushShare(forward, kCarTopSpeed);
        return moveToward(forward, kCarTopSpeed, push * dt);
    }
    return moveToward(forward, 0.0F, kCarCoastDeceleration * dt);
}

// The new forward speed after one step of the pedals and the handbrake.
// `speed` is the car's whole speed, forward and sideways.
float nextForwardSpeed(float forward, float speed, DriveInput input, float dt) {
    const float handbrakeDrag = kCarHandbrakeDeceleration * input.handbrake * dt;
    if (input.handbrake > 0.0F && speed <= kCarStopSpeed) {
        // The car has almost stopped, and the locked rear wheels hold it.
        // The pedals cannot start it in either direction. The whole speed
        // counts, not only the forward part: a car that slides sideways
        // has not stopped, and its engine still pushes.
        return moveToward(forward, 0.0F, handbrakeDrag);
    }
    // The locked rear wheels drag the car toward a stop. moveToward() never
    // goes past its target, so the handbrake never makes the car reverse.
    // A handbrake at 0 gives no drag, and the pedals' speed stays as it is.
    return moveToward(pedalForwardSpeed(forward, input, dt), 0.0F, handbrakeDrag);
}

// How loose the rear tires are in this step (see CarMotion::rearSlip).
// The handbrake sets the slip at once: pulling it locks the wheels right
// away. Without it, the slip falls toward 0, and it takes
// kCarGripReturnSeconds to get there from 1.
float nextRearSlip(float slip, float handbrake, float dt) {
    // A bad number from outside counts as tires that grip.
    const float safe = std::isfinite(slip) ? std::clamp(slip, 0.0F, 1.0F) : 0.0F;
    return std::max(handbrake, moveToward(safe, 0.0F, dt / kCarGripReturnSeconds));
}

// The turn rate the front wheels ask for. In the bicycle model, the car
// drives around a circle of radius wheelbase / tan(wheel angle). Turn rate
// is speed / radius. The minus sign makes "steer right" turn clockwise,
// because angles grow counter-clockwise. In reverse the forward speed is
// negative, so the same formula turns the car the other way.
float wheelTurnRate(float forward, float steer) {
    const float angle = steer * maxSteerAngle(forward);
    return -forward * std::tan(angle) / kCarWheelbase;
}

// The extra turn rate from the rear tires while the car slides. It turns the
// nose toward the way the car is going, so a slide stays small and fades.
// The forward speed's sign matters: in reverse the rear leads, so the turn
// flips. A big slide gets no more than kCarMaxSlideRecovery.
float slideRecoveryTurnRate(float forward, float sideways) {
    const float rolling = std::clamp(forward / kCarSlideRecoverySpeed, -1.0F, 1.0F);
    return std::clamp(kCarSlideRecovery * sideways * rolling, -kCarMaxSlideRecovery,
                      kCarMaxSlideRecovery);
}

// A stopped car that keeps its heading. A NaN heading becomes 0, so the
// result is always finite.
CarMotion stoppedCar(float heading) {
    return {.velocity = {}, .heading = std::isfinite(heading) ? heading : 0.0F, .turnRate = 0.0F};
}

} // namespace

float forwardSpeed(Vec2 velocity, float heading) {
    // The dot product with the unit vector that points along the nose.
    return (velocity.x * std::cos(heading)) + (velocity.y * std::sin(heading));
}

float sidewaysSpeed(Vec2 velocity, float heading) {
    // The dot product with the unit vector that points to the car's left:
    // the nose direction turned a quarter circle counter-clockwise.
    return (-velocity.x * std::sin(heading)) + (velocity.y * std::cos(heading));
}

float maxSteerAngle(float speed) {
    // At kCarSteerFadeSpeed the fraction is 1/2. At top speed it is about 1/5.
    return kCarMaxSteerAngle * kCarSteerFadeSpeed / (kCarSteerFadeSpeed + std::abs(speed));
}

CarMotion stepCarMotion(const CarMotion& now, DriveInput input, bool hasDriver, float dt) {
    if (!isFinite(now.velocity) || !std::isfinite(now.heading) || !std::isfinite(now.turnRate)) {
        return stoppedCar(now.heading);
    }
    const DriveInput drive = clampDrive(input);
    // A broken time step (NaN, infinite, or negative) counts as no time.
    const float step = std::isfinite(dt) ? std::max(dt, 0.0F) : 0.0F;

    CarMotion next{.velocity = {}, .heading = now.heading, .turnRate = 0.0F, .rearSlip = 0.0F};
    if (!hasDriver) {
        // The parking brake slows any push, in every direction, and any spin.
        next.velocity = shrink(now.velocity, kCarParkingBrake * step);
        next.turnRate = moveToward(now.turnRate, 0.0F, kCarParkedSpinBrake * step);
    } else {
        // 0 when the rear tires grip, 1 when the handbrake locks them.
        // std::lerp(a, b, t) goes from a at t = 0 to b at t = 1, so each
        // number below slides from its normal value to its handbrake value.
        const float slip = nextRearSlip(now.rearSlip, drive.handbrake, step);
        next.rearSlip = slip;

        // Split the velocity into "along the nose" and "across the nose".
        // The pedals change the first. The tire grip removes the second.
        const float speed = std::hypot(now.velocity.x, now.velocity.y);
        const float forward =
            nextForwardSpeed(forwardSpeed(now.velocity, now.heading), speed, drive, step);
        const float grip = std::lerp(kCarGrip, kCarHandbrakeGrip, slip);
        const float sideways =
            moveToward(sidewaysSpeed(now.velocity, now.heading), 0.0F, grip * step);
        // The tires turn the car toward the rate the wheel asks for, but only
        // so fast. So a spin that Box2D gave the car in a crash is not thrown
        // away in one step. It fades at the yaw grip rate. A loose rear
        // swings out, so the wheel turns the car faster, and the slide
        // recovery fades out.
        const float wheelRate =
            (wheelTurnRate(forward, drive.steer) * std::lerp(1.0F, kCarHandbrakeTurnFactor, slip)) +
            (slideRecoveryTurnRate(forward, sideways) * (1.0F - slip));
        next.turnRate = moveToward(now.turnRate, wheelRate, kCarYawGrip * step);

        // Put the two parts back together as a ground vector.
        const float cosine = std::cos(now.heading);
        const float sine = std::sin(now.heading);
        const Vec2 velocity{(forward * cosine) - (sideways * sine),
                            (forward * sine) + (sideways * cosine)};
        // The engine only knows the forward speed. In a slide the car also
        // moves sideways, so the total could creep past top speed. This cap
        // stops that. A car that a crash threw faster than top speed gets
        // its own speed as the cap. So the pedals cannot make it faster
        // still, and the brakes and the grip slow it as before.
        next.velocity = capLength(velocity, std::max(kCarTopSpeed, speed));
    }

    // A last safety net. A huge but finite velocity can still overflow a
    // float on the way. Then stop the car instead of passing on infinity.
    if (!isFinite(next.velocity) || !std::isfinite(next.turnRate)) {
        return stoppedCar(now.heading);
    }
    return next;
}

} // namespace haganav::core
