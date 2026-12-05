#include "core/walk_cycle.hpp"

#include "core/math.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core {

namespace {

// How far `speed` is from walk speed (0) to run speed (1), kept in 0 to 1.
float runAmount(float speed, Gait gait) {
    return std::clamp((speed - gait.walkSpeed) / (gait.runSpeed - gait.walkSpeed), 0.0F, 1.0F);
}

// The part of x after the decimal point: 1.25 gives 0.25. It keeps the
// phase in 0 to 1. For x >= 0, x - floor(x) is always below 1.
float fractionOf(float x) {
    return x - std::floor(x);
}

} // namespace

float cycleMeters(float speed, Gait gait) {
    return lerp(gait.walkCycleMeters, gait.runCycleMeters, runAmount(speed, gait));
}

float strideAt(float speed, Gait gait) {
    if (!(speed > 0.0F)) { // also true for NaN: every compare with NaN is false
        return 0.0F;
    }
    if (speed <= gait.walkSpeed) {
        return speed / gait.walkSpeed;
    }
    return lerp(1.0F, kRunStride, runAmount(speed, gait));
}

WalkState advanceWalk(WalkState walk, float distance, float dt, Gait gait) {
    if (!(distance > 0.0F) || !(dt > 0.0F) || !std::isfinite(distance)) {
        return {walk.phase, 0.0F}; // standing: keep the phase, drop the swing
    }
    const float speed = distance / dt;
    return {fractionOf(walk.phase + (distance / cycleMeters(speed, gait))), strideAt(speed, gait)};
}

WalkState lerpWalk(WalkState from, WalkState to, float t) {
    // A smaller phase means the cycle passed 1 and started again. Adding 1
    // puts `to` after `from` again, and fractionOf() wraps the result.
    const float toPhase = to.phase < from.phase ? to.phase + 1.0F : to.phase;
    return {fractionOf(lerp(from.phase, toPhase, t)), lerp(from.stride, to.stride, t)};
}

} // namespace haganav::core
