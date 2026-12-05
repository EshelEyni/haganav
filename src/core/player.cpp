#include "core/player.hpp"

#include "core/fixed_timestep.hpp"
#include "core/input.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace haganav::core {

namespace {

constexpr float kTwoPi = 2.0F * std::numbers::pi_v<float>;

// Brings any angle into the range -pi to pi. std::remainder subtracts the
// whole number of turns that is closest, so 3/2 pi becomes -pi/2.
float wrapAngle(float radians) {
    return std::remainder(radians, kTwoPi);
}

} // namespace

Vec2 targetVelocity(Vec2 move, bool run) {
    const Vec2 direction = clampMove(move);
    const float speed = run ? kRunSpeed : kWalkSpeed;
    return {direction.x * speed, direction.y * speed};
}

Vec2 approachVelocity(Vec2 current, Vec2 target, float dt) {
    const Vec2 change{target.x - current.x, target.y - current.y};
    const float needed = std::hypot(change.x, change.y);
    const float allowed = std::max(0.0F, kPlayerAcceleration * dt);
    // The "!(a > b)" form is true for NaN too. Then the target wins, so a
    // broken velocity never sticks around.
    if (!(needed > allowed)) {
        return target;
    }
    // Move part of the way, along the straight line to the target.
    const float part = allowed / needed;
    return {current.x + (change.x * part), current.y + (change.y * part)};
}

float turnToward(float facing, Vec2 direction, float dt) {
    if (!isFinite(direction) || (direction.x == 0.0F && direction.y == 0.0F)) {
        return facing; // no wish to go anywhere, so keep looking the same way
    }
    // atan2 gives the angle of the direction, from -pi to pi.
    const float wanted = std::atan2(direction.y, direction.x);
    // The turn still to do, wrapped so it is never more than half a circle.
    // That makes the player turn the short way round.
    const float turn = wrapAngle(wanted - facing);
    const float maxTurn = kTurnRate * dt;
    // As in approachVelocity(), a NaN facing fails "turn > maxTurn", so the
    // player simply faces the wanted way again.
    if (!(std::abs(turn) > maxTurn)) {
        return wanted;
    }
    return wrapAngle(facing + std::copysign(maxTurn, turn));
}

float lerpFacing(float from, float to, float t) {
    // The same short-way trick as turnToward(): wrap the turn first.
    return wrapAngle(from + (wrapAngle(to - from) * t));
}

float fastestPusher(Vec2 player, float playerSpeed, std::span<const MovingBody> bodies) {
    const auto step = static_cast<float>(kSimStepSeconds);
    float fastest = 0.0F;
    for (const MovingBody& body : bodies) {
        // An infinite speed would reach everything, so skip broken bodies.
        if (!isFinite(body.position) || !std::isfinite(body.radius) || !std::isfinite(body.speed)) {
            continue;
        }
        const float gap = std::hypot(body.position.x - player.x, body.position.y - player.y) -
                          kPlayerRadius - body.radius;
        const float reach = ((body.speed + playerSpeed) * step) + kPushSlack;
        // A NaN player position fails "gap <= reach" too.
        if (gap <= reach) {
            fastest = std::max(fastest, body.speed);
        }
    }
    return fastest;
}

PushMemory rememberPush(PushMemory memory, float pushSpeed, float ownSpeed) {
    // The "not >" form is true for NaN too, so a broken push counts as none.
    if (!(pushSpeed > 0.0F)) {
        if (memory.stepsLeft > 0) {
            --memory.stepsLeft;
        }
        if (memory.stepsLeft == 0) {
            memory.speed = 0.0F;
        }
        return memory;
    }
    // std::max() with 0 first gives 0 for a NaN own speed. The order matters:
    // std::max(a, b) returns a when the compare "a < b" is false.
    const float aboveRun = std::max(0.0F, ownSpeed - kRunSpeed);
    // Keep the larger value, not the sum. A steady push gives about the same
    // value every step, so the memory does not grow without end.
    return {std::max(memory.speed, aboveRun + pushSpeed), kPushMemorySteps};
}

bool fasterThanRun(float speed, float pushSpeed) {
    const float allowed = kRunSpeed + std::max(0.0F, pushSpeed) + kPlayerSpeedTolerance;
    // The "not <=" form is true for NaN too.
    return !(speed <= allowed);
}

bool fasterThanRun(Vec2 from, Vec2 to, float pushSpeed) {
    const float speed =
        std::hypot(to.x - from.x, to.y - from.y) / static_cast<float>(kSimStepSeconds);
    return fasterThanRun(speed, pushSpeed);
}

} // namespace haganav::core
