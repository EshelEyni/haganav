#include "core/input.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace haganav::core {

namespace {

// Clamps one control into [low, high]. NaN and infinity become 0.
// The finite check must come first: std::clamp compares only with <, and
// every comparison with NaN is false. So std::clamp would pass NaN through.
float clampControl(float value, float low, float high) {
    if (!std::isfinite(value)) {
        return 0.0F;
    }
    return std::clamp(value, low, high);
}

} // namespace

Vec2 clampMove(Vec2 move) {
    if (!isFinite(move)) {
        return {};
    }
    // Work in double. Squaring a very large float (say 1e30) overflows a
    // float to infinity, and then the scaled result would be zero.
    // A double holds the square of any float without overflow.
    const double x = move.x;
    const double y = move.y;
    const double lengthSquared = (x * x) + (y * y);
    // Comparing squared lengths avoids a square root for the common case.
    if (lengthSquared <= 1.0) {
        return move;
    }
    const double length = std::sqrt(lengthSquared);
    return {static_cast<float>(x / length), static_cast<float>(y / length)};
}

DriveInput clampDrive(DriveInput drive) {
    return {.throttle = clampControl(drive.throttle, 0.0F, 1.0F),
            .brake = clampControl(drive.brake, 0.0F, 1.0F),
            .steer = clampControl(drive.steer, -1.0F, 1.0F),
            .handbrake = clampControl(drive.handbrake, 0.0F, 1.0F)};
}

void InputBuffer::addFrame(const InputState& frame) {
    // What earlier frames left for the next step. Often that is nothing, and
    // then an empty input takes its place.
    const InputState earlier = waiting_.value_or(InputState{});

    InputState next = frame; // the directions and the pedals: the newest frame counts
    next.zoom += earlier.zoom;
    // F3 is a switch, so two quick presses cancel out.
    next.toggleFreeCamera = earlier.toggleFreeCamera != frame.toggleFreeCamera;
    // E, B and V are requests. Two quick presses still ask for one thing.
    next.enterExit = earlier.enterExit || frame.enterExit;
    next.buy = earlier.buy || frame.buy;
    next.buyArmor = earlier.buyArmor || frame.buyArmor;
    // A quick click may be over before the next step, so remember it. It also
    // keeps its aim point, unless this frame has a newer one.
    next.fire = earlier.fire || frame.fire;
    if (!next.aimPoint) {
        next.aimPoint = earlier.aimPoint;
    }
    waiting_ = next;

    held_ = frame;
    held_.zoom = 0.0F;
    held_.toggleFreeCamera = false;
    held_.enterExit = false;
    held_.buy = false;
    held_.buyArmor = false;
}

InputState InputBuffer::takeStep() {
    // std::exchange empties waiting_ and hands back what was in it. So the
    // first step after a frame gets the presses. Later steps get held_.
    return std::exchange(waiting_, std::nullopt).value_or(held_);
}

} // namespace haganav::core
