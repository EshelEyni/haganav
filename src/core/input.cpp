#include "core/input.hpp"

#include <algorithm>
#include <cmath>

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

} // namespace haganav::core
