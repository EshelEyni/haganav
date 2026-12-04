#include "core/input.hpp"

#include <cmath>

namespace haganav::core {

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

} // namespace haganav::core
