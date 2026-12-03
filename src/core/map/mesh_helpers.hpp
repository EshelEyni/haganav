#pragma once

// Small helpers that the map mesh builders share: vector math on the ground
// plane, a flat disc, and a key that names a map point.
//
// The functions are `inline` because they live in a header. Each .cpp file
// that includes the header gets a copy, and `inline` tells the linker that
// these copies are all the same function, not a clash.

#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <utility>

namespace haganav::core {

// The GPU multiplies a texture by the vertex color. White keeps the
// texture's own colors. Any other tint can only make it darker.
inline constexpr Rgba kNoTint{255, 255, 255, 255};

// ---- small vector helpers ---------------------------------------------------

[[nodiscard]] constexpr Vec2 add(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.y + b.y};
}

[[nodiscard]] constexpr Vec2 sub(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

[[nodiscard]] constexpr Vec2 scaled(Vec2 v, float s) {
    return {v.x * s, v.y * s};
}

[[nodiscard]] constexpr float dot(Vec2 a, Vec2 b) {
    return (a.x * b.x) + (a.y * b.y);
}

[[nodiscard]] inline float lengthOf(Vec2 v) {
    return std::hypot(v.x, v.y);
}

// The vector made one meter long, or zero if it has no length.
[[nodiscard]] inline Vec2 unit(Vec2 v) {
    const float length = lengthOf(v);
    return length > 0.0F ? scaled(v, 1.0F / length) : Vec2{};
}

// The direction turned a quarter turn counter-clockwise: to the left.
[[nodiscard]] constexpr Vec2 leftOf(Vec2 v) {
    return {-v.y, v.x};
}

// ---- shapes -----------------------------------------------------------------

// A flat octagon at `height`, facing up. It rounds off a road joint, the end
// of a ribbon, or a sharp corner.
inline void addDisc(MeshData& mesh, Vec2 center, float radius, float height, Rgba color) {
    constexpr int kSides = 8;
    constexpr float kStep = 2.0F * std::numbers::pi_v<float> / kSides;
    for (int i = 0; i < kSides; ++i) {
        const float a0 = static_cast<float>(i) * kStep;
        const float a1 = static_cast<float>(i + 1) * kStep;
        // Counter-clockwise on the ground, so the triangle faces up.
        mesh.addGroundTriangle(center, add(center, {radius * std::cos(a0), radius * std::sin(a0)}),
                               add(center, {radius * std::cos(a1), radius * std::sin(a1)}), height,
                               color);
    }
}

// ---- map points -------------------------------------------------------------

// Map files round every coordinate to 0.1 m, and a road graph node sits
// exactly on a road point. So a point in whole decimeters names a node.
using PointKey = std::pair<std::int64_t, std::int64_t>;

[[nodiscard]] inline PointKey keyOf(Vec2 p) {
    return {std::llround(p.x * 10.0F), std::llround(p.y * 10.0F)};
}

} // namespace haganav::core
