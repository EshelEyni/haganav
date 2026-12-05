#pragma once

#include <cmath>

namespace haganav::core {

// A point or direction on the ground plane, in meters. x points east, y points north.
struct Vec2 {
    float x = 0.0F;
    float y = 0.0F;
};

// A point in render space, in meters. y points UP (raylib's convention).
struct Vec3 {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

// An axis-aligned box on the ground plane, in meters.
struct GroundBox {
    Vec2 min; // south-west corner
    Vec2 max; // north-east corner
};

// A box on the ground plane that can turn, such as a car seen from above.
// The heading is an angle in radians, like the player's facing: 0 points
// east, and it grows counter-clockwise, so pi/2 points north.
// (OrientedBox in map/building_shape.hpp is a different thing: the box
// around a building footprint, stored with an axis instead of a heading.)
struct TurnedBox {
    Vec2 center;
    Vec2 halfSize; // x: half the length, along the heading. y: half the width, across it.
    float heading = 0.0F;
};

// True when the boxes share some area, or touch.
[[nodiscard]] constexpr bool overlaps(const GroundBox& a, const GroundBox& b) {
    return a.min.x <= b.max.x && b.min.x <= a.max.x && a.min.y <= b.max.y && b.min.y <= a.max.y;
}

// Linear interpolation: t = 0 gives a, t = 1 gives b.
[[nodiscard]] constexpr float lerp(float a, float b, float t) {
    return a + ((b - a) * t);
}

[[nodiscard]] constexpr Vec2 lerp(Vec2 a, Vec2 b, float t) {
    return {lerp(a.x, b.x, t), lerp(a.y, b.y, t)};
}

[[nodiscard]] inline bool isFinite(Vec2 v) {
    return std::isfinite(v.x) && std::isfinite(v.y);
}

// Map a ground point (x east, y north) and a height to render space.
// North maps to -z, so with the camera south of its target, north is "up" on screen.
[[nodiscard]] constexpr Vec3 groundToRender(Vec2 ground, float height) {
    return {ground.x, height, -ground.y};
}

} // namespace haganav::core
