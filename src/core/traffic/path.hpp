#pragma once

// A path for an AI car to follow: a line of points on the ground, each with
// a speed cap. The lane and route code builds paths. The traffic driver
// (driver.hpp) follows them.
//
// A path is a polyline: straight segments from each point to the next.
// Distances "along the path" are measured from the first point, along the
// segments.
//
// Past either end, the path goes on straight along its end segment. So a
// car that drives past the last point still has a line to follow, and the
// driver can always aim a little ahead of the car.
//
// This is pure logic with no raylib and no Box2D.

#include "core/math.hpp"

#include <optional>
#include <span>

namespace haganav::core {

struct PathPoint {
    Vec2 point;
    float maxSpeed = 0.0F; // meters per second at this point
};

// The closest point on a path to some position.
struct PathProjection {
    Vec2 point;            // the closest point itself
    float distance = 0.0F; // how far along the path it is, in meters
    // How far the position is to the side of the path, in meters. Positive
    // when the position is on the left, looking along the path.
    float lateralError = 0.0F;
    // The speed cap at the closest point, part way between the caps of its
    // segment's two ends. Past either end of the path, it is that end's cap.
    float maxSpeed = 0.0F;
};

// The path's length in meters: the sum of its segments.
[[nodiscard]] float pathLength(std::span<const PathPoint> path);

// The point `distance` meters along the path. A distance below zero or past
// the length goes on straight along the end segment. An empty path gives
// (0, 0). A path with no length (one point, or all points the same) gives
// its first point.
[[nodiscard]] Vec2 pointAlongPath(std::span<const PathPoint> path, float distance);

// The point on the path closest to `position`. Segments with no length are
// skipped. It gives std::nullopt when the path has no direction (fewer than
// two different points), or when the position or any point is not finite.
// The search covers the whole path. So on a path that loops back near
// itself, the closest point may be on the other part of the loop.
[[nodiscard]] std::optional<PathProjection> closestOnPath(std::span<const PathPoint> path,
                                                          Vec2 position);

} // namespace haganav::core
