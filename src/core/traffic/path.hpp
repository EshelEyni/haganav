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

#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// Both the point and the cap must be finite numbers. A path with a NaN or an
// infinite value is broken: closestOnPath() gives std::nullopt for it, and
// the driver holds the car still. A road with no real limit still gets a
// finite cap, such as the car's top speed.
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

// A stretch of a path, from `from` to `to` meters along it. The default
// stretch has no ends, so it covers the whole path and the straight lines
// past both of its ends.
struct PathRange {
    float from = -std::numeric_limits<float>::infinity();
    float to = std::numeric_limits<float>::infinity();
};

// The path's length in meters: the sum of its segments.
[[nodiscard]] float pathLength(std::span<const PathPoint> path);

// How far along the path each of its points is, in meters: 0 for the first
// point, and pathLength() for the last. It measures the segments the same
// way as closestOnPath(), so the two always agree.
[[nodiscard]] std::vector<float> pathStations(std::span<const PathPoint> path);

// The point `distance` meters along the path. A distance below zero or past
// the length goes on straight along the end segment. An empty path gives
// (0, 0). A path with no length (one point, or all points the same) gives
// its first point.
[[nodiscard]] Vec2 pointAlongPath(std::span<const PathPoint> path, float distance);

// The point on the path closest to `position`, out of the points in
// `range`. Segments with no length are skipped. It gives std::nullopt when:
// - the path has no direction (fewer than two different points),
// - the position, any point or any speed cap is not finite,
// - the range is empty (`from` is past `to`) or has a NaN end, or
// - the position is so far away (more than about 1.8e19 meters) that the
//   squared distance to every segment overflows a float.
//
// The default range covers the whole path. So on a path that loops back
// near itself, the closest point may be on the other part of the loop. The
// same goes for the two straight lines past the ends, which never end. On a
// U-turn path, a position near the start may be closer to the line past
// the last point than to the first segment.
//
// A short range keeps the search local. The closest point is then the
// closest one in that stretch, even when another part of the path is
// nearer. A range that reaches past an end of the path takes in the
// straight line past that end.
[[nodiscard]] std::optional<PathProjection> closestOnPath(std::span<const PathPoint> path,
                                                          Vec2 position, PathRange range = {});

} // namespace haganav::core
