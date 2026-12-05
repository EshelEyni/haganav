#include "core/traffic/path.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();

Vec2 minus(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

float dot(Vec2 a, Vec2 b) {
    return (a.x * b.x) + (a.y * b.y);
}

// The "2D cross product": how far `v` points to the left of `direction`,
// times their lengths. Positive when `v` is on the left.
float cross(Vec2 direction, Vec2 v) {
    return (direction.x * v.y) - (direction.y * v.x);
}

// The length of segment `index`: from point `index` to the next one.
float segmentLength(std::span<const PathPoint> path, std::size_t index) {
    const Vec2 step = minus(path[index + 1].point, path[index].point);
    return std::hypot(step.x, step.y);
}

// True for a segment that has a direction. Two equal points give a segment
// with no length. The test is written as "not greater than zero", not as
// "less than or equal to zero", so a NaN length also fails it.
bool hasLength(std::span<const PathPoint> path, std::size_t index) {
    return segmentLength(path, index) > 0.0F;
}

// The index of the first segment that has a length, or path.size() if no
// segment has one.
std::size_t firstSegment(std::span<const PathPoint> path) {
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        if (hasLength(path, i)) {
            return i;
        }
    }
    return path.size();
}

// The index of the last segment that has a length, or path.size() if no
// segment has one.
std::size_t lastSegment(std::span<const PathPoint> path) {
    for (std::size_t i = path.size(); i >= 2; --i) {
        if (hasLength(path, i - 2)) {
            return i - 2;
        }
    }
    return path.size();
}

// The point `along` meters from the start of segment `index`, in the
// segment's direction. `along` may be below zero or past the segment's end.
Vec2 pointOnSegment(std::span<const PathPoint> path, std::size_t index, float along) {
    const Vec2 start = path[index].point;
    const Vec2 step = minus(path[index + 1].point, start);
    const float scale = along / segmentLength(path, index);
    return {start.x + (step.x * scale), start.y + (step.y * scale)};
}

} // namespace

float pathLength(std::span<const PathPoint> path) {
    float length = 0.0F;
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        length += segmentLength(path, i);
    }
    return length;
}

std::vector<float> pathStations(std::span<const PathPoint> path) {
    std::vector<float> stations;
    stations.reserve(path.size());
    float total = 0.0F;
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (i > 0) {
            total += segmentLength(path, i - 1);
        }
        stations.push_back(total);
    }
    return stations;
}

Vec2 pointAlongPath(std::span<const PathPoint> path, float distance) {
    if (path.empty()) {
        return {};
    }
    const std::size_t first = firstSegment(path);
    if (first == path.size()) {
        return path.front().point;
    }
    const std::size_t last = lastSegment(path);
    // The distance along the path to the start of segment i. Segments with
    // no length add nothing, so it is still 0 at the first real segment.
    float start = 0.0F;
    for (std::size_t i = first; i < last; ++i) {
        if (!hasLength(path, i)) {
            continue;
        }
        const float length = segmentLength(path, i);
        // The first segment also takes a distance below zero. It extends
        // the path backward from its first point.
        if (distance <= start + length) {
            return pointOnSegment(path, i, distance - start);
        }
        start += length;
    }
    // The last segment takes the rest, even past the path's end.
    return pointOnSegment(path, last, distance - start);
}

std::optional<PathProjection> closestOnPath(std::span<const PathPoint> path, Vec2 position,
                                            PathRange range) {
    // An infinite cap would make the cap below NaN: lerp() would compute
    // inf - inf, which has no value. So every cap must be finite too.
    const bool allFinite = std::ranges::all_of(
        path, [](const PathPoint& p) { return isFinite(p.point) && std::isfinite(p.maxSpeed); });
    // "Not from <= to" is also true when either end is NaN.
    if (!isFinite(position) || !allFinite || !(range.from <= range.to)) {
        return std::nullopt;
    }
    const std::size_t first = firstSegment(path);
    if (first == path.size()) {
        return std::nullopt;
    }
    const std::size_t last = lastSegment(path);

    std::optional<PathProjection> best;
    float bestSquared = kInfinity;
    float start = 0.0F; // the distance along the path to the start of segment i
    for (std::size_t i = first; i <= last; ++i) {
        if (!hasLength(path, i)) {
            continue;
        }
        if (i != first && start > range.to) {
            break; // this segment starts past the range, and so does every later one
        }
        const PathPoint& a = path[i];
        const PathPoint& b = path[i + 1];
        const float length = segmentLength(path, i);
        const Vec2 direction{(b.point.x - a.point.x) / length, (b.point.y - a.point.y) / length};

        // How far along the segment the position lies, kept on the part of
        // the segment inside the range. The two end segments may go past
        // the path's ends. With the default range, infinity minus `start`
        // is still infinity, so the range changes nothing.
        const float lowest = std::max((i == first) ? -kInfinity : 0.0F, range.from - start);
        const float highest = std::min((i == last) ? kInfinity : length, range.to - start);
        if (lowest > highest) {
            start += length;
            continue; // no part of this segment is inside the range
        }
        const float along = std::clamp(dot(minus(position, a.point), direction), lowest, highest);
        const Vec2 closest{a.point.x + (direction.x * along), a.point.y + (direction.y * along)};
        const Vec2 offset = minus(position, closest);
        const float squared = dot(offset, offset);
        // "Less than", not "less or equal": where two segments are equally
        // close (at the point they share), the earlier one wins.
        if (squared < bestSquared) {
            bestSquared = squared;
            const float share = std::clamp(along / length, 0.0F, 1.0F);
            best = PathProjection{.point = closest,
                                  .distance = start + along,
                                  .lateralError = cross(direction, offset),
                                  .maxSpeed = lerp(a.maxSpeed, b.maxSpeed, share)};
        }
        start += length;
    }
    return best;
}

} // namespace haganav::core
