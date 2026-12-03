#include "core/map/triangulate.hpp"

#include <cstddef>

namespace haganav::core {

namespace {

// Positive when a -> b -> c turns left (counter-clockwise).
float cross(Vec2 a, Vec2 b, Vec2 c) {
    return ((b.x - a.x) * (c.y - a.y)) - ((b.y - a.y) * (c.x - a.x));
}

// True if p lies inside or on the edge of the CCW triangle a, b, c.
bool insideTriangle(Vec2 p, Vec2 a, Vec2 b, Vec2 c) {
    return cross(a, b, p) >= 0.0F && cross(b, c, p) >= 0.0F && cross(c, a, p) >= 0.0F;
}

} // namespace

float signedArea2(std::span<const Vec2> polygon) {
    float total = 0.0F;
    const std::size_t n = polygon.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2 a = polygon[i];
        const Vec2 b = polygon[(i + 1) % n];
        total += (a.x * b.y) - (b.x * a.y);
    }
    return total;
}

std::vector<std::uint32_t> triangulate(std::span<const Vec2> polygon) {
    std::vector<std::uint32_t> triangles;
    if (polygon.size() < 3) {
        return triangles;
    }
    // `remaining` holds the indices of points not yet cut off.
    std::vector<std::uint32_t> remaining;
    remaining.reserve(polygon.size());
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        remaining.push_back(static_cast<std::uint32_t>(i));
    }
    triangles.reserve((polygon.size() - 2) * 3);

    std::size_t i = 0;
    std::size_t failedTries = 0;
    while (remaining.size() > 3) {
        const std::size_t n = remaining.size();
        const std::uint32_t prev = remaining[(i + n - 1) % n];
        const std::uint32_t curr = remaining[i % n];
        const std::uint32_t next = remaining[(i + 1) % n];
        const Vec2 a = polygon[prev];
        const Vec2 b = polygon[curr];
        const Vec2 c = polygon[next];

        // An "ear" is a convex corner whose triangle holds no other point.
        bool isEar = cross(a, b, c) > 0.0F;
        for (std::size_t k = 0; isEar && k < n; ++k) {
            const std::uint32_t other = remaining[k];
            if (other != prev && other != curr && other != next &&
                insideTriangle(polygon[other], a, b, c)) {
                isEar = false;
            }
        }

        // After a full lap with no ear, the input is broken. Cut the corner
        // anyway, so the loop always ends.
        if (isEar || failedTries >= n) {
            triangles.insert(triangles.end(), {prev, curr, next});
            remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(i % n));
            failedTries = 0;
            if (i >= remaining.size()) {
                i = 0;
            }
        } else {
            ++failedTries;
            i = (i + 1) % n;
        }
    }
    triangles.insert(triangles.end(), {remaining[0], remaining[1], remaining[2]});
    return triangles;
}

} // namespace haganav::core
