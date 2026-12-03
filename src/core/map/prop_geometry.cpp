#include "core/map/prop_geometry.hpp"

#include "core/map/street_index.hpp"
#include "core/map/sun_shadow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

namespace haganav::core {

GrowingBox boxOf(std::span<const Vec2> points) {
    GrowingBox box;
    for (const Vec2 p : points) {
        box.add(p);
    }
    return box;
}

// A ray from p to the east crosses the polygon's edges an odd number of
// times exactly when p is inside.
bool insidePolygon(std::span<const Vec2> ring, Vec2 p) {
    bool inside = false;
    if (ring.empty()) {
        return inside;
    }
    std::size_t j = ring.size() - 1; // the point before i, around the ring
    for (std::size_t i = 0; i < ring.size(); j = i, ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[j];
        if ((a.y > p.y) != (b.y > p.y)) {
            const float crossX = a.x + ((p.y - a.y) / (b.y - a.y) * (b.x - a.x));
            if (p.x < crossX) {
                inside = !inside;
            }
        }
    }
    return inside;
}

float distanceToRing(std::span<const Vec2> ring, Vec2 p) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < ring.size(); ++i) {
        best = std::min(best, distanceToSegment(p, ring[i], ring[(i + 1) % ring.size()]));
    }
    return best;
}

float cross(Vec2 o, Vec2 a, Vec2 b) {
    return ((a.x - o.x) * (b.y - o.y)) - ((a.y - o.y) * (b.x - o.x));
}

float distanceBetweenSegments(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    // Two segments cross when each one's ends lie on opposite sides of the
    // other. A product of crosses below 0 means "opposite sides".
    const float abc = cross(a, b, c);
    const float abd = cross(a, b, d);
    const float cda = cross(c, d, a);
    const float cdb = cross(c, d, b);
    if (((abc > 0.0F && abd < 0.0F) || (abc < 0.0F && abd > 0.0F)) &&
        ((cda > 0.0F && cdb < 0.0F) || (cda < 0.0F && cdb > 0.0F))) {
        return 0.0F;
    }
    // Otherwise the nearest pair of points includes an end of one segment.
    return std::min({distanceToSegment(a, c, d), distanceToSegment(b, c, d),
                     distanceToSegment(c, a, b), distanceToSegment(d, a, b)});
}

float sunShade(Vec2 facing) {
    const Vec2 towardSun{-kShadowPerMeter.x, -kShadowPerMeter.y};
    const float length = std::hypot(facing.x, facing.y) * std::hypot(towardSun.x, towardSun.y);
    if (length <= 0.0F) {
        return 1.0F;
    }
    const float cosine = ((facing.x * towardSun.x) + (facing.y * towardSun.y)) / length;
    return 1.0F - (kMaxSunDarkening * (1.0F - cosine) / 2.0F);
}

Rgba scaled(Rgba c, float factor) {
    const auto channel = [factor](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::clamp(static_cast<float>(v) * factor, 0.0F, 255.0F));
    };
    return {channel(c.r), channel(c.g), channel(c.b), c.a};
}

void addQuad(MeshData& mesh, const std::array<Vec3, 4>& corners, const std::array<Vec2, 4>& uvs,
             Rgba color) {
    constexpr std::array<std::size_t, 6> kOrder{0, 1, 2, 0, 2, 3};
    for (const std::size_t i : kOrder) {
        mesh.positions.push_back(corners.at(i));
        mesh.uvs.push_back(uvs.at(i));
        mesh.colors.push_back(color);
    }
}

} // namespace haganav::core
