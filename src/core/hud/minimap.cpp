#include "core/hud/minimap.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// The OSM road kinds that get a thick line. Their "_link" ramps stay thin.
constexpr std::array<std::string_view, 5> kMainRoadKinds{"motorway", "trunk", "primary",
                                                         "secondary", "tertiary"};

// Which side of the line from a to b the point p is on: > 0 on the left,
// < 0 on the right, 0 on the line. This is the 2D cross product.
float sideOf(Vec2 a, Vec2 b, Vec2 p) {
    return ((b.x - a.x) * (p.y - a.y)) - ((b.y - a.y) * (p.x - a.x));
}

} // namespace

MinimapRoadClass minimapRoadClass(const Road& road) {
    if (!road.drivable) {
        return MinimapRoadClass::Hidden;
    }
    if (std::ranges::find(kMainRoadKinds, road.kind) != kMainRoadKinds.end()) {
        return MinimapRoadClass::Main;
    }
    return MinimapRoadClass::Minor;
}

MinimapImage fitMinimapImage(const CityMap& map, float pixelsPerMeter, int maxSize) {
    // Roads can reach a little past the city bounds, so grow the box to hold them.
    Vec2 low = map.city.boundsMin;
    Vec2 high = map.city.boundsMax;
    for (const Road& road : map.roads) {
        if (minimapRoadClass(road) == MinimapRoadClass::Hidden) {
            continue;
        }
        for (const Vec2& p : road.points) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        }
    }
    // double: the distance between two far-apart floats can be too big for a float.
    const double extentX = static_cast<double>(high.x) - static_cast<double>(low.x);
    const double extentY = static_cast<double>(high.y) - static_cast<double>(low.y);
    const double largest = std::max(extentX, extentY);
    const int room = std::max(1, maxSize - (2 * kMinimapImageMargin)); // pixels for the city
    double scale = (pixelsPerMeter > 0.0F && std::isfinite(pixelsPerMeter)) ? pixelsPerMeter : 1.0;
    if (largest * scale > room) {
        scale = room / largest; // largest > 0 here, so this never divides by zero
    }
    // How many whole pixels an extent needs. min() guards against rounding:
    // largest * (room / largest) can come out a hair above room.
    const auto pixels = [&](double extent) {
        return std::min(static_cast<int>(std::ceil(extent * scale)), room);
    };

    MinimapImage image;
    image.pixelsPerMeter = static_cast<float>(scale);
    const double marginMeters = kMinimapImageMargin / scale;
    image.origin = {static_cast<float>(low.x - marginMeters),
                    static_cast<float>(high.y + marginMeters)};
    image.width = pixels(extentX) + (2 * kMinimapImageMargin);
    image.height = pixels(extentY) + (2 * kMinimapImageMargin);
    return image;
}

float signedArea(std::span<const Vec2> polygon) {
    // The shoelace formula: add up the cross product of each edge.
    float twiceArea = 0.0F;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Vec2 a = polygon[i];
        const Vec2 b = polygon[(i + 1) % polygon.size()];
        twiceArea += (a.x * b.y) - (b.x * a.y);
    }
    return twiceArea / 2.0F;
}

std::vector<Vec2> circlePolygon(Vec2 center, float radius, int segments) {
    std::vector<Vec2> points;
    if (segments < 3) {
        return points;
    }
    points.reserve(static_cast<std::size_t>(segments));
    for (int i = 0; i < segments; ++i) {
        // Growing angles turn counter-clockwise, from east toward north.
        const float angle =
            2.0F * std::numbers::pi_v<float> * static_cast<float>(i) / static_cast<float>(segments);
        points.push_back(
            {center.x + (radius * std::cos(angle)), center.y + (radius * std::sin(angle))});
    }
    return points;
}

std::vector<Vec2> clipConvexPolygon(std::span<const Vec2> subject, std::span<const Vec2> clip) {
    std::vector<Vec2> output(subject.begin(), subject.end());
    if (signedArea(output) < 0.0F) {
        std::ranges::reverse(output); // make it counter-clockwise
    }
    // Cut the polygon with one edge of the clip polygon at a time. For a
    // counter-clockwise clip polygon, "inside" is the left side of each edge.
    for (std::size_t i = 0; i < clip.size() && !output.empty(); ++i) {
        const Vec2 a = clip[i];
        const Vec2 b = clip[(i + 1) % clip.size()];
        // std::exchange moves the points into `input` and leaves `output`
        // empty, ready to collect the points that survive this cut.
        const std::vector<Vec2> input = std::exchange(output, {});
        for (std::size_t j = 0; j < input.size(); ++j) {
            const Vec2 current = input[j];
            const Vec2 next = input[(j + 1) % input.size()];
            const float currentSide = sideOf(a, b, current);
            const float nextSide = sideOf(a, b, next);
            if (currentSide >= 0.0F) {
                output.push_back(current);
            }
            // The edge crosses the cut line: keep the crossing point too.
            if ((currentSide >= 0.0F) != (nextSide >= 0.0F)) {
                output.push_back(lerp(current, next, currentSide / (currentSide - nextSide)));
            }
        }
    }
    if (output.size() < 3) {
        return {};
    }
    return output;
}

std::optional<Vec2> rayGroundHit(Vec3 origin, Vec3 direction, float height) {
    // The ray must start above the plane and point down.
    if (!(origin.y >= height) || !(direction.y < 0.0F)) {
        return std::nullopt;
    }
    // Walk t steps along the ray to the plane: origin.y + t * direction.y = height.
    const float t = (height - origin.y) / direction.y;
    // Render z points south, ground y points north (see groundToRender).
    const Vec2 hit{origin.x + (t * direction.x), -(origin.z + (t * direction.z))};
    if (!isFinite(hit)) {
        return std::nullopt; // an almost flat ray can run off to infinity
    }
    return hit;
}

std::vector<Vec2> minimapMarkers(Vec2 center, std::span<const Vec2> places) {
    std::vector<Vec2> markers;
    std::optional<Vec2> closestMarker;
    float closest = std::numeric_limits<float>::infinity();
    for (const Vec2 place : places) {
        const Vec2 way{place.x - center.x, place.y - center.y};
        const float distance = std::hypot(way.x, way.y);
        // Meters to parts of the radius. Then cut what is too long.
        const float part = distance / kMinimapRadiusMeters;
        const float cut = part > kMinimapMarkerReach ? kMinimapMarkerReach / part : 1.0F;
        const Vec2 marker{way.x / kMinimapRadiusMeters * cut,
                          -way.y / kMinimapRadiusMeters * cut}; // north is up
        // A broken (NaN) place fails both comparisons, so it gets no marker.
        if (distance < closest) {
            // The one that was the closest so far is now one of the others.
            if (closestMarker && closest <= kMinimapRadiusMeters) {
                markers.push_back(*closestMarker);
            }
            closest = distance;
            closestMarker = marker;
        } else if (distance <= kMinimapRadiusMeters) {
            markers.push_back(marker);
        }
    }
    if (closestMarker) {
        markers.push_back(*closestMarker);
    }
    return markers;
}

MinimapArrow minimapArrow(float facing) {
    // Two unit vectors on the screen: `ahead` points the way the player
    // faces, `rightHand` points to the player's right. Screen y grows down,
    // so a ground direction (cos, sin) becomes (cos, -sin) on screen.
    const float c = std::cos(facing);
    const float s = std::sin(facing);
    const Vec2 ahead{c, -s};
    const Vec2 rightHand{s, c};
    // A corner `forward` pixels ahead of the center and `side` pixels to
    // the right. At facing pi/2 (north) these are the old fixed corners.
    const auto at = [&](float forward, float side) {
        return Vec2{(ahead.x * forward) + (rightHand.x * side),
                    (ahead.y * forward) + (rightHand.y * side)};
    };
    return {at(9.0F, 0.0F), at(-7.0F, -7.0F), at(-3.0F, 0.0F), at(-7.0F, 7.0F)};
}

} // namespace haganav::core
