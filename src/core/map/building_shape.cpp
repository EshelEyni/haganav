#include "core/map/building_shape.hpp"

#include "core/map/triangulate.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

namespace {

// The height the map pipeline writes when OSM has no height, no levels, and
// the kind has no typical height. Format v1 has no "guessed" flag, so this
// value is the only sign. A real 2-floor house also gets 6 m from its levels
// tag. Both are small houses, so guessing again for them does no harm.
constexpr float kPipelineDefaultHeight = 6.0F;

// Footprint sizes, in square meters.
constexpr float kShedArea = 30.0F;   // below this: a shed, a garage, a kiosk
constexpr float kHouseArea = 300.0F; // above this: a block, a shop, a hall
constexpr float kBigArea = 1800.0F;  // at this size and above, the tallest guess

// Hip roofs.
constexpr float kMaxHipWallHeight = 9.0F; // taller buildings are blocks with flat roofs
constexpr float kFlatHouseShare = 0.18F;  // many Israeli houses have a flat concrete roof
constexpr float kMinHipFill = 0.85F;      // footprint area / box area; less is too irregular
constexpr float kRoofSlope = 0.6F;        // meters up per meter inward (about 31 degrees)
constexpr float kMaxRoofRise = 2.4F;      // meters from the eaves to the ridge

// drawnHeight never squeezes a house that can get a hip roof. So a hip roof
// keeps its real shape, and its ridge stays below kMaxDrawnHeight. The
// compiler checks this, so a change to the numbers cannot break it quietly.
static_assert(kMaxHipWallHeight + kMaxRoofRise <= kFullHeightLimit);

// Salts for buildingNoise, one per decision.
constexpr std::uint32_t kHeightSalt = 1;
constexpr std::uint32_t kRoofSalt = 2;

// "splitmix64": scrambles all 64 bits, so nearby ids give unrelated results.
std::uint64_t mix(std::uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

float dot(Vec2 a, Vec2 b) {
    return (a.x * b.x) + (a.y * b.y);
}

float distanceSquared(Vec2 a, Vec2 b) {
    const Vec2 d{a.x - b.x, a.y - b.y};
    return dot(d, d);
}

bool isHouseKind(std::string_view kind) {
    // "yes" means OSM does not say. Most of Rosh HaAyin is tagged that way,
    // and most of it is private houses.
    return kind == "yes" || kind == "house" || kind == "detached" || kind == "semidetached_house" ||
           kind == "terrace" || kind == "bungalow";
}

RoofShape chooseRoof(const MapBuilding& building, float area, float wallHeight) {
    if (!isHouseKind(building.kind) || area < kShedArea || area > kHouseArea ||
        wallHeight > kMaxHipWallHeight) {
        return RoofShape::Flat;
    }
    return buildingNoise(building.osmId, kRoofSalt) < kFlatHouseShare ? RoofShape::Flat
                                                                      : RoofShape::Hip;
}

// Builds a hip roof over the box: the ridge runs along the long side and
// stops one half-width short of each end. Then all four faces have the same
// slope, like a real hip roof.
BuildingShape hipShape(const OrientedBox& box, float wallHeight) {
    const float half = box.halfLength - box.halfWidth;
    BuildingShape shape;
    shape.roof = RoofShape::Hip;
    shape.wallHeight = wallHeight;
    shape.topHeight = wallHeight + std::min(kMaxRoofRise, kRoofSlope * box.halfWidth);
    shape.ridgeStart = {box.center.x + (box.axis.x * half), box.center.y + (box.axis.y * half)};
    shape.ridgeEnd = {box.center.x - (box.axis.x * half), box.center.y - (box.axis.y * half)};
    return shape;
}

} // namespace

float buildingNoise(std::int64_t osmId, std::uint32_t salt) {
    // Converting a negative id to unsigned is well defined: it wraps.
    const std::uint64_t bits = mix(static_cast<std::uint64_t>(osmId) ^ mix(salt));
    // The top 24 bits fit a float exactly, so the result is always below 1.
    constexpr float kScale = 1.0F / 16777216.0F; // 1 / 2^24
    return static_cast<float>(bits >> 40U) * kScale;
}

bool hasGuessedHeight(const MapBuilding& building) {
    // The file stores heights with one decimal, so a small tolerance is enough.
    return std::abs(building.height - kPipelineDefaultHeight) < 0.05F;
}

float estimateHeight(float footprintArea, std::int64_t osmId) {
    const float t = buildingNoise(osmId, kHeightSalt);
    if (footprintArea < kShedArea) {
        return 3.0F + t; // 3 to 4 m
    }
    if (footprintArea <= kHouseArea) {
        return 5.5F + (2.5F * t); // 5.5 to 8 m: one or two floors
    }
    // Never lower than the tallest house, and taller as the footprint grows.
    const float growth =
        std::clamp((footprintArea - kHouseArea) / (kBigArea - kHouseArea), 0.0F, 1.0F);
    return 8.0F + (4.0F * growth) + (3.0F * t); // 8 to 15 m
}

float drawnHeight(float height) {
    if (height <= kFullHeightLimit) {
        return height;
    }
    // Squeeze only the part above the limit, with
    //     squeezed = room * (1 - e^(-extra / room)).
    // Near the limit this grows just like `extra` (its slope is 1), so there
    // is no sudden kink. Further up it bends over. It comes closer and closer
    // to `room` but never passes it. A bigger `extra` always gives a bigger
    // (or, once float runs out of digits, equal) result, so the order of
    // heights is kept.
    constexpr float kRoom = kMaxDrawnHeight - kFullHeightLimit;
    const float extra = height - kFullHeightLimit;
    return kFullHeightLimit + (kRoom * (1.0F - std::exp(-extra / kRoom)));
}

std::optional<OrientedBox> orientedBox(std::span<const Vec2> ring) {
    std::optional<OrientedBox> best;
    float bestArea = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % ring.size()];
        const float length = std::sqrt(distanceSquared(a, b));
        if (length <= 0.0F) {
            continue;
        }
        // Measure the ring along this edge (u) and across it (v).
        const Vec2 u{(b.x - a.x) / length, (b.y - a.y) / length};
        const Vec2 v{-u.y, u.x};
        float uMin = std::numeric_limits<float>::infinity();
        float uMax = -uMin;
        float vMin = uMin;
        float vMax = -uMin;
        for (const Vec2 p : ring) {
            uMin = std::min(uMin, dot(p, u));
            uMax = std::max(uMax, dot(p, u));
            vMin = std::min(vMin, dot(p, v));
            vMax = std::max(vMax, dot(p, v));
        }
        const float area = (uMax - uMin) * (vMax - vMin);
        if (!(area < bestArea)) {
            continue;
        }
        bestArea = area;
        const float uMid = (uMin + uMax) / 2.0F;
        const float vMid = (vMin + vMax) / 2.0F;
        OrientedBox box;
        box.center = {(u.x * uMid) + (v.x * vMid), (u.y * uMid) + (v.y * vMid)};
        const bool alongU = (uMax - uMin) >= (vMax - vMin);
        box.axis = alongU ? u : v;
        box.halfLength = (alongU ? uMax - uMin : vMax - vMin) / 2.0F;
        box.halfWidth = (alongU ? vMax - vMin : uMax - uMin) / 2.0F;
        best = box;
    }
    if (!(bestArea > 0.0F)) {
        return std::nullopt; // fewer than 3 points, or all on one line
    }
    return best;
}

BuildingShape shapeBuilding(const MapBuilding& building) {
    const float area = std::abs(signedArea2(building.footprint)) / 2.0F;
    const float height =
        hasGuessedHeight(building) ? estimateHeight(area, building.osmId) : building.height;
    // Squeeze the height first, and build everything else on top of it. Then
    // a hip roof always starts at the top of the walls that are drawn.
    BuildingShape flat;
    flat.wallHeight = drawnHeight(height);
    flat.topHeight = flat.wallHeight;
    if (chooseRoof(building, area, flat.wallHeight) == RoofShape::Flat) {
        return flat;
    }

    // An L shape or a courtyard house does not fit a box. A hip roof over it
    // would look broken, so it keeps a flat roof.
    const std::optional<OrientedBox> box = orientedBox(building.footprint);
    if (!box || area < kMinHipFill * 4.0F * box->halfLength * box->halfWidth) {
        return flat;
    }
    // Even a near-box footprint can make a face fold over. A face that
    // points down would leave a hole in the roof, so fall back to flat.
    const BuildingShape hip = hipShape(*box, flat.wallHeight);
    const std::vector<Triangle3> faces = hipRoofTriangles(building.footprint, hip);
    if (!std::ranges::all_of(faces, [](const Triangle3& t) { return upwardArea2(t) > 0.0F; })) {
        return flat;
    }
    return hip;
}

std::vector<Triangle3> hipRoofTriangles(std::span<const Vec2> ring, const BuildingShape& shape) {
    // Walk the ring counter-clockwise, so every face comes out facing up.
    std::vector<Vec2> ccw(ring.begin(), ring.end());
    if (signedArea2(ccw) < 0.0F) {
        std::ranges::reverse(ccw);
    }
    const auto nearStart = [&shape](Vec2 p) {
        return distanceSquared(p, shape.ridgeStart) <= distanceSquared(p, shape.ridgeEnd);
    };
    const Vec3 start = groundToRender(shape.ridgeStart, shape.topHeight);
    const Vec3 end = groundToRender(shape.ridgeEnd, shape.topHeight);

    std::vector<Triangle3> triangles;
    const auto add = [&triangles](const Triangle3& t) {
        // Skip slivers with no area, for example where both ridge ends meet.
        constexpr float kMinArea2 = 1e-4F;
        if (std::abs(upwardArea2(t)) > kMinArea2) {
            triangles.push_back(t);
        }
    };
    for (std::size_t i = 0; i < ccw.size(); ++i) {
        const Vec2 a = ccw[i];
        const Vec2 c = ccw[(i + 1) % ccw.size()];
        const bool aStart = nearStart(a);
        const bool cStart = nearStart(c);
        const Vec3 a3 = groundToRender(a, shape.wallHeight);
        const Vec3 c3 = groundToRender(c, shape.wallHeight);
        const Vec3 aTop = aStart ? start : end;
        const Vec3 cTop = cStart ? start : end;
        // An edge whose ends go to one ridge end makes a triangle. An edge
        // whose ends go to both ridge ends makes a quad: two triangles.
        add({a3, c3, cTop});
        if (aStart != cStart) {
            add({a3, cTop, aTop});
        }
    }
    return triangles;
}

float upwardArea2(const Triangle3& triangle) {
    // The y part of the cross product (b - a) x (c - a). Render space has
    // z = -north, so this is the usual ground area with its sign.
    const float ux = triangle.b.x - triangle.a.x;
    const float uz = triangle.b.z - triangle.a.z;
    const float vx = triangle.c.x - triangle.a.x;
    const float vz = triangle.c.z - triangle.a.z;
    return (uz * vx) - (ux * vz);
}

} // namespace haganav::core
