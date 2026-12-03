#include "core/map/rooftop_props.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Colors from docs/art-direction.md ("Solar water heater", "AC unit").
constexpr Rgba kPanel{0x25, 0x33, 0x48, 255};      // the dark glass of a heater
constexpr Rgba kPanelSheen{0x5c, 0x6b, 0x78, 255}; // the doc's window reflection color
constexpr Rgba kFrame{0x9e, 0xa3, 0xa8, 255};
constexpr Rgba kTank{0xc9, 0xc7, 0xc0, 255};
constexpr Rgba kAcBody{0xb9, 0xbc, 0xbf, 255};
constexpr Rgba kAcFan{0x7d, 0x81, 0x85, 255};

// A solar water heater, in meters. Like the look mockup, it is about 2 m
// on each side seen from above.
constexpr float kCollectorWidth = 1.0F; // one collector panel; a heater has one or two
constexpr float kPanelLength = 1.9F;    // up the panel's slope
constexpr float kFrameBorder = 0.1F;    // the light frame around the dark glass
constexpr float kTankRadius = 0.27F;
constexpr float kTankOverhang = 0.05F; // the tank sticks out past the frame at each end
constexpr float kGlassLift = 0.02F;    // the glass lies this far in front of its frame
// On a flat roof, the panel stands on a rack. Its low edge is a little above
// the slab, and it tilts up toward the north by about the sun's angle.
constexpr float kRackTilt = 40.0F * std::numbers::pi_v<float> / 180.0F; // radians
constexpr float kRackFootHeight = 0.2F;
// On tiles, the panel lies along the roof face, this far above it.
constexpr float kTileStandoff = 0.1F;
// The tank's bottom is this far above the panel's top edge, and its top
// this far above its bottom.
constexpr float kTankLift = 0.05F;
constexpr float kTankPeak = 0.45F;

// Heaters on a flat roof stand in rows that run east to west.
constexpr float kHeaterSpacing = 0.4F; // meters between two heaters in a row
constexpr float kHeaterRowGap = 1.2F;  // meters between rows, so a row does not shade the next

// How many props a flat roof gets. A home gets one heater, plus one more
// for each kRoofAreaPerHeater square meters of roof. That is a little less
// than the look mockup: the props are 3D, and the whole city draws them
// every frame, so they must stay cheap for weak GPUs.
constexpr float kMinPropRoofArea = 20.0F; // smaller roofs (kiosks, sheds) get none
constexpr float kRoofAreaPerHeater = 200.0F;
constexpr float kHomeRoofAreaPerAc = 350.0F;
constexpr float kOtherRoofAreaPerAc = 200.0F; // offices, schools and shops cool more
constexpr int kMaxHeatersPerRoof = 10;
constexpr int kMaxAcUnitsPerRoof = 6;
constexpr int kAcAttemptsPerUnit = 8; // random spots tried for each AC unit

// Tiled roofs: the share that gets a heater (as in the look mockup), and
// how far the heater keeps from the edges of its roof face.
constexpr float kTiledRoofHeaterShare = 0.45F;
constexpr float kTileFaceMargin = 0.3F;
// A heater only goes on a face that looks south at least this much: the
// cosine of the angle between the face's downhill direction and south.
constexpr float kMinSouthness = 0.5F;
constexpr int kTileSpotAttempts = 8;

// Seeds the random numbers of one building, so they never change.
constexpr std::uint32_t kRoofPropSalt = 0x66U;

Vec2 plus(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.y + b.y};
}

Vec2 minus(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

Vec2 times(Vec2 v, float k) {
    return {v.x * k, v.y * k};
}

float dot(Vec2 a, Vec2 b) {
    return (a.x * b.x) + (a.y * b.y);
}

// The cross product of a and b. Positive when b turns left from a.
float cross(Vec2 a, Vec2 b) {
    return (a.x * b.y) - (a.y * b.x);
}

// The direction to the right of `front`, on the ground.
Vec2 rightOf(Vec2 front) {
    return {front.y, -front.x};
}

Rgba shaded(Rgba c, float factor) {
    const auto channel = [factor](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::clamp(static_cast<float>(v) * factor, 0.0F, 255.0F));
    };
    return {channel(c.r), channel(c.g), channel(c.b), c.a};
}

// The color part of the way from `from` to `to`.
Rgba mix(Rgba from, Rgba to, float t) {
    const auto channel = [t](std::uint8_t a, std::uint8_t b) {
        return static_cast<std::uint8_t>(
            std::lround(lerp(static_cast<float>(a), static_cast<float>(b), t)));
    };
    return {channel(from.r, to.r), channel(from.g, to.g), channel(from.b, to.b), 255};
}

// The seed of one building's random numbers. Mulberry32 scrambles its seed,
// so nearby ids still give unrelated props.
std::uint32_t propSeed(std::int64_t osmId) {
    // Converting a negative id to unsigned is well defined: it wraps.
    const auto bits = static_cast<std::uint64_t>(osmId);
    return static_cast<std::uint32_t>(bits ^ (bits >> 32U)) ^ kRoofPropSalt;
}

bool isHomeKind(std::string_view kind) {
    // "yes" means OSM does not say. Most of Rosh HaAyin is tagged that way,
    // and most of it is homes.
    return kind == "yes" || kind == "house" || kind == "detached" || kind == "semidetached_house" ||
           kind == "terrace" || kind == "bungalow" || kind == "apartments" ||
           kind == "residential" || kind == "dormitory";
}

// --- Geometry on the ground ------------------------------------------------

float distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = minus(b, a);
    const float lengthSquared = dot(ab, ab);
    const float t =
        lengthSquared > 0.0F ? std::clamp(dot(minus(p, a), ab) / lengthSquared, 0.0F, 1.0F) : 0.0F;
    const Vec2 d = minus(p, plus(a, times(ab, t)));
    return std::hypot(d.x, d.y);
}

// True when the segments a-b and c-d cross each other at one inner point.
bool segmentsCross(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    const float abC = cross(minus(b, a), minus(c, a));
    const float abD = cross(minus(b, a), minus(d, a));
    const float cdA = cross(minus(d, c), minus(a, c));
    const float cdB = cross(minus(d, c), minus(b, c));
    return ((abC > 0.0F) != (abD > 0.0F)) && abC != 0.0F && abD != 0.0F &&
           ((cdA > 0.0F) != (cdB > 0.0F)) && cdA != 0.0F && cdB != 0.0F;
}

// True when p is inside the ring (the even-odd rule: a ray from p crosses
// the ring's edges an odd number of times).
bool insideRing(Vec2 p, std::span<const Vec2> ring) {
    bool inside = false;
    for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[j];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + ((p.y - a.y) * (b.x - a.x) / (b.y - a.y))) {
            inside = !inside;
        }
    }
    return inside;
}

// True when p is inside the counter-clockwise rectangle.
bool insideRectangle(Vec2 p, const std::array<Vec2, 4>& corners) {
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2 a = corners[i];
        const Vec2 b = corners[(i + 1) % corners.size()];
        if (cross(minus(b, a), minus(p, a)) < 0.0F) {
            return false;
        }
    }
    return true;
}

// True when the whole rectangle lies inside the ring, at least `clearance`
// from every edge of the ring.
bool fitsInRing(const std::array<Vec2, 4>& corners, std::span<const Vec2> ring, float clearance) {
    if (!std::ranges::all_of(corners, [&](Vec2 c) { return insideRing(c, ring); })) {
        return false;
    }
    // The corners are inside. A ring edge could still cut through the
    // rectangle, or come too close to it. Two shapes that do not touch are
    // nearest at a corner of one of them, so checking corners is enough.
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % ring.size()];
        if (insideRectangle(a, corners)) {
            return false;
        }
        for (std::size_t k = 0; k < corners.size(); ++k) {
            const Vec2 c = corners[k];
            const Vec2 d = corners[(k + 1) % corners.size()];
            if (segmentsCross(a, b, c, d) || distanceToSegment(c, a, b) < clearance ||
                distanceToSegment(a, c, d) < clearance) {
                return false;
            }
        }
    }
    return true;
}

// Half the size of a prop's rectangle along `axis` (a unit vector).
float extentAlong(const RoofProp& prop, Vec2 axis) {
    return (prop.halfDepth * std::abs(dot(prop.front, axis))) +
           (prop.halfWidth * std::abs(dot(rightOf(prop.front), axis)));
}

// True when two props come closer than kRoofPropGap. This is the
// "separating axis" test: two rectangles miss each other when there is a
// gap between them along one of their four side directions.
bool tooClose(const RoofProp& a, const RoofProp& b) {
    const std::array<Vec2, 4> axes{a.front, rightOf(a.front), b.front, rightOf(b.front)};
    return std::ranges::all_of(axes, [&](Vec2 axis) {
        const float apart = std::abs(dot(minus(b.center, a.center), axis));
        return apart < extentAlong(a, axis) + extentAlong(b, axis) + kRoofPropGap;
    });
}

// True when the prop fits inside the parapet's inner ring, and keeps its
// gap from the props already placed.
bool fitsOnFlatRoof(const RoofProp& prop, std::span<const Vec2> insideParapet,
                    const std::vector<RoofProp>& placed) {
    return fitsInRing(propCorners(prop), insideParapet, kRoofPropParapetClearance) &&
           std::ranges::none_of(placed,
                                [&](const RoofProp& other) { return tooClose(prop, other); });
}

// --- Prop sizes ----------------------------------------------------------------

// How a heater's frame lies: on a rack (flat roof) or along the tiles.
struct HeaterLayout {
    float tilt = 0.0F; // radians above the roof under it
    float foot = 0.0F; // the frame's low edge, meters above the roof
    float run = 0.0F;  // the frame's size along the ground, front to back
    float rise = 0.0F; // how much higher the frame's top edge is than its low edge
};

HeaterLayout heaterLayout(bool onTiles) {
    HeaterLayout layout;
    layout.tilt = onTiles ? 0.0F : kRackTilt;
    layout.foot = onTiles ? kTileStandoff : kRackFootHeight;
    const float frameLength = kPanelLength + (2.0F * kFrameBorder);
    layout.run = frameLength * std::cos(layout.tilt);
    layout.rise = frameLength * std::sin(layout.tilt);
    return layout;
}

// A heater with `collectors` panels side by side. Only its size is set here.
RoofProp makeHeater(int collectors, bool onTiles) {
    const HeaterLayout layout = heaterLayout(onTiles);
    RoofProp heater;
    heater.kind = RoofPropKind::SolarHeater;
    heater.halfWidth =
        (static_cast<float>(collectors) * kCollectorWidth / 2.0F) + kFrameBorder + kTankOverhang;
    // The tank lies along the frame's top edge and sticks out one radius behind it.
    heater.halfDepth = (layout.run + kTankRadius) / 2.0F;
    heater.height = layout.foot + layout.rise + kTankLift + kTankPeak;
    return heater;
}

// An AC unit of a random size, like a rooftop condenser. Only its size is set here.
RoofProp makeAcUnit(Mulberry32& rng) {
    RoofProp unit;
    unit.kind = RoofPropKind::AcUnit;
    unit.halfWidth = rng.range(0.4F, 0.5F);
    unit.halfDepth = rng.range(0.3F, 0.38F);
    unit.height = rng.range(0.55F, 0.75F);
    return unit;
}

// --- Placement -------------------------------------------------------------

GroundBox boundsOf(std::span<const Vec2> ring) {
    constexpr float kInf = std::numeric_limits<float>::infinity();
    GroundBox box{{kInf, kInf}, {-kInf, -kInf}};
    for (const Vec2 p : ring) {
        box.min = {std::min(box.min.x, p.x), std::min(box.min.y, p.y)};
        box.max = {std::max(box.max.x, p.x), std::max(box.max.y, p.y)};
    }
    return box;
}

// Heaters on a flat roof, in rows that run east to west, all facing south.
// The rows start in a random row and fill it from west to east, then go on
// to the next row. So the heaters stand close together, as on real roofs.
// `ring` is the inner edge of the parapet.
void placeHeaterRows(std::span<const Vec2> ring, float slab, int count, Mulberry32& rng,
                     std::vector<RoofProp>& props) {
    const int collectors = 1 + static_cast<int>(rng.below(2));
    RoofProp heater = makeHeater(collectors, false);
    heater.front = {0.0F, -1.0F}; // south: the sun is in the south all year in Israel
    heater.baseHeight = slab;
    const GroundBox box = boundsOf(ring);
    const float stepX = (2.0F * heater.halfWidth) + kHeaterSpacing;
    const float stepY = (2.0F * heater.halfDepth) + kHeaterRowGap;
    const Vec2 start{box.min.x + rng.range(0.0F, stepX), box.min.y + rng.range(0.0F, stepY)};
    const auto columns =
        static_cast<std::size_t>(std::max(0.0F, (box.max.x - start.x) / stepX)) + 1;
    const auto rows = static_cast<std::size_t>(std::max(0.0F, (box.max.y - start.y) / stepY)) + 1;
    const std::size_t cells = columns * rows;
    const std::size_t first = rng.below(rows) * columns;
    int placed = 0;
    for (std::size_t k = 0; k < cells && placed < count; ++k) {
        // Cells are numbered row by row. Whole-number division finds the
        // row, and the remainder finds the column.
        const std::size_t cell = (first + k) % cells;
        const std::size_t row = cell / columns;
        const std::size_t column = cell % columns;
        heater.center = {start.x + (static_cast<float>(column) * stepX),
                         start.y + (static_cast<float>(row) * stepY)};
        if (fitsOnFlatRoof(heater, ring, props)) {
            props.push_back(heater);
            ++placed;
        }
    }
}

// AC units at random spots on a flat roof, lined up with the walls. `ring`
// is the inner edge of the parapet.
void placeAcUnits(std::span<const Vec2> ring, float slab, int count, Mulberry32& rng,
                  std::vector<RoofProp>& props) {
    const std::optional<OrientedBox> box = orientedBox(ring);
    if (!box) {
        return;
    }
    const Vec2 across{-box->axis.y, box->axis.x};
    const std::array<Vec2, 4> fronts{box->axis, across, times(box->axis, -1.0F),
                                     times(across, -1.0F)};
    int placed = 0;
    for (int attempt = 0; attempt < count * kAcAttemptsPerUnit && placed < count; ++attempt) {
        RoofProp unit = makeAcUnit(rng);
        const float along = rng.range(-box->halfLength, box->halfLength);
        const float side = rng.range(-box->halfWidth, box->halfWidth);
        unit.center = plus(box->center, plus(times(box->axis, along), times(across, side)));
        unit.front = fronts.at(rng.below(fronts.size()));
        unit.baseHeight = slab;
        if (fitsOnFlatRoof(unit, ring, props)) {
            props.push_back(unit);
            ++placed;
        }
    }
}

void placeFlatRoofProps(const MapBuilding& building, std::span<const Vec2> ring, float slab,
                        Mulberry32& rng, std::vector<RoofProp>& props) {
    const float area = signedArea2(ring) / 2.0F;
    if (area < kMinPropRoofArea) {
        return;
    }
    // The props stand inside the parapet, so they need its inner edge. A
    // roof too thin for a parapet has its slab on top of the walls (see
    // buildBuildingMeshes), and it has no room for props anyway.
    const std::optional<std::vector<Vec2>> insideParapet = insetRing(ring, kParapetWidth);
    if (!insideParapet) {
        return;
    }
    // A home has a heater for each flat or so. Other buildings mostly need cooling.
    int heaters = 0;
    int acUnits = 0;
    if (isHomeKind(building.kind)) {
        heaters = 1 + static_cast<int>(area * rng.range(0.75F, 1.25F) / kRoofAreaPerHeater);
        acUnits = 1 + static_cast<int>(area * rng.range(0.5F, 1.5F) / kHomeRoofAreaPerAc);
    } else {
        heaters = static_cast<int>(rng.below(3));
        acUnits = 2 + static_cast<int>(area * rng.range(0.5F, 1.5F) / kOtherRoofAreaPerAc);
    }
    placeHeaterRows(*insideParapet, slab, std::min(heaters, kMaxHeatersPerRoof), rng, props);
    placeAcUnits(*insideParapet, slab, std::min(acUnits, kMaxAcUnitsPerRoof), rng, props);
}

// One sloped face of a tiled roof: its corners on the ground, and the
// plane it lies in. The height at ground point p is
//     height + dot(gradient, p - corners[0]).
struct RoofFace {
    std::array<Vec2, 3> corners; // counter-clockwise seen from above
    float height = 0.0F;         // at corners[0]
    Vec2 gradient;               // meters up per meter along the ground

    [[nodiscard]] float heightAt(Vec2 p) const {
        return height + dot(gradient, minus(p, corners[0]));
    }
};

RoofFace roofFace(const Triangle3& t) {
    // Render space has y up and z = -north. See groundToRender().
    RoofFace face;
    face.corners = {Vec2{t.a.x, -t.a.z}, Vec2{t.b.x, -t.b.z}, Vec2{t.c.x, -t.c.z}};
    face.height = t.a.y;
    // The gradient g solves dot(g, e1) = rise1 and dot(g, e2) = rise2, for
    // the two edges from corner 0. Cramer's rule solves the 2 x 2 system.
    const Vec2 e1 = minus(face.corners[1], face.corners[0]);
    const Vec2 e2 = minus(face.corners[2], face.corners[0]);
    const float rise1 = t.b.y - t.a.y;
    const float rise2 = t.c.y - t.a.y;
    const float det = cross(e1, e2);
    if (det > 0.0F) {
        face.gradient = {((rise1 * e2.y) - (rise2 * e1.y)) / det,
                         ((rise2 * e1.x) - (rise1 * e2.x)) / det};
    }
    return face;
}

// True when the rectangle lies inside the face, `margin` from its edges,
// and no other face of the roof is higher anywhere above it.
bool fitsOnFace(const std::array<Vec2, 4>& corners, const RoofFace& face,
                std::span<const RoofFace> faces) {
    for (const Vec2 p : corners) {
        for (std::size_t i = 0; i < 3; ++i) {
            const Vec2 a = face.corners.at(i);
            const Vec2 b = face.corners.at((i + 1) % 3);
            const Vec2 edge = minus(b, a);
            // The face is counter-clockwise, so its inside is left of each edge.
            if (cross(edge, minus(p, a)) < kTileFaceMargin * std::hypot(edge.x, edge.y)) {
                return false;
            }
        }
        for (const RoofFace& other : faces) {
            const bool covers =
                cross(minus(other.corners[1], other.corners[0]), minus(p, other.corners[0])) >
                    0.0F &&
                cross(minus(other.corners[2], other.corners[1]), minus(p, other.corners[1])) >
                    0.0F &&
                cross(minus(other.corners[0], other.corners[2]), minus(p, other.corners[2])) > 0.0F;
            if (covers && other.heightAt(p) > face.heightAt(p) + 1e-3F) {
                return false;
            }
        }
    }
    return true;
}

// Maybe one heater on a tiled roof, on the face that looks most to the south.
void placeTiledRoofHeater(std::span<const Vec2> ring, const BuildingShape& shape, Mulberry32& rng,
                          std::vector<RoofProp>& props) {
    if (rng.nextFloat() >= kTiledRoofHeaterShare) {
        return;
    }
    const int collectors = 1 + static_cast<int>(rng.below(2));
    std::vector<RoofFace> faces;
    for (const Triangle3& t : hipRoofTriangles(ring, shape)) {
        faces.push_back(roofFace(t));
    }
    // Downhill is minus the gradient. So the face that looks most to the
    // south has the gradient that points most to the north.
    const auto southness = [](const RoofFace& face) {
        const float steepness = std::hypot(face.gradient.x, face.gradient.y);
        return steepness > 0.0F ? face.gradient.y / steepness : -1.0F;
    };
    std::vector<const RoofFace*> order;
    for (const RoofFace& face : faces) {
        if (southness(face) >= kMinSouthness) {
            order.push_back(&face);
        }
    }
    std::ranges::stable_sort(
        order, [&](const RoofFace* a, const RoofFace* b) { return southness(*a) > southness(*b); });
    // Each face gets the same random spots, so the choice stays easy to follow.
    std::array<Vec2, kTileSpotAttempts> spots{};
    for (Vec2& spot : spots) {
        spot = {rng.nextFloat(), rng.nextFloat()};
    }
    for (int panels = collectors; panels >= 1; --panels) {
        RoofProp heater = makeHeater(panels, true);
        for (const RoofFace* face : order) {
            const float steepness = std::hypot(face->gradient.x, face->gradient.y);
            heater.front = times(face->gradient, -1.0F / steepness);
            heater.slope = steepness;
            const auto at = [&](Vec2 weights) {
                // Folding the square in half keeps the weights inside the triangle.
                if (weights.x + weights.y > 1.0F) {
                    weights = {1.0F - weights.x, 1.0F - weights.y};
                }
                const Vec2 a = face->corners[0];
                return plus(a, plus(times(minus(face->corners[1], a), weights.x),
                                    times(minus(face->corners[2], a), weights.y)));
            };
            // The middle of the face first, then the random spots.
            for (int k = -1; k < kTileSpotAttempts; ++k) {
                heater.center = k < 0 ? at({1.0F / 3.0F, 1.0F / 3.0F})
                                      : at(spots.at(static_cast<std::size_t>(k)));
                if (fitsOnFace(propCorners(heater), *face, faces)) {
                    heater.baseHeight = face->heightAt(heater.center);
                    props.push_back(heater);
                    return;
                }
            }
        }
    }
}

// --- Meshes ----------------------------------------------------------------

// A point in a prop's own frame: s runs to the prop's right, t toward its
// front, and h up from the roof under it.
struct Local {
    float s = 0.0F;
    float t = 0.0F;
    float h = 0.0F;
};

// Turns a prop's own points into render space. On a tiled roof, every point
// follows the slope, so the whole prop lies along the roof face.
class PropFrame {
public:
    explicit PropFrame(const RoofProp& prop)
        : center_(prop.center), front_(prop.front), right_(rightOf(prop.front)),
          base_(prop.baseHeight), slope_(prop.slope) {}

    [[nodiscard]] Vec3 at(Local p) const {
        return groundToRender(ground(p), base_ - (slope_ * p.t) + p.h);
    }

    // A direction in the prop's frame, in render space.
    [[nodiscard]] Vec3 direction(Local d) const {
        const Vec2 g = plus(times(right_, d.s), times(front_, d.t));
        return {g.x, d.h, -g.y};
    }

private:
    [[nodiscard]] Vec2 ground(Local p) const {
        return plus(center_, plus(times(right_, p.s), times(front_, p.t)));
    }

    Vec2 center_;
    Vec2 front_;
    Vec2 right_;
    float base_;
    float slope_;
};

Vec3 sub(Vec3 a, Vec3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 cross3(Vec3 u, Vec3 v) {
    return {(u.y * v.z) - (u.z * v.y), (u.z * v.x) - (u.x * v.z), (u.x * v.y) - (u.y * v.x)};
}

float dot3(Vec3 a, Vec3 b) {
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

// How bright a face is, from its normal. A side is shaded by the sun like a
// wall. A top that faces straight up is fully lit. A slanted face is in
// between, by how much it leans.
float propShade(Vec3 normal) {
    const float length = std::sqrt(dot3(normal, normal));
    if (length <= 0.0F) {
        return 1.0F;
    }
    const float lean = std::hypot(normal.x, normal.z) / length;
    return 1.0F - ((1.0F - sunShade({normal.x, -normal.z})) * lean);
}

// Adds a flat, convex face. Its corners go around its edge in order.
// `outward` points out of the prop, so the face turns its front that way:
// the GPU skips the back of a triangle. `colors` has one color per corner,
// or a single color for the whole face.
void addFace(MeshData& mesh, const PropFrame& frame, std::span<const Local> corners, Local outward,
             std::span<const Rgba> colors) {
    Vec3 normal = cross3(sub(frame.at(corners[1]), frame.at(corners[0])),
                         sub(frame.at(corners[2]), frame.at(corners[0])));
    const bool flip = dot3(normal, frame.direction(outward)) < 0.0F;
    if (flip) {
        normal = {-normal.x, -normal.y, -normal.z};
    }
    const float shade = propShade(normal);
    const auto vertex = [&](std::size_t i) {
        const Rgba color = colors.size() == 1 ? colors[0] : colors[i];
        return Vertex{frame.at(corners[i]), {}, shaded(color, shade)};
    };
    // A fan of triangles from the first corner.
    for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
        if (flip) {
            mesh.addTriangle(vertex(0), vertex(i + 1), vertex(i));
        } else {
            mesh.addTriangle(vertex(0), vertex(i), vertex(i + 1));
        }
    }
}

void addFace(MeshData& mesh, const PropFrame& frame, std::span<const Local> corners, Local outward,
             Rgba color) {
    addFace(mesh, frame, corners, outward, std::array{color});
}

constexpr Local kUp{0.0F, 0.0F, 1.0F};

// A solar water heater: a light frame with one or two dark glass panels,
// and a tank along the top edge. Seen from the front, the panel's low edge
// is near and its top edge, with the tank, is at the back.
void addSolarHeater(MeshData& mesh, const RoofProp& prop) {
    const PropFrame frame(prop);
    const HeaterLayout layout = heaterLayout(prop.slope > 0.0F);
    const float sine = std::sin(layout.tilt);
    const float cosine = std::cos(layout.tilt);
    const float halfFrame = prop.halfWidth - kTankOverhang;
    const float front = prop.halfDepth;
    const float back = front - layout.run; // the frame's top edge, under the tank's middle
    const float low = layout.foot;
    const float high = layout.foot + layout.rise;

    // The frame, and the panel's sides down to the roof (only for a rack).
    addFace(mesh, frame,
            std::array{Local{-halfFrame, front, low}, Local{halfFrame, front, low},
                       Local{halfFrame, back, high}, Local{-halfFrame, back, high}},
            Local{0.0F, sine, cosine}, kFrame);
    if (layout.rise > 0.0F) {
        for (const float side : {-halfFrame, halfFrame}) {
            addFace(mesh, frame,
                    std::array{Local{side, front, low}, Local{side, back, high},
                               Local{side, back, 0.0F}},
                    Local{side, 0.0F, 0.0F}, kFrame);
        }
    }

    // The glass: one panel per collector, a frame bar between two, and a
    // little in front of the frame. Its top edge and right end catch more
    // of the sky, like the reflection in the look mockup.
    const float halfGlass = halfFrame - kFrameBorder;
    const auto collectors = static_cast<int>(std::lround(2.0F * halfGlass / kCollectorWidth));
    const Local lift{0.0F, kGlassLift * sine, kGlassLift * cosine};
    const float glassFront = front - (kFrameBorder * cosine);
    const float glassBack = back + (kFrameBorder * cosine);
    const float glassLow = low + (kFrameBorder * sine) + lift.h;
    const float glassHigh = high - (kFrameBorder * sine) + lift.h;
    for (int i = 0; i < collectors; ++i) {
        const float left = -halfGlass + (static_cast<float>(i) * kCollectorWidth) +
                           (i > 0 ? kFrameBorder / 2.0F : 0.0F);
        const float right = -halfGlass + (static_cast<float>(i + 1) * kCollectorWidth) -
                            (i + 1 < collectors ? kFrameBorder / 2.0F : 0.0F);
        const float sheenLeft = (left + halfGlass) / (2.0F * halfGlass);
        const float sheenRight = (right + halfGlass) / (2.0F * halfGlass);
        const auto glassColor = [](float across, bool top) {
            return mix(kPanel, kPanelSheen, (0.18F * across) + (top ? 0.22F : 0.0F));
        };
        addFace(mesh, frame,
                std::array{Local{left, glassFront + lift.t, glassLow},
                           Local{right, glassFront + lift.t, glassLow},
                           Local{right, glassBack + lift.t, glassHigh},
                           Local{left, glassBack + lift.t, glassHigh}},
                Local{0.0F, sine, cosine},
                std::array{glassColor(sheenLeft, false), glassColor(sheenRight, false),
                           glassColor(sheenRight, true), glassColor(sheenLeft, true)});
    }

    // The tank: a long, three-sided prism along the top edge. Seen from
    // above, its two sloped sides catch the sun differently, so it looks
    // round. That takes 6 triangles, where a real round tank would take
    // dozens. Its bottom faces down and never shows, so it is left out.
    const float base = high + kTankLift;
    const std::array<Local, 3> section{Local{0.0F, back - kTankRadius, base},
                                       Local{0.0F, back, base + kTankPeak},
                                       Local{0.0F, back + kTankRadius, base}};
    const float halfTank = prop.halfWidth;
    for (std::size_t i = 0; i + 1 < section.size(); ++i) {
        const Local a = section.at(i);
        const Local b = section.at(i + 1);
        // Up, and away from the tank's middle.
        const Local outward{0.0F, ((a.t + b.t) / 2.0F) - back, 1.0F};
        addFace(mesh, frame,
                std::array{Local{-halfTank, a.t, a.h}, Local{halfTank, a.t, a.h},
                           Local{halfTank, b.t, b.h}, Local{-halfTank, b.t, b.h}},
                outward, kTank);
    }
    for (const float end : {-halfTank, halfTank}) {
        auto cap = section; // a copy, moved to this end

        for (Local& corner : cap) {
            corner.s = end;
        }
        addFace(mesh, frame, cap, Local{end, 0.0F, 0.0F}, kTank);
    }
}

// An AC unit: a box with a round, dark fan on its top.
void addAcUnit(MeshData& mesh, const RoofProp& prop) {
    const PropFrame frame(prop);
    const float w = prop.halfWidth;
    const float d = prop.halfDepth;
    // The fan lies just above the box top, so the two never flicker. It is
    // the highest part, at the prop's height.
    constexpr float kFanLift = 0.01F;
    const float h = prop.height - kFanLift;
    addFace(mesh, frame,
            std::array{Local{-w, -d, h}, Local{w, -d, h}, Local{w, d, h}, Local{-w, d, h}}, kUp,
            kAcBody);
    // The four sides, each from the roof up to the top.
    const std::array<Local, 4> corners{Local{-w, -d, 0.0F}, Local{w, -d, 0.0F}, Local{w, d, 0.0F},
                                       Local{-w, d, 0.0F}};
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Local a = corners.at(i);
        const Local b = corners.at((i + 1) % corners.size());
        addFace(mesh, frame, std::array{a, b, Local{b.s, b.t, h}, Local{a.s, a.t, h}},
                Local{(a.s + b.s) / 2.0F, (a.t + b.t) / 2.0F, 0.0F}, kAcBody);
    }
    // The fan: a hexagon, which looks round at this size.
    const float radius = 0.72F * std::min(w, d);
    std::array<Local, 6> fan{};
    for (std::size_t i = 0; i < fan.size(); ++i) {
        const float angle = static_cast<float>(i) * std::numbers::pi_v<float> / 3.0F;
        fan.at(i) = {radius * std::cos(angle), radius * std::sin(angle), prop.height};
    }
    addFace(mesh, frame, fan, kUp, kAcFan);
}

} // namespace

std::array<Vec2, 4> propCorners(const RoofProp& prop) {
    const Vec2 right = times(rightOf(prop.front), prop.halfWidth);
    const Vec2 front = times(prop.front, prop.halfDepth);
    // Right of `front`, then counter-clockwise: right-back, right-front,
    // left-front, left-back.
    return {plus(prop.center, minus(right, front)), plus(prop.center, plus(right, front)),
            minus(prop.center, minus(right, front)), minus(prop.center, plus(right, front))};
}

std::vector<RoofProp> placeRoofProps(const MapBuilding& building) {
    std::vector<RoofProp> props;
    // Skip the same buildings as buildBuildingMeshes(): those are not drawn.
    if (building.footprint.size() < 3 || building.height <= 0.0F) {
        return props;
    }
    std::vector<Vec2> ring = building.footprint;
    if (signedArea2(ring) < 0.0F) {
        std::ranges::reverse(ring); // the map format promises counter-clockwise; make sure
    }
    const BuildingShape shape = shapeBuilding(building);
    Mulberry32 rng(propSeed(building.osmId));
    if (shape.roof == RoofShape::Hip) {
        placeTiledRoofHeater(ring, shape, rng, props);
    } else {
        placeFlatRoofProps(building, ring, slabHeight(shape.wallHeight), rng, props);
    }
    return props;
}

void addRoofProp(MeshData& mesh, const RoofProp& prop) {
    switch (prop.kind) {
    case RoofPropKind::SolarHeater:
        addSolarHeater(mesh, prop);
        return;
    case RoofPropKind::AcUnit:
        addAcUnit(mesh, prop);
        return;
    }
}

std::vector<RoofPropTile> buildRoofPropTiles(std::span<const MapBuilding> buildings,
                                             float tileSize) {
    // The key is a tile's column and row. A std::map keeps its keys sorted,
    // so the tiles always come out in the same order.
    std::map<std::pair<int, int>, RoofPropTile> tiles;
    for (const MapBuilding& building : buildings) {
        for (const RoofProp& prop : placeRoofProps(building)) {
            const std::pair<int, int> cell{static_cast<int>(std::floor(prop.center.x / tileSize)),
                                           static_cast<int>(std::floor(prop.center.y / tileSize))};
            // try_emplace makes an empty tile the first time a key is used.
            const auto [found, isNew] = tiles.try_emplace(cell);
            RoofPropTile& tile = found->second;
            const std::array<Vec2, 4> corners = propCorners(prop);
            const GroundBox box = boundsOf(corners);
            tile.bounds = isNew ? box
                                : GroundBox{{std::min(tile.bounds.min.x, box.min.x),
                                             std::min(tile.bounds.min.y, box.min.y)},
                                            {std::max(tile.bounds.max.x, box.max.x),
                                             std::max(tile.bounds.max.y, box.max.y)}};
            addRoofProp(tile.mesh, prop);
        }
    }
    std::vector<RoofPropTile> result;
    result.reserve(tiles.size());
    for (auto& [cell, tile] : tiles) {
        result.push_back(std::move(tile)); // hands the mesh over instead of copying it
    }
    return result;
}

} // namespace haganav::core
