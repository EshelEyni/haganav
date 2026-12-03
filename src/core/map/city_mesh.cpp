#include "core/map/city_mesh.hpp"

#include "core/art/surface_textures.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Meters of ground that one ground texture covers: 512 pixels at
// kTexelsPerMeter is 48 m.
constexpr float kGroundTextureMeters = static_cast<float>(kGroundTextureSize) / kTexelsPerMeter;

// Meters of roof slope that one roof tile texture covers: 128 pixels at
// kTexelsPerMeter is 12 m. The tile texture is smaller than a ground
// texture, so it needs its own constant. With the ground one, every tile
// would be drawn 4 times too big.
constexpr float kTileTextureMeters = static_cast<float>(kSurfaceTextureSize) / kTexelsPerMeter;

// Building colors from docs/art-direction.md. Each building picks one
// wall color and one tile color by its OSM id, so it never changes.
constexpr std::array<Rgba, 6> kWallPalette{{
    {0xb9, 0xb0, 0x9c, 255}, // stone and plaster
    {0xad, 0xa1, 0x8a, 255},
    {0xc0, 0xba, 0xae, 255},
    {0xa8, 0x9b, 0x84, 255},
    {0xb3, 0xab, 0x98, 255},
    {0x9f, 0x98, 0x8a, 255},
}};
constexpr std::array<Rgba, 4> kTilePalette{{
    {0x8e, 0x4a, 0x36, 255}, // weathered red roof tiles
    {0x84, 0x43, 0x2f, 255},
    {0x97, 0x56, 0x3e, 255},
    {0x7a, 0x42, 0x32, 255},
}};
constexpr Rgba kParapet{0xb8, 0xb2, 0xa6, 255}; // the low wall around a flat roof
// Grime at the foot of every wall: this color laid over the wall at this
// strength, fading out by mid-height.
constexpr Rgba kGrime{45, 38, 30, 255};
constexpr float kGrimeAlpha = 0.45F;

// Salts for buildingNoise, so each choice is unrelated to the others.
constexpr std::uint32_t kWallColorSalt = 101;
constexpr std::uint32_t kTileColorSalt = 102;
constexpr std::uint32_t kConcreteSalt = 103;
constexpr std::uint32_t kFloorRowSalt = 104;
// Each wall adds its own index to this salt, so neighboring walls start at
// different window columns.
constexpr std::uint32_t kBayColumnSalt = 1000;

// One facade cell (one window bay of one floor) in UV units.
constexpr float kCellU = 1.0F / kFacadeBaysPerTexture;
constexpr float kCellV = 1.0F / kFacadeFloorsPerTexture;
// A wall shorter than half a bay gets no window. It is centered on the
// plain strip between two windows at the texture's own scale, so it reaches
// at most a quarter cell to each side. That strip must be wide enough.
static_assert(kFacadeCellSize / 4 <= kFacadeSideMargin);

// The ridge cap: a dark strip along the ridge, a little above the faces
// that meet there, so the two never flicker through each other.
constexpr float kRidgeCapWidth = 0.3F; // meters
constexpr float kRidgeCapLift = 0.03F; // meters
// The cap's color is the house's own tile color times this. A roof face
// turned fully away from the sun shows its tiles at about 0.65 of the tile
// color (texture shading times 1 - kMaxSunDarkening). So 0.5 keeps the cap
// clearly darker than both faces that meet at the ridge, on every house.
constexpr float kRidgeShade = 0.5F;

// The sun is in the south-west. This points along the ground toward it.
// Shadows fall the other way (see kShadowPerMeter).
constexpr Vec2 kTowardSun{-kShadowPerMeter.x, -kShadowPerMeter.y};
// A wall or roof face turned fully away from the sun is this much darker.
constexpr float kMaxSunDarkening = 0.28F;

Rgba scale(Rgba c, float factor) {
    const auto channel = [factor](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::clamp(static_cast<float>(v) * factor, 0.0F, 255.0F));
    };
    return {channel(c.r), channel(c.g), channel(c.b), c.a};
}

// Brightness of a wall or a roof face whose outward direction on the ground
// is `facing`. It is 1 when the face looks at the sun, and it falls smoothly
// to 1 - kMaxSunDarkening when the face looks away.
float sunShade(Vec2 facing) {
    const float length = std::hypot(facing.x, facing.y) * std::hypot(kTowardSun.x, kTowardSun.y);
    if (length <= 0.0F) {
        return 1.0F;
    }
    const float cosine = ((facing.x * kTowardSun.x) + (facing.y * kTowardSun.y)) / length;
    return 1.0F - (kMaxSunDarkening * (1.0F - cosine) / 2.0F);
}

// A whole number from 0 to count - 1, picked by the building's OSM id.
int pickIndex(int count, std::int64_t osmId, std::uint32_t salt) {
    const auto index = static_cast<int>(buildingNoise(osmId, salt) * static_cast<float>(count));
    return std::min(index, count - 1);
}

// One color from a palette, picked by the building's OSM id.
template <std::size_t N>
Rgba pickColor(const std::array<Rgba, N>& palette, std::int64_t osmId, std::uint32_t salt) {
    return palette.at(static_cast<std::size_t>(pickIndex(static_cast<int>(N), osmId, salt)));
}

// The tint that turns a texture painted in `base` into `target`. The GPU
// multiplies the texture by the tint, so each channel is target / base. The
// GPU cannot brighten, so a channel stops at 255.
Rgba tintToward(Rgba base, Rgba target) {
    const auto channel = [](std::uint8_t from, std::uint8_t to) {
        const float ratio = static_cast<float>(to) / std::max(static_cast<float>(from), 1.0F);
        return static_cast<std::uint8_t>(std::min(255.0F, std::round(255.0F * ratio)));
    };
    return {channel(base.r, target.r), channel(base.g, target.g), channel(base.b, target.b), 255};
}

// The color at the foot of a wall. The art doc lays kGrime over the wall
// with kGrimeAlpha. The GPU can only multiply, so each channel is scaled by
// how much that blend darkens the facade's plaster.
Rgba grimed(Rgba color) {
    const auto darken = [](std::uint8_t value, std::uint8_t grime, std::uint8_t plaster) {
        const float factor = (1.0F - kGrimeAlpha) + (kGrimeAlpha * static_cast<float>(grime) /
                                                     static_cast<float>(plaster));
        return static_cast<std::uint8_t>(static_cast<float>(value) * factor);
    };
    return {darken(color.r, kGrime.r, kFacadeWallBase.r),
            darken(color.g, kGrime.g, kFacadeWallBase.g),
            darken(color.b, kGrime.b, kFacadeWallBase.b), color.a};
}

// A flat roof's slab sits a little below the wall tops, behind the parapet.
// A very low building keeps its slab well above the ground.
float slabHeight(float wallTop) {
    return std::max(wallTop - kParapetHeight, wallTop / 2.0F);
}

// The GPU multiplies a texture by the vertex color. White keeps the
// texture's own colors. Any other tint can only make it darker.
constexpr Rgba kNoTint{255, 255, 255, 255};

// How a flat surface looks: a material and a tint.
struct SurfaceLook {
    Material material = Material::Plain;
    Rgba tint = kNoTint;

    friend bool operator==(const SurfaceLook&, const SurfaceLook&) = default;
};

bool isMajorRoad(std::string_view kind) {
    return kind == "motorway" || kind == "trunk" || kind == "primary" || kind == "secondary" ||
           kind.ends_with("_link");
}

// Roads of one look share one texture and one tint, so where two of them
// meet, the texture runs on with no seam.
SurfaceLook roadLook(const Road& road) {
    if (road.kind == "living_street") {
        return {Material::SharedStreetPavers, kNoTint}; // pavers from edge to edge
    }
    if (road.drivable || road.kind == "cycleway") {
        return {Material::Asphalt, kNoTint};
    }
    if (road.kind == "footway" || road.kind == "pedestrian" || road.kind == "steps") {
        return {Material::SidewalkPavers, kNoTint};
    }
    return {Material::Footpath, kNoTint}; // path, track: packed earth and fine gravel
}

// When a road is drawn. Bigger roads come later, so they cover smaller roads
// where they meet. Dirt paths come first of all, at step -1, so paved ways
// cover them where they cross. (A step is only a sort key, so it may be
// negative. This way the other steps keep their numbers.) Cycleways and
// footways share step 0. Inside one step the meshes are drawn in Material
// order (Asphalt, then SidewalkPavers), so footway pavers cover cycleway
// asphalt.
int roadStep(const Road& road) {
    if (!road.drivable) {
        return roadLook(road).material == Material::Footpath ? -1 : 0;
    }
    if (road.kind == "living_street") {
        return 1;
    }
    return isMajorRoad(road.kind) ? 3 : 2;
}

float roadHeight(const Road& road) {
    return road.drivable ? kRoadLayerHeight : kPathLayerHeight;
}

// Tints turn one texture into several kinds of ground. They stay muted
// (docs/art-direction.md, rule 2).
SurfaceLook landUseLook(LandUseKind kind) {
    switch (kind) {
    case LandUseKind::Residential:
        return {Material::YardGround, kNoTint};
    case LandUseKind::Commercial:
        return {Material::YardGround, {230, 228, 226, 255}}; // a little grayer
    case LandUseKind::Industrial:
        return {Material::BareEarth, {222, 222, 226, 255}}; // grayer, oily ground
    case LandUseKind::Park:
    case LandUseKind::Grass:
        return {Material::Lawn, kNoTint};
    case LandUseKind::Forest:
        return {Material::Lawn, {205, 215, 200, 255}}; // darker, in the shade of trees
    case LandUseKind::Farmland:
        return {Material::Lawn, {240, 228, 190, 255}}; // drier, more yellow
    case LandUseKind::Water:
        return {Material::BareEarth, {135, 175, 215, 255}}; // murky gray-blue
    }
    return {Material::YardGround, kNoTint};
}

// An axis-aligned box around a polygon.
struct Box {
    Vec2 min;
    Vec2 max;
};

Box boundsOf(std::span<const Vec2> points) {
    // Start inside out, so a box with no points overlaps nothing.
    constexpr float kInf = std::numeric_limits<float>::infinity();
    Box box{{kInf, kInf}, {-kInf, -kInf}};
    for (const Vec2 p : points) {
        box.min = {std::min(box.min.x, p.x), std::min(box.min.y, p.y)};
        box.max = {std::max(box.max.x, p.x), std::max(box.max.y, p.y)};
    }
    return box;
}

// True when the boxes share some area. Boxes that only touch do not count.
bool overlaps(const Box& a, const Box& b) {
    return a.min.x < b.max.x && b.min.x < a.max.x && a.min.y < b.max.y && b.min.y < a.max.y;
}

// The mesh code needs counter-clockwise rings. The map format promises
// that, but a bad file could break the promise. Returns the ring itself when
// it is already CCW, else a reversed copy kept in `storage`.
std::span<const Vec2> counterClockwise(std::span<const Vec2> ring, std::vector<Vec2>& storage) {
    if (signedArea2(ring) >= 0.0F) {
        return ring;
    }
    storage.assign(ring.rbegin(), ring.rend());
    return storage;
}

// Adds a flat polygon at `height`, facing up.
void addFlatPolygon(MeshData& mesh, std::span<const Vec2> input, float height, Rgba color) {
    std::vector<Vec2> storage;
    const std::span<const Vec2> polygon = counterClockwise(input, storage);
    const std::vector<std::uint32_t> indices = triangulate(polygon);
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
        mesh.addGroundTriangle(polygon[indices[i]], polygon[indices[i + 1]],
                               polygon[indices[i + 2]], height, color);
    }
}

// Adds a flat disc (an octagon) at `center`, to round off road joints.
void addDisc(MeshData& mesh, Vec2 center, float radius, float height, Rgba color) {
    constexpr int kSides = 8;
    constexpr float kStep = 2.0F * std::numbers::pi_v<float> / kSides;
    for (int i = 0; i < kSides; ++i) {
        const float a0 = static_cast<float>(i) * kStep;
        const float a1 = static_cast<float>(i + 1) * kStep;
        const Vec2 p0{center.x + (radius * std::cos(a0)), center.y + (radius * std::sin(a0))};
        const Vec2 p1{center.x + (radius * std::cos(a1)), center.y + (radius * std::sin(a1))};
        mesh.addGroundTriangle(center, p0, p1, height, color);
    }
}

// Adds the quad a, b, c, d (counter-clockwise seen from its front) as two
// triangles.
void addQuad(MeshData& mesh, const Vertex& a, const Vertex& b, const Vertex& c, const Vertex& d) {
    mesh.addTriangle(a, b, c);
    mesh.addTriangle(a, c, d);
}

// What all outer walls of one building share.
struct FacadeStyle {
    Rgba tint;              // turns the facade's plaster into this building's wall color
    float floorsTop = 0.0F; // the floors fill each wall from the ground up to here
    float vGround = 0.0F;   // v at the foot of the walls: a line between two cell rows
    std::int64_t osmId = 0; // picks each wall's first window column
};

// One outer wall per edge of a counter-clockwise ring, from the ground up to
// `top`. Each wall is two quads, split at mid-height, where the grime ends.
// A wall that rises above its floors (the outer side of a parapet) gets a
// third quad from the floors' top up to `top`.
void addOuterWalls(MeshData& mesh, std::span<const Vec2> ring, float top,
                   const FacadeStyle& style) {
    const float mid = top / 2.0F;
    const bool parapet = top > style.floorsTop;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 c = ring[(i + 1) % ring.size()];
        const float length = std::hypot(c.x - a.x, c.y - a.y);
        if (length <= 0.0F) {
            continue;
        }
        const FacadeLayout layout = facadeLayout(length, style.floorsTop);
        // Seen from outside, a is the left end of the wall, and u grows to
        // the right. A whole number of cells from a cell edge gives whole
        // windows.
        const int column = pickIndex(kFacadeBaysPerTexture, style.osmId,
                                     kBayColumnSalt + static_cast<std::uint32_t>(i));
        float uA = static_cast<float>(column) * kCellU;
        float uC = uA + (static_cast<float>(layout.bays) * kCellU);
        if (layout.bays == 0) {
            // Too short for a window: center it on the plain strip at a cell edge.
            const float half = length / kFacadeBayWidth * kCellU / 2.0F;
            uC = uA + half;
            uA -= half;
        }
        // Image rows go down, so v shrinks going up the wall. Each floor
        // spans exactly one cell row. Above floorsTop (a parapet), the wall
        // shows the plain bottom strip of the next row. That strip is
        // measured at the texture's own scale, not the floor height. A low
        // building squeezes its one floor, and at that scale the parapet
        // would reach up into the next row's sill and glass.
        const float vFloorsTop =
            style.vGround - (static_cast<float>(layout.floors) * kCellV); // a cell-row line
        const auto vAt = [&](float height) {
            if (height > style.floorsTop) {
                return vFloorsTop - ((height - style.floorsTop) / kFacadeFloorHeight * kCellV);
            }
            return style.vGround - (height / layout.floorHeight * kCellV);
        };
        // The wall faces the right side of the edge a -> c: (dy, -dx).
        const Rgba lit = scale(style.tint, sunShade({c.y - a.y, -(c.x - a.x)}));
        const Rgba foot = grimed(lit);
        const auto corner = [&vAt](Vec2 p, float u, float height, Rgba color) {
            return Vertex{groundToRender(p, height), {u, vAt(height)}, color};
        };
        // a, c, then up: counter-clockwise seen from outside.
        addQuad(mesh, corner(a, uA, 0.0F, foot), corner(c, uC, 0.0F, foot), corner(c, uC, mid, lit),
                corner(a, uA, mid, lit));
        // The UVs change scale at floorsTop, so the wall is split there. A
        // single quad would spread one scale over both parts.
        const float upper = parapet ? style.floorsTop : top;
        addQuad(mesh, corner(a, uA, mid, lit), corner(c, uC, mid, lit), corner(c, uC, upper, lit),
                corner(a, uA, upper, lit));
        if (parapet) {
            addQuad(mesh, corner(a, uA, upper, lit), corner(c, uC, upper, lit),
                    corner(c, uC, top, lit), corner(a, uA, top, lit));
        }
    }
}

// The left (inner) normal of the edge a -> b, or zero for an empty edge.
Vec2 innerNormal(Vec2 a, Vec2 b) {
    const float length = std::hypot(b.x - a.x, b.y - a.y);
    if (length <= 0.0F) {
        return {};
    }
    return {-(b.y - a.y) / length, (b.x - a.x) / length};
}

// The counter-clockwise ring moved `inset` meters inward. Each corner moves
// along the middle direction of its two edges, so the band between the two
// rings is equally wide everywhere. Very sharp corners would shoot far
// away, so a corner never moves more than twice the inset.
std::vector<Vec2> moveRingInward(std::span<const Vec2> ring, float inset) {
    const std::size_t n = ring.size();
    std::vector<Vec2> inner;
    inner.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2 p = ring[i];
        const Vec2 n1 = innerNormal(ring[(i + n - 1) % n], p);
        const Vec2 n2 = innerNormal(p, ring[(i + 1) % n]);
        const Vec2 sum{n1.x + n2.x, n1.y + n2.y};
        const float length = std::hypot(sum.x, sum.y);
        if (length <= 0.0F) {
            inner.push_back(p); // the ring turns right back: leave the corner
            continue;
        }
        const Vec2 middle{sum.x / length, sum.y / length};
        const float cosine = std::max(
            {(middle.x * n1.x) + (middle.y * n1.y), (middle.x * n2.x) + (middle.y * n2.y), 0.5F});
        inner.push_back({p.x + (middle.x * inset / cosine), p.y + (middle.y * inset / cosine)});
    }
    return inner;
}

// The distance from p to the segment a-b.
float distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab{b.x - a.x, b.y - a.y};
    const float lengthSquared = (ab.x * ab.x) + (ab.y * ab.y);
    float t = 0.0F; // how far along a-b the nearest point is, from 0 to 1
    if (lengthSquared > 0.0F) {
        t = std::clamp((((p.x - a.x) * ab.x) + ((p.y - a.y) * ab.y)) / lengthSquared, 0.0F, 1.0F);
    }
    return std::hypot(p.x - (a.x + (t * ab.x)), p.y - (a.y + (t * ab.y)));
}

// The shortest distance between the segments a-b and c-d.
float distanceBetweenSegments(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    // Which side of a line a point is on: the sign of a cross product.
    const auto side = [](Vec2 from, Vec2 to, Vec2 p) {
        return ((to.x - from.x) * (p.y - from.y)) - ((to.y - from.y) * (p.x - from.x));
    };
    // c and d on opposite sides of a-b, and a and b on opposite sides of
    // c-d: the segments cross.
    if (side(a, b, c) * side(a, b, d) < 0.0F && side(c, d, a) * side(c, d, b) < 0.0F) {
        return 0.0F;
    }
    // Otherwise the nearest points include an end of one of the segments.
    return std::min({distanceToSegment(a, c, d), distanceToSegment(b, c, d),
                     distanceToSegment(c, a, b), distanceToSegment(d, a, b)});
}

// True when the inset ring `inner` folds over itself. Edge i of `inner` is
// edge i of `outer` moved inward, so on a good inset ring:
// - each inner edge points the same way as its outer edge. Where the
//   footprint is thinner than two insets, the two sides cross over and an
//   inner edge turns around;
// - each inner edge keeps a whole inset away from every outer edge except
//   its own and the two next to it. Where a thin neck joins two parts of a
//   footprint, the inner edge of one side comes too close to the other side.
bool insetFolds(std::span<const Vec2> outer, std::span<const Vec2> inner, float inset) {
    const std::size_t n = outer.size();
    // A little slack for float rounding.
    const float minDistance = 0.99F * inset;
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t next = (i + 1) % n;
        const Vec2 outerEdge{outer[next].x - outer[i].x, outer[next].y - outer[i].y};
        const Vec2 innerEdge{inner[next].x - inner[i].x, inner[next].y - inner[i].y};
        const bool hasLength = outerEdge.x != 0.0F || outerEdge.y != 0.0F;
        if (hasLength && (outerEdge.x * innerEdge.x) + (outerEdge.y * innerEdge.y) <= 0.0F) {
            return true;
        }
        for (std::size_t j = 0; j < n; ++j) {
            const bool neighbor = j == i || j == next || (j + 1) % n == i;
            if (!neighbor && distanceBetweenSegments(inner[i], inner[next], outer[j],
                                                     outer[(j + 1) % n]) < minDistance) {
                return true;
            }
        }
    }
    return false;
}

// The parapet of a flat roof: a low wall from the slab up to `top`. Its outer
// side is part of the outer walls. This adds its flat top and its inner
// side. Both show the plain strip along the bottom of the facade cells (see
// kFacadeFootMargin), so no window shows on them. `inner` is the ring moved
// inward by the parapet's width.
void addParapet(MeshData& mesh, std::span<const Vec2> ring, std::span<const Vec2> inner, float slab,
                float top) {
    const Rgba tint = tintToward(kFacadeWallBase, kParapet);
    // UVs at the texture's own scale. v = 1 is a cell's bottom edge.
    const auto u = [](float meters) { return meters / kFacadeBayWidth * kCellU; };
    const auto v = [](float metersUp) { return 1.0F - (metersUp / kFacadeFloorHeight * kCellV); };
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const std::size_t j = (i + 1) % ring.size();
        const float outerLength = std::hypot(ring[j].x - ring[i].x, ring[j].y - ring[i].y);
        // a, c, c', a' turns left at every corner, so the top faces up.
        addQuad(mesh, {groundToRender(ring[i], top), {0.0F, v(0.0F)}, tint},
                {groundToRender(ring[j], top), {u(outerLength), v(0.0F)}, tint},
                {groundToRender(inner[j], top), {u(outerLength), v(kParapetWidth)}, tint},
                {groundToRender(inner[i], top), {0.0F, v(kParapetWidth)}, tint});

        // The inner side faces the middle of the roof. Walking the inner
        // edge backward, from j to i, puts the roof on its right.
        const Vec2 a = inner[j];
        const Vec2 c = inner[i];
        const float length = std::hypot(c.x - a.x, c.y - a.y);
        if (length <= 0.0F) {
            continue;
        }
        const Rgba shaded = scale(tint, sunShade({c.y - a.y, -(c.x - a.x)}));
        addQuad(mesh, {groundToRender(a, slab), {0.0F, v(0.0F)}, shaded},
                {groundToRender(c, slab), {u(length), v(0.0F)}, shaded},
                {groundToRender(c, top), {u(length), v(top - slab)}, shaded},
                {groundToRender(a, top), {0.0F, v(top - slab)}, shaded});
    }
}

// The sloped faces of a hip roof. Each face is shaded by the way it faces
// the sun, and gets its own UVs, so the tiles run down its slope:
// - v is the distance up the slope from the eave, where the texture's tile
//   rows start (v = 0);
// - u runs along the eave, and grows away from the sun. Each tile's lit
//   side is its low-u side, so that side faces the sun.
void addHipRoof(MeshData& mesh, std::span<const Vec2> ring, const BuildingShape& shape, Rgba tint) {
    for (const Triangle3& t : hipRoofTriangles(ring, shape)) {
        // The face normal is the cross product (b - a) x (c - a). Its x and z
        // parts tell which way the face looks along the ground (z = -north).
        const Vec3 e1{t.b.x - t.a.x, t.b.y - t.a.y, t.b.z - t.a.z};
        const Vec3 e2{t.c.x - t.a.x, t.c.y - t.a.y, t.c.z - t.a.z};
        const Vec2 facing{(e1.y * e2.z) - (e1.z * e2.y), -((e1.x * e2.y) - (e1.y * e2.x))};
        const float up = upwardArea2(t); // the normal's y part
        const float run = std::hypot(facing.x, facing.y);
        const Rgba color = scale(tint, sunShade(facing));
        if (run <= 0.0F || up <= 0.0F) {
            mesh.addTriangle(t.a, t.b, t.c, color); // not a slope: cannot happen for a hip roof
            continue;
        }
        // Along the eave: at right angles to `facing`, pointing away from the sun.
        Vec2 along{-facing.y / run, facing.x / run};
        if ((along.x * kTowardSun.x) + (along.y * kTowardSun.y) > 0.0F) {
            along = {-along.x, -along.y};
        }
        // Meters up the slope per meter of height: 1 / sin(slope angle).
        const float slopePerHeight = std::hypot(run, up) / run;
        const auto corner = [&](Vec3 p) {
            const float u =
                ((p.x * along.x) - (p.z * along.y)) / kTileTextureMeters; // p.z = -north
            const float v = (p.y - shape.wallHeight) * slopePerHeight / kTileTextureMeters;
            return Vertex{p, {u, v}, color};
        };
        mesh.addTriangle(corner(t.a), corner(t.b), corner(t.c));
    }
}

// A dark strip of cap tiles along the ridge of a hip roof, in `color`.
void addRidgeCap(MeshData& mesh, const BuildingShape& shape, Rgba color) {
    const Vec2 a = shape.ridgeStart;
    const Vec2 b = shape.ridgeEnd;
    const float length = std::hypot(b.x - a.x, b.y - a.y);
    if (length <= 0.0F) {
        return; // a square house: its four faces meet in one point
    }
    // Half the cap's width, toward the left of a -> b.
    const float half = kRidgeCapWidth / 2.0F / length;
    const Vec2 side{(a.y - b.y) * half, (b.x - a.x) * half};
    const Vec2 aRight{a.x - side.x, a.y - side.y};
    const Vec2 bRight{b.x - side.x, b.y - side.y};
    const Vec2 bLeft{b.x + side.x, b.y + side.y};
    const Vec2 aLeft{a.x + side.x, a.y + side.y};
    const float height = shape.topHeight + kRidgeCapLift;
    // Along the right side, then back along the left: counter-clockwise, so it faces up.
    mesh.addGroundTriangle(aRight, bRight, bLeft, height, color);
    mesh.addGroundTriangle(aRight, bLeft, aLeft, height, color);
}

} // namespace

std::optional<std::vector<Vec2>> insetRing(std::span<const Vec2> ring, float inset) {
    std::vector<Vec2> inner = moveRingInward(ring, inset);
    if (insetFolds(ring, inner, inset)) {
        return std::nullopt;
    }
    return inner;
}

void MeshData::addTriangle(Vec3 a, Vec3 b, Vec3 c, Rgba color) {
    positions.insert(positions.end(), {a, b, c});
    uvs.insert(uvs.end(), 3, Vec2{});
    colors.insert(colors.end(), {color, color, color});
}

void MeshData::addTriangle(const Vertex& a, const Vertex& b, const Vertex& c) {
    positions.insert(positions.end(), {a.position, b.position, c.position});
    uvs.insert(uvs.end(), {a.uv, b.uv, c.uv});
    colors.insert(colors.end(), {a.color, b.color, c.color});
}

void MeshData::addGroundTriangle(Vec2 a, Vec2 b, Vec2 c, float height, Rgba color) {
    positions.insert(positions.end(), {groundToRender(a, height), groundToRender(b, height),
                                       groundToRender(c, height)});
    uvs.insert(uvs.end(), {groundUv(a), groundUv(b), groundUv(c)});
    colors.insert(colors.end(), {color, color, color});
}

Vec2 groundUv(Vec2 ground) {
    // Image row 0 is the top of a texture, and v = 0 is row 0. So v must
    // shrink toward the north for the top of the texture to face north.
    return {ground.x / kGroundTextureMeters, -ground.y / kGroundTextureMeters};
}

std::optional<SurfaceTexture> materialTexture(Material material) {
    switch (material) {
    case Material::Plain:
        return std::nullopt;
    case Material::Asphalt:
        return SurfaceTexture::Asphalt;
    case Material::SidewalkPavers:
        return SurfaceTexture::SidewalkPavers;
    case Material::SharedStreetPavers:
        return SurfaceTexture::SharedStreetPavers;
    case Material::Lawn:
        return SurfaceTexture::Lawn;
    case Material::YardGround:
        return SurfaceTexture::YardGround;
    case Material::BareEarth:
        return SurfaceTexture::BareEarth;
    case Material::Footpath:
        return SurfaceTexture::Footpath;
    case Material::Walls:
        return SurfaceTexture::Facade;
    case Material::RoofTiles:
        return SurfaceTexture::RoofTiles;
    case Material::FlatRoof:
        return SurfaceTexture::FlatRoof;
    }
    return std::nullopt;
}

FacadeLayout facadeLayout(float length, float floorsTop) {
    FacadeLayout layout;
    // Rounding to the nearest whole number keeps each bay and each floor
    // close to its real size: at most half a bay or half a floor off,
    // shared out over the whole wall.
    layout.bays = std::max(0, static_cast<int>(std::lround(length / kFacadeBayWidth)));
    layout.floors = std::max(1, static_cast<int>(std::lround(floorsTop / kFacadeFloorHeight)));
    layout.floorHeight =
        floorsTop > 0.0F ? floorsTop / static_cast<float>(layout.floors) : kFacadeFloorHeight;
    return layout;
}

MeshData& MeshBatcher::meshFor(int step, Material material) {
    // operator[] makes an empty mesh the first time a key is used.
    return meshes_[{step, material}];
}

std::vector<MaterialMesh> MeshBatcher::takeMeshes() {
    std::vector<MaterialMesh> result;
    for (auto& [key, mesh] : meshes_) {
        if (!mesh.positions.empty()) {
            // std::move hands the mesh's arrays over instead of copying them.
            result.push_back({key.second, std::move(mesh)});
        }
    }
    meshes_.clear();
    return result;
}

std::vector<MaterialMesh> buildBuildingMeshes(std::span<const MapBuilding> buildings) {
    MeshBatcher batcher;
    // A std::map never moves its elements when it grows, so these references
    // stay valid.
    MeshData& walls = batcher.meshFor(0, Material::Walls);
    MeshData& tiles = batcher.meshFor(0, Material::RoofTiles);
    MeshData& slabs = batcher.meshFor(0, Material::FlatRoof);
    MeshData& ridges = batcher.meshFor(0, Material::Plain);
    for (const MapBuilding& b : buildings) {
        std::vector<Vec2> storage;
        const std::span<const Vec2> ring = counterClockwise(b.footprint, storage);
        if (ring.size() < 3 || b.height <= 0.0F) {
            continue;
        }
        const BuildingShape shape = shapeBuilding(b);
        const bool hip = shape.roof == RoofShape::Hip;
        const float top = shape.wallHeight;
        // A flat roof gets a parapet when the footprint is wide enough for
        // one. A very thin footprint would fold the parapet over itself, so
        // its slab sits right on top of the walls instead.
        const std::optional<std::vector<Vec2>> parapet =
            hip ? std::nullopt : insetRing(ring, kParapetWidth);
        const float slab = parapet ? slabHeight(top) : top;

        FacadeStyle style{};
        style.tint = tintToward(kFacadeWallBase, pickColor(kWallPalette, b.osmId, kWallColorSalt));
        style.floorsTop = slab; // a hip roof has no slab: this is the top of its walls
        style.vGround =
            static_cast<float>(pickIndex(kFacadeFloorsPerTexture, b.osmId, kFloorRowSalt)) * kCellV;
        style.osmId = b.osmId;
        addOuterWalls(walls, ring, top, style);

        if (hip) {
            const Rgba tile = pickColor(kTilePalette, b.osmId, kTileColorSalt);
            addHipRoof(tiles, ring, shape, tintToward(kRoofTileBase, tile));
            // The cap follows the house's own tile color, so it stays darker
            // than the tiles next to it whichever color the house has.
            addRidgeCap(ridges, shape, scale(tile, kRidgeShade));
        } else {
            // Some slabs are a little darker: older or dirtier concrete.
            const auto gray =
                static_cast<std::uint8_t>(232.0F + (23.0F * buildingNoise(b.osmId, kConcreteSalt)));
            addFlatPolygon(slabs, ring, slab, {gray, gray, gray, 255});
            if (parapet) {
                addParapet(walls, ring, *parapet, slab, top);
            }
        }
    }
    return batcher.takeMeshes();
}

MaterialMesh buildGroundMesh(const CityInfo& city) {
    const Vec2 min{city.boundsMin.x - kGroundMargin, city.boundsMin.y - kGroundMargin};
    const Vec2 max{city.boundsMax.x + kGroundMargin, city.boundsMax.y + kGroundMargin};
    MaterialMesh ground{Material::BareEarth, {}};
    // Both triangles are counter-clockwise on the ground, so they face up.
    ground.mesh.addGroundTriangle(min, {max.x, min.y}, max, 0.0F, kNoTint);
    ground.mesh.addGroundTriangle(min, max, {min.x, max.y}, 0.0F, kNoTint);
    return ground;
}

std::vector<MaterialMesh> buildRoadMeshes(std::span<const Road> roads) {
    MeshBatcher batcher;
    for (const Road& road : roads) {
        const std::span<const Vec2> points = road.points;
        const float half = road.width / 2.0F;
        const float height = roadHeight(road);
        const SurfaceLook look = roadLook(road);
        const Rgba color = look.tint;
        MeshData& mesh = batcher.meshFor(roadStep(road), look.material);
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            const Vec2 p = points[i];
            const Vec2 q = points[i + 1];
            const float dx = q.x - p.x;
            const float dy = q.y - p.y;
            const float len = std::sqrt((dx * dx) + (dy * dy));
            if (len <= 0.0F) {
                continue;
            }
            // Left side of the direction p -> q.
            const Vec2 offset{-dy / len * half, dx / len * half};
            const Vec2 pl{p.x + offset.x, p.y + offset.y};
            const Vec2 pr{p.x - offset.x, p.y - offset.y};
            const Vec2 ql{q.x + offset.x, q.y + offset.y};
            const Vec2 qr{q.x - offset.x, q.y - offset.y};
            // pr -> qr -> ql is counter-clockwise on the ground, so it faces up.
            mesh.addGroundTriangle(pr, qr, ql, height, color);
            mesh.addGroundTriangle(pr, ql, pl, height, color);
        }
        for (const Vec2 p : points) {
            addDisc(mesh, p, half, height, color);
        }
    }
    return batcher.takeMeshes();
}

std::vector<int> landUseDrawSteps(std::span<const LandUse> areas) {
    // Boxes stand in for the real shapes: if two boxes do not overlap, the
    // shapes cannot either. Two shapes may miss each other inside overlapping
    // boxes. Then they just get different steps, which costs a draw call.
    std::vector<Box> boxes;
    boxes.reserve(areas.size());
    for (const LandUse& area : areas) {
        boxes.push_back(boundsOf(area.polygon));
    }
    // Each area is checked against every earlier one. That is n * n / 2 box
    // checks: about 110,000 for Rosh HaAyin's 470 areas, once at load.
    std::vector<int> steps(areas.size(), 0);
    for (std::size_t later = 0; later < areas.size(); ++later) {
        const SurfaceLook look = landUseLook(areas[later].kind);
        for (std::size_t earlier = 0; earlier < later; ++earlier) {
            // Two areas that look the same give the same pixels where they
            // overlap, so their order does not matter.
            if (landUseLook(areas[earlier].kind) != look &&
                overlaps(boxes[earlier], boxes[later])) {
                steps[later] = std::max(steps[later], steps[earlier] + 1);
            }
        }
    }
    return steps;
}

std::vector<MaterialMesh> buildLandUseMeshes(std::span<const LandUse> areas) {
    const std::vector<int> steps = landUseDrawSteps(areas);
    MeshBatcher batcher;
    for (std::size_t i = 0; i < areas.size(); ++i) {
        const SurfaceLook look = landUseLook(areas[i].kind);
        addFlatPolygon(batcher.meshFor(steps[i], look.material), areas[i].polygon,
                       kLandUseLayerHeight, look.tint);
    }
    return batcher.takeMeshes();
}

} // namespace haganav::core
