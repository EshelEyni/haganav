#include "core/map/building_shape.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/rooftop_props.hpp"
#include "core/map/sun_shadow.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// The art direction colors of the props.
constexpr Rgba kPanel{0x25, 0x33, 0x48, 255};
constexpr Rgba kPanelSheen{0x5c, 0x6b, 0x78, 255};
constexpr Rgba kFrame{0x9e, 0xa3, 0xa8, 255};
constexpr Rgba kTank{0xc9, 0xc7, 0xc0, 255};
constexpr Rgba kAcBody{0xb9, 0xbc, 0xbf, 255};
constexpr Rgba kAcFan{0x7d, 0x81, 0x85, 255};

MapBuilding makeBuilding(std::int64_t id, std::string kind, float height, std::vector<Vec2> ring) {
    MapBuilding b;
    b.osmId = id;
    b.kind = std::move(kind);
    b.height = height;
    b.footprint = std::move(ring);
    return b;
}

// The ring turned by `degrees` around the origin, then moved a little, so
// its walls do not run along the axes.
std::vector<Vec2> turned(const std::vector<Vec2>& ring, float degrees) {
    const float a = degrees * std::numbers::pi_v<float> / 180.0F;
    std::vector<Vec2> out;
    for (const Vec2 p : ring) {
        out.push_back({(p.x * std::cos(a)) - (p.y * std::sin(a)) + 100.0F,
                       (p.x * std::sin(a)) + (p.y * std::cos(a)) - 40.0F});
    }
    return out;
}

// Flat roofs of many shapes, sizes and angles. Neither "apartments" nor
// "school" is a house kind, so every one gets a flat roof.
std::vector<MapBuilding> flatRoofs() {
    const std::vector<std::vector<Vec2>> shapes{
        {{0, 0}, {16, 0}, {16, 12}, {0, 12}},                     // a small block
        {{0, 0}, {40, 0}, {40, 25}, {0, 25}},                     // a big block
        {{0, 0}, {30, 0}, {30, 12}, {12, 12}, {12, 30}, {0, 30}}, // an L
        {{0, 0}, {36, 0}, {36, 24}, {26, 24}, {26, 10}, {10, 10}, {10, 24}, {0, 24}}, // a U
        {{0, 0}, {20, -4}, {34, 6}, {30, 22}, {12, 26}, {-2, 14}}, // six odd walls
        {{0, 0}, {40, 0}, {40, 5}, {0, 5}},                        // long and thin
    };
    std::vector<MapBuilding> buildings;
    std::int64_t id = 1;
    for (const std::vector<Vec2>& shape : shapes) {
        for (const float degrees : {0.0F, 23.0F, 67.0F}) {
            for (const char* kind : {"apartments", "school"}) {
                for (int copy = 0; copy < 4; ++copy) {
                    buildings.push_back(makeBuilding(id++, kind, 12.0F, turned(shape, degrees)));
                }
            }
        }
    }
    return buildings;
}

// Houses that get a hip roof, turned many ways. 6 m means "no height in
// OSM", so the game guesses a house height.
std::vector<MapBuilding> hipHouses() {
    std::vector<MapBuilding> houses;
    for (std::int64_t id = 1; id <= 400; ++id) {
        const auto degrees = static_cast<float>((id * 37) % 360);
        MapBuilding b =
            makeBuilding(id, "house", 6.0F, turned({{0, 0}, {14, 0}, {14, 9}, {0, 9}}, degrees));
        if (shapeBuilding(b).roof == RoofShape::Hip) {
            houses.push_back(std::move(b));
        }
    }
    return houses;
}

float cross(Vec2 a, Vec2 b) {
    return (a.x * b.y) - (a.y * b.x);
}

Vec2 minus(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

// The ground point under a render-space position.
Vec2 groundOf(Vec3 p) {
    return {p.x, -p.z};
}

bool insideRing(Vec2 p, const std::vector<Vec2>& ring) {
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

float distanceToEdges(Vec2 p, const std::vector<Vec2>& ring) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % ring.size()];
        const Vec2 ab = minus(b, a);
        const float t =
            std::clamp(((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / ((ab.x * ab.x) + (ab.y * ab.y)),
                       0.0F, 1.0F);
        best = std::min(best, std::hypot(p.x - (a.x + (ab.x * t)), p.y - (a.y + (ab.y * t))));
    }
    return best;
}

// True when p is inside the ground triangle a, b, c (either winding), more
// than `margin` inside each edge.
bool insideTriangle(Vec2 p, Vec2 a, Vec2 b, Vec2 c, float margin = 0.0F) {
    const float sign = cross(minus(b, a), minus(c, a)) >= 0.0F ? 1.0F : -1.0F;
    const std::array<std::pair<Vec2, Vec2>, 3> edges{{{a, b}, {b, c}, {c, a}}};
    return std::ranges::all_of(edges, [&](const std::pair<Vec2, Vec2>& e) {
        const Vec2 edge = minus(e.second, e.first);
        const float length = std::hypot(edge.x, edge.y);
        return sign * cross(edge, minus(p, e.first)) > margin * length;
    });
}

// The height of the tiled roof over ground point p: the highest roof face
// above it. Nothing when p is not under the roof.
std::optional<float> roofHeightAt(Vec2 p, const MapBuilding& b) {
    std::optional<float> best;
    for (const Triangle3& t : hipRoofTriangles(b.footprint, shapeBuilding(b))) {
        const Vec2 a = groundOf(t.a);
        const Vec2 bb = groundOf(t.b);
        const Vec2 c = groundOf(t.c);
        const float area = cross(minus(bb, a), minus(c, a));
        const float wb = cross(minus(p, a), minus(c, a)) / area;
        const float wc = cross(minus(bb, a), minus(p, a)) / area;
        const float wa = 1.0F - wb - wc;
        constexpr float kEdge = -1e-4F;
        if (wa >= kEdge && wb >= kEdge && wc >= kEdge) {
            const float height = (wa * t.a.y) + (wb * t.b.y) + (wc * t.c.y);
            best = std::max(best.value_or(height), height);
        }
    }
    return best;
}

MeshData meshOf(const RoofProp& prop) {
    MeshData mesh;
    addRoofProp(mesh, prop);
    return mesh;
}

// Every tile's mesh in one mesh, in tile order.
MeshData allTiles(const std::vector<RoofPropTile>& tiles) {
    MeshData all;
    for (const RoofPropTile& tile : tiles) {
        all.positions.insert(all.positions.end(), tile.mesh.positions.begin(),
                             tile.mesh.positions.end());
        all.uvs.insert(all.uvs.end(), tile.mesh.uvs.begin(), tile.mesh.uvs.end());
        all.colors.insert(all.colors.end(), tile.mesh.colors.begin(), tile.mesh.colors.end());
    }
    return all;
}

// True when the two rectangles have a gap of at least `gap` between them
// along one of their side directions (the "separating axis" test).
bool separated(const RoofProp& a, const RoofProp& b, float gap) {
    const std::array<Vec2, 4> ca = propCorners(a);
    const std::array<Vec2, 4> cb = propCorners(b);
    const std::array<Vec2, 4> axes{a.front, Vec2{a.front.y, -a.front.x}, b.front,
                                   Vec2{b.front.y, -b.front.x}};
    return std::ranges::any_of(axes, [&](Vec2 axis) {
        const auto span = [&](const std::array<Vec2, 4>& corners) {
            float low = std::numeric_limits<float>::infinity();
            float high = -low;
            for (const Vec2 c : corners) {
                const float d = (c.x * axis.x) + (c.y * axis.y);
                low = std::min(low, d);
                high = std::max(high, d);
            }
            return std::pair{low, high};
        };
        const auto [aLow, aHigh] = span(ca);
        const auto [bLow, bHigh] = span(cb);
        return bLow - aHigh >= gap || aLow - bHigh >= gap;
    });
}

// The normal (not normalized) of triangle i in a mesh.
Vec3 normalOf(const MeshData& mesh, std::size_t i) {
    const Vec3 a = mesh.positions.at(i * 3);
    const Vec3 b = mesh.positions.at((i * 3) + 1);
    const Vec3 c = mesh.positions.at((i * 3) + 2);
    const Vec3 u{b.x - a.x, b.y - a.y, b.z - a.z};
    const Vec3 v{c.x - a.x, c.y - a.y, c.z - a.z};
    return {(u.y * v.z) - (u.z * v.y), (u.z * v.x) - (u.x * v.z), (u.x * v.y) - (u.y * v.x)};
}

} // namespace

TEST_CASE("flat roof props stand on the slab, inside the parapet") {
    std::size_t heaters = 0;
    std::size_t units = 0;
    for (const MapBuilding& b : flatRoofs()) {
        const BuildingShape shape = shapeBuilding(b);
        REQUIRE(shape.roof == RoofShape::Flat);
        const float slab = slabHeight(shape.wallHeight);
        // The parapet's inner edge, as the building mesh builds it.
        const std::optional<std::vector<Vec2>> insideParapet =
            insetRing(b.footprint, kParapetWidth);
        REQUIRE(insideParapet.has_value());
        for (const RoofProp& prop : placeRoofProps(b)) {
            (prop.kind == RoofPropKind::SolarHeater ? heaters : units) += 1;
            CHECK(prop.baseHeight == doctest::Approx(slab));
            CHECK(prop.slope == 0.0F);
            for (const Vec2 corner : propCorners(prop)) {
                // Inside the slab, and inside the parapet, with a little
                // room to spare.
                CHECK(insideRing(corner, b.footprint));
                CHECK(insideRing(corner, *insideParapet));
                CHECK(distanceToEdges(corner, *insideParapet) >= kRoofPropParapetClearance - 1e-3F);
            }
            // Every corner of the prop's mesh lies over its rectangle, at or
            // above the slab, and no higher than the prop's height.
            const std::array<Vec2, 4> rectangle = propCorners(prop);
            for (const Vec3 v : meshOf(prop).positions) {
                const Vec2 g = groundOf(v);
                const bool over =
                    insideTriangle(g, rectangle[0], rectangle[1], rectangle[2], -1e-3F) ||
                    insideTriangle(g, rectangle[0], rectangle[2], rectangle[3], -1e-3F);
                CHECK(over);
                CHECK(v.y >= slab - 1e-4F);
                CHECK(v.y <= slab + prop.height + 1e-3F);
            }
        }
    }
    // The roofs get plenty of both kinds.
    CHECK(heaters > 100);
    CHECK(units > 100);
}

TEST_CASE("props on one roof never overlap and keep a gap") {
    std::size_t pairs = 0;
    for (const MapBuilding& b : flatRoofs()) {
        const std::vector<RoofProp> props = placeRoofProps(b);
        for (std::size_t i = 0; i < props.size(); ++i) {
            for (std::size_t k = i + 1; k < props.size(); ++k) {
                CHECK(separated(props[i], props[k], kRoofPropGap - 1e-3F));
                ++pairs;
            }
        }
    }
    CHECK(pairs > 100);
}

TEST_CASE("heaters on flat roofs face south, with the tank along their north edge") {
    std::size_t checked = 0;
    for (const MapBuilding& b : flatRoofs()) {
        for (const RoofProp& prop : placeRoofProps(b)) {
            if (prop.kind != RoofPropKind::SolarHeater) {
                continue;
            }
            CHECK(prop.front.x == doctest::Approx(0.0F));
            CHECK(prop.front.y == doctest::Approx(-1.0F));
            // The tank is the highest part, and it lies north of the middle.
            // The panel's low edge is in the south: the southmost corner is
            // lower than the northmost one.
            const MeshData mesh = meshOf(prop);
            const auto highest =
                std::ranges::max_element(mesh.positions, [](Vec3 a, Vec3 b) { return a.y < b.y; });
            CHECK(groundOf(*highest).y > prop.center.y + (prop.halfDepth / 2.0F));
            const auto [southmost, northmost] = std::ranges::minmax_element(
                mesh.positions, [](Vec3 a, Vec3 b) { return groundOf(a).y < groundOf(b).y; });
            CHECK(southmost->y < northmost->y);
            ++checked;
        }
    }
    CHECK(checked > 100);
}

TEST_CASE("a bigger flat roof gets more props, and homes get more heaters") {
    const auto count = [](const std::vector<Vec2>& ring, const char* kind, RoofPropKind which) {
        std::size_t total = 0;
        for (std::int64_t id = 1; id <= 40; ++id) {
            for (const RoofProp& prop : placeRoofProps(makeBuilding(id, kind, 12.0F, ring))) {
                if (prop.kind == which) {
                    ++total;
                }
            }
        }
        return total;
    };
    const std::vector<Vec2> small{{0, 0}, {15, 0}, {15, 14}, {0, 14}};
    const std::vector<Vec2> big{{0, 0}, {40, 0}, {40, 30}, {0, 30}};
    CHECK(count(big, "apartments", RoofPropKind::SolarHeater) >
          2 * count(small, "apartments", RoofPropKind::SolarHeater));
    CHECK(count(big, "apartments", RoofPropKind::AcUnit) >
          count(small, "apartments", RoofPropKind::AcUnit));
    // Homes get more heaters than schools. Schools get more AC units.
    CHECK(count(big, "apartments", RoofPropKind::SolarHeater) >
          2 * count(big, "school", RoofPropKind::SolarHeater));
    CHECK(count(big, "school", RoofPropKind::AcUnit) >
          count(big, "apartments", RoofPropKind::AcUnit));
}

TEST_CASE("some tiled roofs get a heater, just above the roof face") {
    const std::vector<MapBuilding> houses = hipHouses();
    REQUIRE(houses.size() > 100);
    std::size_t withHeater = 0;
    for (const MapBuilding& b : houses) {
        const std::vector<RoofProp> props = placeRoofProps(b);
        REQUIRE(props.size() <= 1);
        if (props.empty()) {
            continue;
        }
        ++withHeater;
        const RoofProp& heater = props.front();
        CHECK(heater.kind == RoofPropKind::SolarHeater);
        CHECK(heater.slope > 0.0F);
        CHECK(heater.front.y <= -0.5F); // it faces south, or close to it
        float lowest = std::numeric_limits<float>::infinity();
        for (const Vec3 v : meshOf(heater).positions) {
            const Vec2 g = groundOf(v);
            CHECK(insideRing(g, b.footprint)); // inside the roof outline
            const std::optional<float> roof = roofHeightAt(g, b);
            REQUIRE(roof.has_value());
            const float above = v.y - *roof;
            CHECK(above >= 0.05F);
            CHECK(above <= 1.0F);
            lowest = std::min(lowest, above);
        }
        CHECK(lowest <= 0.2F); // it lies on the tiles, not on a tall rack
    }
    // About 45% of tiled roofs get one.
    const double share = static_cast<double>(withHeater) / static_cast<double>(houses.size());
    CHECK(share > 0.3);
    CHECK(share < 0.6);
}

TEST_CASE("the same building always gets the same props") {
    std::vector<MapBuilding> buildings = flatRoofs();
    const std::vector<MapBuilding> houses = hipHouses();
    buildings.insert(buildings.end(), houses.begin(), houses.end());

    std::size_t differentFromNeighbor = 0;
    for (std::size_t i = 0; i < buildings.size(); ++i) {
        const std::vector<RoofProp> first = placeRoofProps(buildings[i]);
        const std::vector<RoofProp> second = placeRoofProps(buildings[i]);
        REQUIRE(first.size() == second.size());
        for (std::size_t k = 0; k < first.size(); ++k) {
            CHECK(first[k].kind == second[k].kind);
            CHECK(first[k].center.x == second[k].center.x);
            CHECK(first[k].center.y == second[k].center.y);
            CHECK(first[k].front.x == second[k].front.x);
            CHECK(first[k].front.y == second[k].front.y);
            CHECK(first[k].halfWidth == second[k].halfWidth);
            CHECK(first[k].halfDepth == second[k].halfDepth);
            CHECK(first[k].height == second[k].height);
        }
        // A copy with another id (the next building in the list has the
        // same shape) gets its own layout.
        const auto sameShape = [](const MapBuilding& a, const MapBuilding& b) {
            return std::ranges::equal(a.footprint, b.footprint,
                                      [](Vec2 p, Vec2 q) { return p.x == q.x && p.y == q.y; });
        };
        if (i + 1 < buildings.size() && sameShape(buildings[i], buildings[i + 1])) {
            const std::vector<RoofProp> next = placeRoofProps(buildings[i + 1]);
            const bool same =
                next.size() == first.size() &&
                std::ranges::equal(next, first, [](const RoofProp& a, const RoofProp& b) {
                    return a.center.x == b.center.x && a.center.y == b.center.y;
                });
            differentFromNeighbor += same ? 0 : 1;
        }
    }
    CHECK(differentFromNeighbor > 50);

    // The tiles are the same every time.
    const MeshData all = allTiles(buildRoofPropTiles(buildings));
    const MeshData again = allTiles(buildRoofPropTiles(buildings));
    REQUIRE(all.positions.size() == again.positions.size());
    for (std::size_t i = 0; i < all.positions.size(); ++i) {
        CHECK(all.positions[i].x == again.positions[i].x);
        CHECK(all.positions[i].y == again.positions[i].y);
        CHECK(all.positions[i].z == again.positions[i].z);
        CHECK(all.colors[i] == again.colors[i]);
    }
}

TEST_CASE("roof prop tiles hold every prop, inside their bounds") {
    std::vector<MapBuilding> buildings = flatRoofs();
    const std::vector<MapBuilding> houses = hipHouses();
    buildings.insert(buildings.end(), houses.begin(), houses.end());
    // Small tiles, so the props spread over many of them.
    constexpr float kTile = 16.0F;
    const std::vector<RoofPropTile> tiles = buildRoofPropTiles(buildings, kTile);
    REQUIRE(tiles.size() > 4);
    std::size_t triangles = 0;
    for (const RoofPropTile& tile : tiles) {
        CHECK(tile.mesh.triangleCount() > 0); // empty tiles are left out
        triangles += tile.mesh.triangleCount();
        for (const Vec3 v : tile.mesh.positions) {
            const Vec2 g = groundOf(v);
            CHECK(g.x >= tile.bounds.min.x - 1e-3F);
            CHECK(g.x <= tile.bounds.max.x + 1e-3F);
            CHECK(g.y >= tile.bounds.min.y - 1e-3F);
            CHECK(g.y <= tile.bounds.max.y + 1e-3F);
        }
    }
    // No prop is lost or drawn twice.
    std::size_t expected = 0;
    for (const MapBuilding& b : buildings) {
        for (const RoofProp& prop : placeRoofProps(b)) {
            expected += meshOf(prop).triangleCount();
        }
    }
    CHECK(triangles == expected);
}

TEST_CASE("props use only the art direction colors, shaded") {
    std::vector<MapBuilding> buildings = flatRoofs();
    const std::vector<MapBuilding> houses = hipHouses();
    buildings.insert(buildings.end(), houses.begin(), houses.end());
    const MeshData props = allTiles(buildRoofPropTiles(buildings));
    REQUIRE(props.colors.size() == props.positions.size());
    REQUIRE(props.uvs.size() == props.positions.size());

    // The base colors: the five doc colors, and the glass a little of the
    // way toward the doc's window reflection color (its sheen).
    std::vector<Rgba> bases{kFrame, kTank, kAcBody, kAcFan};
    for (int step = 0; step <= 40; ++step) {
        const float t = static_cast<float>(step) / 100.0F;
        const auto channel = [t](std::uint8_t a, std::uint8_t b) {
            return static_cast<std::uint8_t>(
                std::lround(static_cast<float>(a) + ((static_cast<float>(b) - a) * t)));
        };
        bases.push_back({channel(kPanel.r, kPanelSheen.r), channel(kPanel.g, kPanelSheen.g),
                         channel(kPanel.b, kPanelSheen.b), 255});
    }
    // A color is fine when it is one of the bases, made darker by the sun
    // shading (never by more than the walls get).
    const auto fromPalette = [&](Rgba c) {
        return std::ranges::any_of(bases, [&](Rgba base) {
            const float factor =
                static_cast<float>(c.r + c.g + c.b) / static_cast<float>(base.r + base.g + base.b);
            const auto near = [factor](std::uint8_t got, std::uint8_t want) {
                return std::abs(static_cast<float>(got) - (factor * static_cast<float>(want))) <=
                       2.0F;
            };
            return factor >= 1.0F - kMaxSunDarkening - 0.01F && factor <= 1.01F &&
                   near(c.r, base.r) && near(c.g, base.g) && near(c.b, base.b) && c.a == 255;
        });
    };
    for (const Rgba c : props.colors) {
        CHECK(fromPalette(c));
    }
}

TEST_CASE("prop triangles never face down, and stay few") {
    const MapBuilding block =
        makeBuilding(5, "apartments", 12.0F, {{0, 0}, {40, 0}, {40, 25}, {0, 25}});
    std::size_t heaters = 0;
    std::size_t units = 0;
    for (const RoofProp& prop : placeRoofProps(block)) {
        const MeshData mesh = meshOf(prop);
        for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
            const Vec3 n = normalOf(mesh, i);
            const float length = std::sqrt((n.x * n.x) + (n.y * n.y) + (n.z * n.z));
            CHECK(length > 0.0F);
            CHECK(n.y >= -1e-4F * length);
        }
        if (prop.kind == RoofPropKind::AcUnit) {
            CHECK(mesh.triangleCount() == 14); // a box (10) and a hexagon fan (4)
            ++units;
        } else {
            // The frame (2), the rack's sides (2), the glass (2 per
            // collector), and the tank (6).
            CHECK(mesh.triangleCount() >= 12);
            CHECK(mesh.triangleCount() <= 14);
            ++heaters;
        }
    }
    CHECK(heaters >= 3);
    CHECK(units >= 1);
}

TEST_CASE("prop sides are shaded by the sun, like walls") {
    RoofProp unit;
    unit.kind = RoofPropKind::AcUnit;
    unit.front = {0.0F, -1.0F};
    unit.halfWidth = 0.5F;
    unit.halfDepth = 0.4F;
    unit.height = 0.6F;
    const MeshData mesh = meshOf(unit);
    // Find the brightness of the south side (facing the sun's side) and
    // the north side (facing away).
    int south = -1;
    int north = -1;
    for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
        const Vec3 n = normalOf(mesh, i);
        const Rgba c = mesh.colors.at(i * 3);
        if (n.z > 0.0F && std::abs(n.y) < 1e-6F) {
            south = c.r; // render z is minus north
        } else if (n.z < 0.0F && std::abs(n.y) < 1e-6F) {
            north = c.r;
        }
    }
    REQUIRE(south > 0);
    REQUIRE(north > 0);
    CHECK(south > north);
    CHECK(static_cast<float>(north) >= (1.0F - kMaxSunDarkening) * kAcBody.r - 1.0F);
    CHECK(south == static_cast<int>(static_cast<float>(kAcBody.r) * sunShade({0.0F, -1.0F})));
}

TEST_CASE("tiny or broken buildings get no props") {
    CHECK(placeRoofProps(makeBuilding(1, "shed", 3.0F, {{0, 0}, {3, 0}, {3, 3}, {0, 3}})).empty());
    CHECK(placeRoofProps(makeBuilding(2, "apartments", 12.0F, {{0, 0}, {30, 0}})).empty());
    CHECK(placeRoofProps(makeBuilding(3, "apartments", 0.0F, {{0, 0}, {30, 0}, {30, 30}, {0, 30}}))
              .empty());
    // A roof too thin for a parapet has its slab on the wall tops. It gets
    // no props (its area is still above the shed limit).
    const MapBuilding thin =
        makeBuilding(5, "apartments", 12.0F, {{0, 0}, {50, 0}, {50, 0.6F}, {0, 0.6F}});
    REQUIRE_FALSE(insetRing(thin.footprint, kParapetWidth).has_value());
    CHECK(placeRoofProps(thin).empty());
    // A clockwise ring is turned around first, so it gets the same props.
    const MapBuilding ccw =
        makeBuilding(4, "apartments", 12.0F, {{0, 0}, {30, 0}, {30, 20}, {0, 20}});
    const MapBuilding cw =
        makeBuilding(4, "apartments", 12.0F, {{0, 20}, {30, 20}, {30, 0}, {0, 0}});
    CHECK(placeRoofProps(ccw).size() == placeRoofProps(cw).size());
}
