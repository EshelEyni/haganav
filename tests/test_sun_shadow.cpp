#include "core/map/building_shape.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/sun_shadow.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// Twice the signed area. Positive when a -> b -> c is counter-clockwise.
float area2(Vec2 a, Vec2 b, Vec2 c) {
    return ((b.x - a.x) * (c.y - a.y)) - ((b.y - a.y) * (c.x - a.x));
}

// Whether p is on the left of the line a -> b, or less than 1 mm to its
// right. The small margin lets a point that lies right on an edge count,
// even when float rounding puts it a hair outside.
bool leftOf(Vec2 a, Vec2 b, Vec2 p) {
    constexpr float kMargin = 0.001F; // meters
    return area2(a, b, p) >= -kMargin * std::hypot(b.x - a.x, b.y - a.y);
}

// Whether the shadow covers point p: p is inside (or on the edge of) any
// triangle. This is the same "coverage" the shadow mask records.
bool covered(const std::vector<GroundTriangle>& shadow, Vec2 p) {
    return std::ranges::any_of(shadow, [p](const GroundTriangle& t) {
        return leftOf(t.a, t.b, p) && leftOf(t.b, t.c, p) && leftOf(t.c, t.a, p);
    });
}

MapBuilding building(std::string kind, float height, std::vector<Vec2> footprint,
                     std::int64_t osmId = 7) {
    MapBuilding b;
    b.osmId = osmId;
    b.kind = std::move(kind);
    b.height = height;
    b.footprint = std::move(footprint);
    return b;
}

// A block of flats always gets a flat roof (it is not a house kind). 10 m
// is a real height from OSM, so shapeBuilding() keeps it.
MapBuilding flatBlock(std::vector<Vec2> footprint) {
    return building("apartments", 10.0F, std::move(footprint));
}

// A length x width rectangle, turned by `angle` radians around `center`.
// The corners are counter-clockwise.
std::vector<Vec2> rectangle(float length, float width, float angle, Vec2 center) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    std::vector<Vec2> ring;
    for (const Vec2 p : {Vec2{-length / 2, -width / 2}, Vec2{length / 2, -width / 2},
                         Vec2{length / 2, width / 2}, Vec2{-length / 2, width / 2}}) {
        ring.push_back({center.x + (p.x * c) - (p.y * s), center.y + (p.x * s) + (p.y * c)});
    }
    return ring;
}

// A small house. The OSM id picks its height and roof (see building_shape).
MapBuilding house(std::vector<Vec2> footprint, std::int64_t osmId) {
    return building("house", 6.0F, std::move(footprint), osmId);
}

// The first OSM id that gives this footprint a hip roof. Most ids do.
std::optional<std::int64_t> hipId(const std::vector<Vec2>& footprint) {
    for (std::int64_t id = 1; id <= 50; ++id) {
        if (shapeBuilding(house(footprint, id)).roof == RoofShape::Hip) {
            return id;
        }
    }
    return std::nullopt;
}

// Many footprints: turned rectangles in both windings, flat and hip roofed,
// an L shape, a triangle, and a building with a repeated point.
std::vector<MapBuilding> manyBuildings() {
    std::vector<MapBuilding> buildings;
    constexpr int kTurns = 24;
    for (int i = 0; i < kTurns; ++i) {
        const float angle = 2.0F * std::numbers::pi_v<float> * static_cast<float>(i) / kTurns;
        std::vector<Vec2> ring = rectangle(14.0F, 9.0F, angle, {3.0F, -2.0F});
        buildings.push_back(flatBlock(ring));
        buildings.push_back(house(ring, i + 1));
        std::ranges::reverse(ring); // clockwise: a bad file could do this
        buildings.push_back(flatBlock(ring));
        buildings.push_back(house(ring, i + 1));
    }
    buildings.push_back(flatBlock({{0, 0}, {20, 0}, {20, 8}, {8, 8}, {8, 20}, {0, 20}}));
    buildings.push_back(flatBlock({{0, 0}, {12, 0}, {4, 9}}));
    buildings.push_back(flatBlock({{0, 0}, {10, 0}, {10, 0}, {10, 10}, {0, 10}}));
    return buildings;
}

} // namespace

TEST_CASE("a point h meters high casts its shadow 0.50 h east and 0.36 h north") {
    const Vec2 foot{2.0F, -3.0F};
    const Vec2 shadow = shadowPoint(foot, 10.0F);
    CHECK(shadow.x == doctest::Approx(7.0F));
    CHECK(shadow.y == doctest::Approx(0.6F));
    // A point on the ground is its own shadow.
    CHECK(shadowPoint(foot, 0.0F).x == foot.x);
    CHECK(shadowPoint(foot, 0.0F).y == foot.y);
    // The shadow color: rgba(22, 20, 24, 0.52).
    CHECK(kShadowColor == Rgba{22, 20, 24, 133});
    CHECK(static_cast<float>(kShadowColor.a) / 255.0F == doctest::Approx(0.52F).epsilon(0.01));
}

TEST_CASE("a flat roof gives a flat shadow: the footprint swept by the sun offset") {
    // A 10 x 6 m block, 10 m tall. Its roof casts the footprint moved by
    // (5, 3.6) m, and the walls fill the space in between.
    const std::vector<GroundTriangle> shadow =
        buildingShadow(flatBlock({{0, 0}, {10, 0}, {10, 6}, {0, 6}}));
    REQUIRE_FALSE(shadow.empty());

    // The exact shadow: p is in it when p - t * (5, 3.6) is inside the
    // block for some t in [0, 1].
    const auto inExactShadow = [](Vec2 p) {
        const float tMin = std::max({0.0F, (p.x - 10.0F) / 5.0F, (p.y - 6.0F) / 3.6F});
        const float tMax = std::min({1.0F, p.x / 5.0F, p.y / 3.6F});
        return tMin <= tMax;
    };
    // Try a grid of points around the block, 0.37 m apart. Integer loop
    // counters keep the grid exact: adding 0.37 to a float again and again
    // would pile up rounding errors.
    int checked = 0;
    for (int i = 0; i < 65; ++i) {
        for (int j = 0; j < 49; ++j) {
            const float x = -4.0F + (0.37F * static_cast<float>(i));
            const float y = -4.0F + (0.37F * static_cast<float>(j));
            const Vec2 p{x, y};
            // Skip points right on the edge, where rounding could go either way.
            constexpr float kNear = 0.02F;
            const bool inside = inExactShadow(p);
            if (inExactShadow({x - kNear, y}) != inside ||
                inExactShadow({x + kNear, y}) != inside ||
                inExactShadow({x, y - kNear}) != inside ||
                inExactShadow({x, y + kNear}) != inside) {
                continue;
            }
            INFO("x = " << x << ", y = " << y);
            CHECK(covered(shadow, p) == inside);
            ++checked;
        }
    }
    CHECK(checked > 2000);

    // The far corner of the shadow is the roof corner (10, 6) moved by (5, 3.6).
    CHECK(covered(shadow, {14.9F, 9.5F}));
    CHECK_FALSE(covered(shadow, {15.1F, 9.7F}));
}

TEST_CASE("a point just north-east of a building is in its shadow") {
    const std::vector<GroundTriangle> shadow =
        buildingShadow(flatBlock({{0, 0}, {10, 0}, {10, 10}, {0, 10}}));
    CHECK(covered(shadow, {10.2F, 10.2F})); // north-east: the shadow side
    // The sun is in the south-west, so no shadow falls the other ways.
    CHECK_FALSE(covered(shadow, {-0.2F, -0.2F})); // south-west
    CHECK_FALSE(covered(shadow, {10.2F, -0.2F})); // south-east
    CHECK_FALSE(covered(shadow, {-0.2F, 10.2F})); // north-west
    // The ground under the building counts as shade too.
    CHECK(covered(shadow, {5.0F, 5.0F}));
}

TEST_CASE("every shadow triangle is counter-clockwise, seen from above") {
    int triangles = 0;
    for (const MapBuilding& b : manyBuildings()) {
        const std::vector<GroundTriangle> shadow = buildingShadow(b);
        CHECK_FALSE(shadow.empty());
        for (const GroundTriangle& t : shadow) {
            CHECK(area2(t.a, t.b, t.c) > 0.0F);
            ++triangles;
        }
    }
    CHECK(triangles > 1000);
}

TEST_CASE("every corner's shadow lies along the sun offset, for any footprint") {
    // The walls cast a strip from each corner to the corner's shadow at the
    // wall top. Any point on that strip is in shade, for either winding.
    for (const MapBuilding& b : manyBuildings()) {
        const std::vector<GroundTriangle> shadow = buildingShadow(b);
        const float wallHeight = shapeBuilding(b).wallHeight;
        for (const Vec2 corner : b.footprint) {
            for (const float part : {0.25F, 0.5F, 0.75F, 1.0F}) {
                INFO("corner " << corner.x << ", " << corner.y << ", part " << part);
                CHECK(covered(shadow, shadowPoint(corner, part * wallHeight)));
            }
        }
    }
}

TEST_CASE("the shadow length follows the height shapeBuilding() picks") {
    // 6 m is the pipeline's "no idea" height, so shapeBuilding() guesses a
    // new one. A 30 x 20 m footprint is too big for a hip roof.
    for (std::int64_t id = 1; id <= 20; ++id) {
        const MapBuilding b = building("yes", 6.0F, {{0, 0}, {30, 0}, {30, 20}, {0, 20}}, id);
        const BuildingShape shape = shapeBuilding(b);
        REQUIRE(shape.roof == RoofShape::Flat);
        float farthestEast = 0.0F;
        for (const GroundTriangle& t : buildingShadow(b)) {
            farthestEast = std::max({farthestEast, t.a.x, t.b.x, t.c.x});
        }
        CHECK(farthestEast == doctest::Approx(30.0F + (kShadowPerMeter.x * shape.topHeight)));
    }
}

TEST_CASE("a hip roof adds the shadow of every roof face") {
    const std::vector<Vec2> ring = rectangle(12.0F, 8.0F, 0.0F, {0.0F, 0.0F});
    const std::optional<std::int64_t> id = hipId(ring);
    REQUIRE(id);
    const MapBuilding b = house(ring, *id);
    const BuildingShape shape = shapeBuilding(b);
    REQUIRE(shape.roof == RoofShape::Hip);
    const std::vector<Triangle3> faces = hipRoofTriangles(ring, shape);
    REQUIRE_FALSE(faces.empty());
    const std::vector<GroundTriangle> shadow = buildingShadow(b);

    // The walls give 12 triangles: 2 for the footprint, 2 for its moved
    // copy, and 2 for each of the 4 walls. Each roof face adds one more.
    CHECK(shadow.size() == 12 + faces.size());

    // The shadow covers the shadow of every roof point we try: the eaves,
    // the ridge ends, and the middle of each face. (With today's high sun,
    // these all fall inside the walls' shadow. A lower sun would change that.)
    const auto cast = [](Vec3 p) { return shadowPoint({p.x, -p.z}, p.y); };
    for (const Triangle3& face : faces) {
        const Vec3 middle{(face.a.x + face.b.x + face.c.x) / 3.0F,
                          (face.a.y + face.b.y + face.c.y) / 3.0F,
                          (face.a.z + face.b.z + face.c.z) / 3.0F};
        for (const Vec3 p : {face.a, face.b, face.c, middle}) {
            CHECK(covered(shadow, cast(p)));
        }
    }
}

TEST_CASE("buildings that are not drawn cast no shadow") {
    CHECK(buildingShadow(flatBlock({{0, 0}, {10, 0}})).empty()); // only 2 points
    MapBuilding noHeight = flatBlock({{0, 0}, {10, 0}, {10, 10}, {0, 10}});
    noHeight.height = 0.0F;
    CHECK(buildingShadow(noHeight).empty());
}

TEST_CASE("the shadow mesh lies on the ground, faces up, and is one plain color") {
    const std::vector<MapBuilding> buildings = manyBuildings();
    const MeshData mesh = buildShadowMesh(buildings);
    std::size_t expected = 0;
    for (const MapBuilding& b : buildings) {
        expected += buildingShadow(b).size();
    }
    REQUIRE(mesh.triangleCount() == expected);
    REQUIRE(mesh.colors.size() == mesh.positions.size());
    for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
        const Triangle3 t{mesh.positions[i * 3], mesh.positions[(i * 3) + 1],
                          mesh.positions[(i * 3) + 2]};
        CHECK(t.a.y == 0.0F);
        CHECK(t.b.y == 0.0F);
        CHECK(t.c.y == 0.0F);
        // Facing up means the GPU keeps it when it looks down from above.
        CHECK(upwardArea2(t) > 0.0F);
    }
    CHECK(std::ranges::all_of(mesh.colors, [](Rgba c) { return c == kShadowCoverage; }));
}

TEST_CASE("the shadow mask is 2x up to 1920 x 1200 and 1x on bigger windows") {
    CHECK(shadowMaskScale(1280, 800) == 2);
    CHECK(shadowMaskScale(1920, 1080) == 2);
    CHECK(shadowMaskScale(1920, 1200) == 2);
    CHECK(shadowMaskScale(2560, 1440) == 1);
    CHECK(shadowMaskScale(3840, 2160) == 1);
    // A huge size does not overflow: the product is computed in 64 bits.
    CHECK(shadowMaskScale(100000, 100000) == 1);
}

TEST_CASE("shadowOfMesh presses a solid flat along the sun") {
    // A 1 m cube standing on the ground at the origin, from a box mesh:
    // 12 triangles, each counter-clockwise seen from outside.
    MeshData cube;
    const auto corner = [](float x, float y, float h) { return groundToRender({x, y}, h); };
    const auto quad = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 d) {
        cube.addTriangle(a, b, c, Rgba{});
        cube.addTriangle(a, c, d, Rgba{});
    };
    quad(corner(0, 0, 1), corner(1, 0, 1), corner(1, 1, 1), corner(0, 1, 1)); // top
    quad(corner(0, 0, 0), corner(0, 1, 0), corner(1, 1, 0), corner(1, 0, 0)); // bottom
    quad(corner(0, 0, 0), corner(1, 0, 0), corner(1, 0, 1), corner(0, 0, 1)); // south
    quad(corner(1, 0, 0), corner(1, 1, 0), corner(1, 1, 1), corner(1, 0, 1)); // east
    quad(corner(1, 1, 0), corner(0, 1, 0), corner(0, 1, 1), corner(1, 1, 1)); // north
    quad(corner(0, 1, 0), corner(0, 0, 0), corner(0, 0, 1), corner(0, 1, 1)); // west

    const MeshData shadow = shadowOfMesh(cube);
    REQUIRE(shadow.triangleCount() > 0);
    std::vector<GroundTriangle> triangles;
    for (std::size_t i = 0; i + 2 < shadow.positions.size(); i += 3) {
        const auto ground = [&](std::size_t k) {
            const Vec3 p = shadow.positions[k];
            CHECK(p.y == 0.0F); // flat on the ground
            return Vec2{p.x, -p.z};
        };
        const GroundTriangle t{ground(i), ground(i + 1), ground(i + 2)};
        CHECK(area2(t.a, t.b, t.c) > 0.0F); // faces up, toward the camera
        triangles.push_back(t);
    }
    for (const Rgba c : shadow.colors) {
        CHECK(c == kShadowCoverage);
    }
    // The foot of the cube, its top moved by the sun, and the band between
    // them are all in shadow. A point just past the top's shadow is not.
    const Vec2 top = shadowPoint({1.0F, 1.0F}, 1.0F);
    CHECK(covered(triangles, {0.5F, 0.5F}));
    CHECK(covered(triangles, {top.x - 0.1F, top.y - 0.1F}));
    CHECK(covered(triangles, {1.2F, 1.1F}));
    CHECK_FALSE(covered(triangles, {top.x + 0.1F, top.y + 0.1F}));
    CHECK_FALSE(covered(triangles, {-0.1F, 0.5F})); // the sun side stays lit
}
