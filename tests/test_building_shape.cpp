#include "core/map/building_shape.hpp"
#include "core/map/triangulate.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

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

MapBuilding house(std::vector<Vec2> footprint, std::int64_t osmId = 1) {
    MapBuilding b;
    b.osmId = osmId;
    b.kind = "yes";
    b.height = 6.0F; // the pipeline's "no idea" height
    b.footprint = std::move(footprint);
    return b;
}

// The first OSM id that gives this footprint a hip roof. Most ids do.
std::optional<std::int64_t> hipId(const MapBuilding& building) {
    MapBuilding b = building;
    for (std::int64_t id = 1; id <= 50; ++id) {
        b.osmId = id;
        if (shapeBuilding(b).roof == RoofShape::Hip) {
            return id;
        }
    }
    return std::nullopt;
}

// Whether a (counter-clockwise) triangle covers point p, seen from above.
// Render space has z = -north, so the ground point of a vertex is (x, -z).
bool covers(const Triangle3& t, Vec2 p) {
    const auto side = [p](Vec3 a, Vec3 b) {
        return ((b.x - a.x) * (p.y + a.z)) - ((-b.z + a.z) * (p.x - a.x));
    };
    return side(t.a, t.b) >= 0.0F && side(t.b, t.c) >= 0.0F && side(t.c, t.a) >= 0.0F;
}

} // namespace

TEST_CASE("buildingNoise is in [0, 1) and gives the same number for the same input") {
    float sum = 0.0F;
    int sameAsOtherSalt = 0;
    for (std::int64_t id = -500; id < 500; ++id) {
        const float n = buildingNoise(id, 7);
        CHECK(n >= 0.0F);
        CHECK(n < 1.0F);
        CHECK(n == buildingNoise(id, 7));
        sameAsOtherSalt += n == buildingNoise(id, 8) ? 1 : 0;
        sum += n;
    }
    CHECK(sum / 1000.0F == doctest::Approx(0.5F).epsilon(0.1)); // spread out, not stuck
    CHECK(sameAsOtherSalt < 5);                                 // salts give other numbers
}

TEST_CASE("only the pipeline's default height counts as a guess") {
    MapBuilding b = house(rectangle(10, 8, 0, {}));
    CHECK(hasGuessedHeight(b));
    b.height = 15.0F;
    CHECK_FALSE(hasGuessedHeight(b));
    b.height = 6.5F;
    CHECK_FALSE(hasGuessedHeight(b));
}

TEST_CASE("height rules: sheds, houses, and taller big footprints") {
    float lowest = 100.0F;
    float highest = 0.0F;
    for (std::int64_t id = 0; id < 1000; ++id) {
        const float shed = estimateHeight(20.0F, id);
        const float home = estimateHeight(150.0F, id);
        const float block = estimateHeight(600.0F, id);
        const float hall = estimateHeight(5000.0F, id);
        CHECK(shed >= 3.0F);
        CHECK(shed <= 4.0F);
        CHECK(home >= 5.5F);
        CHECK(home <= 8.0F);
        CHECK(block >= home); // a big footprint is never lower than a house
        CHECK(hall >= block); // and grows with the footprint
        CHECK(hall <= 15.0F);
        lowest = std::min(lowest, home);
        highest = std::max(highest, home);
    }
    CHECK(highest - lowest > 2.0F); // houses vary, they are not all one height
}

TEST_CASE("drawn height: low buildings keep their real height") {
    // A plain loop, because doctest here has no GENERATE.
    for (int tenths = 0; tenths <= 120; ++tenths) {
        const float height = static_cast<float>(tenths) / 10.0F;
        CAPTURE(height);
        CHECK(drawnHeight(height) == height);
    }
    CHECK(drawnHeight(kFullHeightLimit) == kFullHeightLimit);
}

TEST_CASE("drawn height: tall buildings are squeezed and stay under the cap") {
    for (int meters = 13; meters <= 2000; ++meters) {
        const float height = static_cast<float>(meters);
        CAPTURE(height);
        CHECK(drawnHeight(height) < height);
        CHECK(drawnHeight(height) > kFullHeightLimit);
        CHECK(drawnHeight(height) <= kMaxDrawnHeight);
    }
    CHECK(drawnHeight(std::numeric_limits<float>::max()) <= kMaxDrawnHeight);
    CHECK(drawnHeight(std::numeric_limits<float>::infinity()) <= kMaxDrawnHeight);

    // The heights in the Rosh HaAyin map, and what gets drawn for them.
    CHECK(drawnHeight(15.0F) == doctest::Approx(14.8F).epsilon(0.01));
    CHECK(drawnHeight(30.0F) == doctest::Approx(23.4F).epsilon(0.01));
    CHECK(drawnHeight(48.0F) == doctest::Approx(27.6F).epsilon(0.01));
    CHECK(drawnHeight(66.0F) == doctest::Approx(29.1F).epsilon(0.01));

    // Just above the limit the curve has no kink: it still grows almost
    // meter for meter.
    CHECK(drawnHeight(kFullHeightLimit + 0.5F) ==
          doctest::Approx(kFullHeightLimit + 0.5F).epsilon(0.001));
}

TEST_CASE("drawn height keeps the order of heights") {
    // Every step up in real height is a step up in drawn height, across all
    // heights a real building can have.
    float previous = drawnHeight(0.0F);
    for (int tenths = 1; tenths <= 1500; ++tenths) {
        const float height = static_cast<float>(tenths) / 10.0F;
        CAPTURE(height);
        const float drawn = drawnHeight(height);
        CHECK(drawn > previous);
        previous = drawn;
    }
    // Far above any real building, float runs out of digits. The order can
    // then tie, but it never flips.
    for (int meters = 150; meters <= 10000; ++meters) {
        const float drawn = drawnHeight(static_cast<float>(meters));
        CHECK(drawn >= previous);
        previous = drawn;
    }
    // The towers stay clearly taller than the 30 m blocks near them.
    CHECK(drawnHeight(66.0F) - drawnHeight(30.0F) > 5.0F);
}

TEST_CASE("a building keeps a real height from OSM, squeezed when it is tall") {
    MapBuilding block = house(rectangle(30, 15, 0, {}));
    block.kind = "apartments";
    block.height = 11.0F;
    BuildingShape shape = shapeBuilding(block);
    CHECK(shape.wallHeight == 11.0F);
    CHECK(shape.topHeight == 11.0F);
    CHECK(shape.roof == RoofShape::Flat);

    block.height = 66.0F;
    shape = shapeBuilding(block);
    CHECK(shape.wallHeight == drawnHeight(66.0F));
    CHECK(shape.topHeight == shape.wallHeight);
    CHECK(shape.roof == RoofShape::Flat);
}

TEST_CASE("no building shape goes above the cap, and hip roofs sit on their walls") {
    const std::vector<float> heights{3.0F, 6.0F, 8.0F, 9.0F, 12.0F, 15.0F, 30.0F, 66.0F, 500.0F};
    const std::vector<std::string> kinds{"yes", "house", "apartments", "commercial"};
    for (const float height : heights) {
        for (const std::string& kind : kinds) {
            for (std::int64_t id = 0; id < 40; ++id) {
                // Small, medium and big footprints, so every height rule runs.
                for (const float length : {6.0F, 14.0F, 60.0F}) {
                    MapBuilding b = house(rectangle(length, length * 0.7F, 0.2F, {}), id);
                    b.kind = kind;
                    b.height = height;
                    const BuildingShape shape = shapeBuilding(b);
                    CHECK(shape.wallHeight > 0.0F);
                    CHECK(shape.wallHeight <= shape.topHeight);
                    CHECK(shape.topHeight <= kMaxDrawnHeight);
                    if (shape.roof != RoofShape::Hip) {
                        continue;
                    }
                    // A hip house is low, so it is never squeezed. And the
                    // lowest edge of its roof is exactly the top of its walls.
                    CHECK(shape.wallHeight <= kFullHeightLimit);
                    if (!hasGuessedHeight(b)) {
                        CHECK(shape.wallHeight == height);
                    }
                    float lowest = shape.topHeight;
                    for (const Triangle3& t : hipRoofTriangles(b.footprint, shape)) {
                        lowest = std::min({lowest, t.a.y, t.b.y, t.c.y});
                    }
                    CHECK(lowest == doctest::Approx(shape.wallHeight));
                }
            }
        }
    }
}

TEST_CASE("roof choice: most small houses get a hip roof, the rest are flat") {
    int hips = 0;
    for (std::int64_t id = 0; id < 1000; ++id) {
        const BuildingShape shape = shapeBuilding(house(rectangle(12, 9, 0.3F, {}), id));
        CHECK(shape.wallHeight >= 5.5F);
        CHECK(shape.wallHeight <= 8.0F);
        hips += shape.roof == RoofShape::Hip ? 1 : 0;
    }
    CHECK(hips > 720); // about 82% get tiles
    CHECK(hips < 920);

    for (std::int64_t id = 0; id < 100; ++id) {
        // Big footprints, sheds, apartment blocks and tall buildings are flat.
        CHECK(shapeBuilding(house(rectangle(30, 20, 0, {}), id)).roof == RoofShape::Flat);
        CHECK(shapeBuilding(house(rectangle(5, 4, 0, {}), id)).roof == RoofShape::Flat);
        MapBuilding block = house(rectangle(12, 9, 0, {}), id);
        block.kind = "apartments";
        CHECK(shapeBuilding(block).roof == RoofShape::Flat);
        MapBuilding tall = house(rectangle(12, 9, 0, {}), id);
        tall.height = 12.0F;
        CHECK(shapeBuilding(tall).roof == RoofShape::Flat);
    }
}

TEST_CASE("the oriented box fits a turned rectangle") {
    const float angle = std::numbers::pi_v<float> / 6.0F; // 30 degrees
    const std::optional<OrientedBox> box = orientedBox(rectangle(20, 10, angle, {100, -50}));
    REQUIRE(box.has_value());
    CHECK(box->center.x == doctest::Approx(100.0F));
    CHECK(box->center.y == doctest::Approx(-50.0F));
    CHECK(box->halfLength == doctest::Approx(10.0F));
    CHECK(box->halfWidth == doctest::Approx(5.0F));
    // The axis runs along the long side (either way along it is fine).
    CHECK(std::abs((box->axis.x * std::cos(angle)) + (box->axis.y * std::sin(angle))) ==
          doctest::Approx(1.0F));

    const std::vector<Vec2> line{{0, 0}, {5, 0}, {10, 0}};
    CHECK_FALSE(orientedBox(line).has_value());
}

TEST_CASE("hip roof faces face up and cover the footprint exactly once") {
    const float angle = 0.4F;
    const Vec2 center{-30, 70};
    std::vector<Vec2> clockwise = rectangle(16, 10, angle, center);
    std::ranges::reverse(clockwise);
    for (const std::vector<Vec2>& ring : {rectangle(16, 10, angle, center), clockwise}) {
        MapBuilding b = house(ring);
        const std::optional<std::int64_t> id = hipId(b);
        REQUIRE(id.has_value());
        b.osmId = *id;
        const BuildingShape shape = shapeBuilding(b);
        REQUIRE(shape.roof == RoofShape::Hip);

        // The ridge runs along the long side, and all four faces slope the same.
        const float ridge = std::hypot(shape.ridgeEnd.x - shape.ridgeStart.x,
                                       shape.ridgeEnd.y - shape.ridgeStart.y);
        CHECK(ridge == doctest::Approx(16.0F - 10.0F));
        CHECK(shape.topHeight - shape.wallHeight == doctest::Approx(2.4F));

        const std::vector<Triangle3> faces = hipRoofTriangles(b.footprint, shape);
        CHECK(faces.size() == 6); // two triangles at the ends, two quads on the sides
        float area = 0.0F;
        for (const Triangle3& t : faces) {
            CHECK(upwardArea2(t) > 0.0F);
            area += upwardArea2(t) / 2.0F;
            for (const Vec3& p : {t.a, t.b, t.c}) {
                CHECK(p.y >= shape.wallHeight - 1e-4F);
                CHECK(p.y <= shape.topHeight + 1e-4F);
            }
        }
        CHECK(area == doctest::Approx(160.0F));

        // Sample points all over the house: each lies under exactly one face.
        // The odd offsets keep the samples off the hip lines.
        for (int i = 0; i < 16; ++i) {
            for (int j = 0; j < 10; ++j) {
                const float u = -8.0F + static_cast<float>(i) + 0.37F;
                const float v = -5.0F + static_cast<float>(j) + 0.41F;
                const Vec2 p{center.x + (u * std::cos(angle)) - (v * std::sin(angle)),
                             center.y + (u * std::sin(angle)) + (v * std::cos(angle))};
                CHECK(std::ranges::count_if(faces,
                                            [p](const Triangle3& t) { return covers(t, p); }) == 1);
            }
        }
    }
}

TEST_CASE("a square house gets a pyramid roof") {
    MapBuilding b = house(rectangle(10, 10, 0, {5, 5}));
    const std::optional<std::int64_t> id = hipId(b);
    REQUIRE(id.has_value());
    b.osmId = *id;
    const BuildingShape shape = shapeBuilding(b);
    CHECK(shape.ridgeStart.x == doctest::Approx(shape.ridgeEnd.x));
    CHECK(shape.ridgeStart.y == doctest::Approx(shape.ridgeEnd.y));
    const std::vector<Triangle3> faces = hipRoofTriangles(b.footprint, shape);
    CHECK(faces.size() == 4);
    for (const Triangle3& t : faces) {
        CHECK(upwardArea2(t) / 2.0F == doctest::Approx(25.0F));
    }
}

TEST_CASE("irregular footprints fall back to a flat roof") {
    // An L shape fills only 75% of its box.
    const std::vector<Vec2> l{{0, 0}, {14, 0}, {14, 7}, {7, 7}, {7, 14}, {0, 14}};
    for (std::int64_t id = 0; id < 100; ++id) {
        CHECK(shapeBuilding(house(l, id)).roof == RoofShape::Flat);
    }

    // A narrow slot fills 97% of the box, but one face over it would point
    // down. That would leave a hole, so this house is flat too.
    const std::vector<Vec2> plain{{0, 0}, {20, 0}, {20, 10}, {0, 10}};
    const std::vector<Vec2> slot{{0, 0},     {9.5F, 0}, {9.5F, 6}, {10.5F, 6},
                                 {10.5F, 0}, {20, 0},   {20, 10},  {0, 10}};
    const std::optional<std::int64_t> id = hipId(house(plain));
    REQUIRE(id.has_value());
    CHECK(shapeBuilding(house(slot, *id)).roof == RoofShape::Flat);
}

TEST_CASE("the same building always gets the same shape") {
    for (std::int64_t id = 0; id < 50; ++id) {
        const MapBuilding b = house(rectangle(13, 8, 1.1F, {3, 4}), id);
        const BuildingShape first = shapeBuilding(b);
        const BuildingShape second = shapeBuilding(b);
        CHECK(first.roof == second.roof);
        CHECK(first.wallHeight == second.wallHeight);
        CHECK(first.topHeight == second.topHeight);
        CHECK(first.ridgeStart.x == second.ridgeStart.x);
        CHECK(first.ridgeStart.y == second.ridgeStart.y);
        CHECK(first.ridgeEnd.x == second.ridgeEnd.x);
        CHECK(first.ridgeEnd.y == second.ridgeEnd.y);
    }
}
