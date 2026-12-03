#include "core/art/mulberry32.hpp"
#include "core/art/surface_textures.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/city_mesh.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

Road makeRoad(std::string kind, bool drivable, std::vector<Vec2> points, float width = 6.0F) {
    Road road;
    road.kind = std::move(kind);
    road.drivable = drivable;
    road.width = width;
    road.points = std::move(points);
    return road;
}

// An axis-aligned rectangle, counter-clockwise.
LandUse makeArea(LandUseKind kind, Vec2 min, Vec2 max) {
    LandUse area;
    area.kind = kind;
    area.polygon = {min, {max.x, min.y}, max, {min.x, max.y}};
    return area;
}

// A flat vertex's UV must come from its world position: one texture per
// 48 m. Render z is minus north, so v = -north / 48 = z / 48.
void checkWorldUv(Vec3 position, Vec2 uv) {
    const float meters = static_cast<float>(kGroundTextureSize) / kTexelsPerMeter;
    CHECK(uv.x == doctest::Approx(position.x / meters));
    CHECK(uv.y == doctest::Approx(position.z / meters));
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

// A 10 x 10 m block. Its kind is not a house kind, so it gets a flat roof.
MapBuilding squareBuilding(float height) {
    MapBuilding b;
    b.osmId = 7;
    b.height = height;
    b.footprint = {{0, 0}, {10, 0}, {10, 10}, {0, 10}}; // counter-clockwise
    return b;
}

// A flat roof square: 4 walls, the roof slab, and a parapet (a band on top
// and an inner wall on each side).
constexpr std::size_t kFlatSquareTriangles = (4 * 2) + 2 + (4 * 2) + (4 * 2);

int brightness(Rgba c) {
    return c.r + c.g + c.b;
}

} // namespace

TEST_CASE("a square block has 4 walls, a flat roof and a parapet") {
    const std::vector<MapBuilding> buildings{squareBuilding(12.0F)};
    const MeshData mesh = buildBuildingMesh(buildings);
    CHECK(mesh.triangleCount() == kFlatSquareTriangles);
    CHECK(mesh.colors.size() == mesh.positions.size());

    float maxY = 0.0F;
    int slabCorners = 0;
    for (const Vec3& p : mesh.positions) {
        maxY = std::max(maxY, p.y);
        slabCorners += std::abs(p.y - (12.0F - kParapetHeight)) < 1e-4F ? 1 : 0;
    }
    CHECK(maxY == doctest::Approx(12.0F));
    CHECK(slabCorners >= 6); // the slab's 2 triangles sit below the parapet top
}

TEST_CASE("walls face outward and the roof faces up, for either winding") {
    MapBuilding clockwise = squareBuilding(5.0F);
    std::reverse(clockwise.footprint.begin(), clockwise.footprint.end());
    for (const MapBuilding& building : {squareBuilding(5.0F), clockwise}) {
        const std::vector<MapBuilding> buildings{building};
        const MeshData mesh = buildBuildingMesh(buildings);
        REQUIRE(mesh.triangleCount() == kFlatSquareTriangles);
        // The square's center in render space is (5, *, -5).
        for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
            const Vec3 n = normalOf(mesh, i);
            const Vec3 a = mesh.positions.at(i * 3);
            if (std::abs(n.y) > 0.5F) {
                CHECK(n.y > 0.0F); // roof slab or parapet top
                continue;
            }
            // From the center to the wall and the wall normal point the same
            // way for outer walls. The parapet's inner walls face the center.
            const float dot = ((a.x - 5.0F) * n.x) + ((a.z + 5.0F) * n.z);
            const bool outer = std::max(std::abs(a.x - 5.0F), std::abs(a.z + 5.0F)) > 4.9F;
            CHECK((outer ? dot > 0.0F : dot < 0.0F));
        }
    }
}

TEST_CASE("a hip roof house: walls up to the eaves, tiled faces up to the ridge") {
    MapBuilding b = squareBuilding(6.0F); // 6 m means "no height in OSM"
    b.kind = "house";
    b.footprint = {{0, 0}, {14, 0}, {14, 9}, {0, 9}};
    std::vector<MapBuilding> buildings{b};
    for (std::int64_t id = 1; shapeBuilding(buildings[0]).roof != RoofShape::Hip; ++id) {
        REQUIRE(id < 50);
        buildings[0].osmId = id;
    }
    const BuildingShape shape = shapeBuilding(buildings[0]);
    const MeshData mesh = buildBuildingMesh(buildings);
    REQUIRE(mesh.triangleCount() == (4 * 2) + 6); // 4 walls, 2 end triangles, 2 side quads

    float maxY = 0.0F;
    for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
        const Vec3 n = normalOf(mesh, i);
        if (std::abs(n.y) < 1e-4F) {
            for (std::size_t k = 0; k < 3; ++k) {
                CHECK(mesh.positions.at((i * 3) + k).y <= shape.wallHeight + 1e-4F);
            }
        } else {
            CHECK(n.y > 0.0F); // every roof face faces up
        }
    }
    for (const Vec3& p : mesh.positions) {
        maxY = std::max(maxY, p.y);
    }
    CHECK(maxY == doctest::Approx(shape.topHeight));
    CHECK_FALSE(mesh.colors.front() == mesh.colors.back()); // tiles are not wall colored
}

TEST_CASE("walls that face the sun are brighter than walls that face away") {
    const std::vector<MapBuilding> buildings{squareBuilding(5.0F)};
    const MeshData mesh = buildBuildingMesh(buildings);
    int south = 0;
    int north = 0;
    int west = 0;
    int east = 0;
    for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
        const Vec3 n = normalOf(mesh, i);
        const Vec3 a = mesh.positions.at(i * 3);
        if (std::abs(n.y) > 0.5F || std::max(std::abs(a.x - 5.0F), std::abs(a.z + 5.0F)) < 4.9F) {
            continue; // only the outer walls
        }
        const int light = brightness(mesh.colors.at(i * 3));
        // Render space has z = -north, so a wall facing south has n.z > 0.
        if (n.z > 0.5F) {
            south = light;
        } else if (n.z < -0.5F) {
            north = light;
        } else if (n.x < 0.0F) {
            west = light;
        } else {
            east = light;
        }
    }
    // The sun is in the south-west.
    CHECK(south > north);
    CHECK(west > east);
    // Facing away from the sun is at most 28% darker.
    CHECK(static_cast<float>(std::min(north, east)) >=
          0.71F * static_cast<float>(std::max(south, west)));
}

TEST_CASE("flat buildings and tiny footprints are skipped") {
    MapBuilding flat = squareBuilding(0.0F);
    MapBuilding line = squareBuilding(5.0F);
    line.footprint.resize(2);
    const std::vector<MapBuilding> buildings{flat, line};
    CHECK(buildBuildingMesh(buildings).positions.empty());
}

TEST_CASE("roads are flat ribbons that face up, at their layer height") {
    const std::vector<Road> roads{
        makeRoad("residential", true, {{0, 0}, {100, 0}, {100, 50}}, 6.0F)};
    const std::vector<MaterialMesh> parts = buildRoadMeshes(roads);
    REQUIRE(parts.size() == 1);
    CHECK(parts[0].material == Material::Asphalt);
    const MeshData& mesh = parts[0].mesh;
    // 2 segments x 2 triangles + 3 joint discs x 8 triangles
    CHECK(mesh.triangleCount() == (2 * 2) + (3 * 8));
    for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
        CHECK(normalOf(mesh, i).y > 0.0F);
    }
    for (const Vec3& p : mesh.positions) {
        CHECK(p.y == doctest::Approx(kRoadLayerHeight));
    }
}

TEST_CASE("roads get their material by kind, and bigger roads are drawn later") {
    CHECK(kLandUseLayerHeight < kPathLayerHeight);
    CHECK(kPathLayerHeight < kRoadLayerHeight);

    // Listed big first, so the draw order cannot just be the file order.
    const std::vector<Road> roads{
        makeRoad("primary", true, {{0, 0}, {10, 0}}),
        makeRoad("residential", true, {{0, 0}, {0, 10}}),
        makeRoad("living_street", true, {{0, 0}, {-10, 0}}),
        makeRoad("footway", false, {{0, 0}, {0, -10}}),
        makeRoad("path", false, {{5, 5}, {10, 10}}),
    };
    const std::vector<MaterialMesh> parts = buildRoadMeshes(roads);
    // Paths (packed earth, then pavers), shared street, road, big road.
    REQUIRE(parts.size() == 5);
    CHECK(parts[0].material == Material::Footpath);
    CHECK(parts[1].material == Material::SidewalkPavers);
    CHECK(parts[2].material == Material::SharedStreetPavers);
    CHECK(parts[3].material == Material::Asphalt);
    CHECK(parts[4].material == Material::Asphalt);
    // The big road is drawn last, so it covers the others where they meet.
    CHECK(parts[4].mesh.positions.front().x == doctest::Approx(0.0F));
    CHECK(parts[4].mesh.positions.at(1).x == doctest::Approx(10.0F));
    CHECK(parts[0].mesh.positions.front().y == doctest::Approx(kPathLayerHeight));
    CHECK(parts[4].mesh.positions.front().y == doctest::Approx(kRoadLayerHeight));
}

TEST_CASE("dirt paths are textured and drawn first, so paved ways cover them") {
    // Listed paved first, so the draw order cannot just be the file order.
    const std::vector<Road> roads{
        makeRoad("footway", false, {{0, -10}, {0, 10}}),
        makeRoad("cycleway", false, {{-10, 0}, {10, 0}}),
        makeRoad("path", false, {{-10, -10}, {10, 10}}),
        makeRoad("track", false, {{-10, 10}, {10, -10}}),
    };
    const std::vector<MaterialMesh> parts = buildRoadMeshes(roads);
    // Path and track share one mesh: one draw call for all dirt paths.
    REQUIRE(parts.size() == 3);
    CHECK(parts[0].material == Material::Footpath);
    CHECK(parts[1].material == Material::Asphalt);
    CHECK(parts[2].material == Material::SidewalkPavers);
    const MeshData& dirt = parts[0].mesh;
    CHECK(dirt.triangleCount() == 2 * ((1 * 2) + (2 * 8))); // 2 roads: 1 segment, 2 discs
    for (std::size_t i = 0; i < dirt.positions.size(); ++i) {
        // The texture carries the footpath color, so the tint is white:
        // the GPU then shows the texture's own colors.
        CHECK(dirt.colors.at(i) == Rgba{255, 255, 255, 255});
        CHECK(dirt.positions[i].y == doctest::Approx(kPathLayerHeight));
        checkWorldUv(dirt.positions[i], dirt.uvs.at(i));
    }
}

TEST_CASE("road pieces share one texture position where they meet, so no seam shows") {
    // A bent road and a crossing road of another kind, but the same look.
    const std::vector<Road> roads{
        makeRoad("tertiary", true, {{0, 0}, {30, 0}, {30, 40}}, 8.0F),
        makeRoad("service", true, {{15, -20}, {15, 20}}, 4.0F),
    };
    const std::vector<MaterialMesh> parts = buildRoadMeshes(roads);
    REQUIRE(parts.size() == 1);
    const MeshData& mesh = parts[0].mesh;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        // World-space UVs: a point always gets the same UV, whichever
        // segment or joint disc it belongs to. And one tint for every piece.
        checkWorldUv(mesh.positions[i], mesh.uvs.at(i));
        CHECK(mesh.colors.at(i) == mesh.colors.front());
    }
}

TEST_CASE("land use polygons become upward triangles with their kind's material") {
    LandUse park = makeArea(LandUseKind::Park, {0, 0}, {30, 30});
    LandUse water = makeArea(LandUseKind::Water, {100, 0}, {130, 30});
    const std::vector<LandUse> areas{park, water};
    const std::vector<MaterialMesh> parts = buildLandUseMeshes(areas);
    REQUIRE(parts.size() == 2);
    CHECK(parts[0].material == Material::Lawn);
    CHECK(parts[1].material == Material::BareEarth);
    for (const MaterialMesh& part : parts) {
        REQUIRE(part.mesh.triangleCount() == 2);
        CHECK(normalOf(part.mesh, 0).y > 0.0F);
        for (std::size_t i = 0; i < part.mesh.positions.size(); ++i) {
            CHECK(part.mesh.positions[i].y == doctest::Approx(kLandUseLayerHeight));
            checkWorldUv(part.mesh.positions[i], part.mesh.uvs.at(i));
        }
    }
    // Water is the earth texture, tinted toward blue.
    const Rgba waterTint = parts[1].mesh.colors.front();
    CHECK(waterTint.b > waterTint.r);
}

TEST_CASE("a small area inside a big one is drawn after it (#32)") {
    // The file order: a big park, a residential block in it, a small park
    // in the block. Each must show on top of the one before.
    const std::vector<LandUse> areas{
        makeArea(LandUseKind::Park, {0, 0}, {300, 300}),
        makeArea(LandUseKind::Residential, {50, 50}, {250, 250}),
        makeArea(LandUseKind::Park, {100, 100}, {150, 150}),
    };
    CHECK(landUseDrawSteps(areas) == std::vector<int>{0, 1, 2});
    const std::vector<MaterialMesh> parts = buildLandUseMeshes(areas);
    REQUIRE(parts.size() == 3);
    CHECK(parts[0].material == Material::Lawn);
    CHECK(parts[1].material == Material::YardGround);
    CHECK(parts[2].material == Material::Lawn);
    CHECK(parts[2].mesh.positions.front().x >= 100.0F); // the small park, on top
}

TEST_CASE("areas that do not overlap, or look the same, share a draw step") {
    const std::vector<LandUse> areas{
        makeArea(LandUseKind::Residential, {0, 0}, {100, 100}),
        makeArea(LandUseKind::Park, {200, 0}, {300, 100}),  // apart from the first
        makeArea(LandUseKind::Park, {100, 0}, {200, 100}),  // only touches its neighbors
        makeArea(LandUseKind::Grass, {250, 50}, {280, 80}), // grass looks like park
    };
    CHECK(landUseDrawSteps(areas) == std::vector<int>{0, 0, 0, 0});
    // One step, two materials: two draw calls for four areas.
    CHECK(buildLandUseMeshes(areas).size() == 2);
}

TEST_CASE("the land use order rule holds for many random overlapping areas (#32)") {
    Mulberry32 rng{41};
    constexpr std::array kKinds{LandUseKind::Residential, LandUseKind::Park, LandUseKind::Forest,
                                LandUseKind::Water, LandUseKind::Industrial};
    std::vector<LandUse> areas;
    for (int i = 0; i < 200; ++i) {
        const Vec2 corner{rng.range(0.0F, 900.0F), rng.range(0.0F, 900.0F)};
        const Vec2 size{rng.range(5.0F, 150.0F), rng.range(5.0F, 150.0F)};
        areas.push_back(makeArea(kKinds.at(rng.below(kKinds.size())), corner,
                                 {corner.x + size.x, corner.y + size.y}));
    }
    const std::vector<int> steps = landUseDrawSteps(areas);
    REQUIRE(steps.size() == areas.size());
    int checkedPairs = 0;
    for (std::size_t later = 0; later < areas.size(); ++later) {
        for (std::size_t earlier = 0; earlier < later; ++earlier) {
            const Vec2 a0 = areas[earlier].polygon[0];
            const Vec2 a1 = areas[earlier].polygon[2];
            const Vec2 b0 = areas[later].polygon[0];
            const Vec2 b1 = areas[later].polygon[2];
            const bool overlap = a0.x < b1.x && b0.x < a1.x && a0.y < b1.y && b0.y < a1.y;
            if (overlap && areas[earlier].kind != areas[later].kind) {
                CHECK(steps[later] > steps[earlier]); // later in the file is on top
                ++checkedPairs;
            }
        }
    }
    CHECK(checkedPairs > 100); // the test really has overlaps to check
}

TEST_CASE("ground UVs are in world space: one texture covers 48 m, north at the top") {
    const float meters = static_cast<float>(kGroundTextureSize) / kTexelsPerMeter;
    CHECK(meters == doctest::Approx(48.0F));
    // The default view is 120 x 75 m. It shows only 2.5 x about 1.6
    // repeats of a ground texture, too few for the eye to see a grid (#61).
    CHECK(120.0F / meters <= 2.5F);
    const Vec2 origin = groundUv({0.0F, 0.0F});
    CHECK(origin.x == doctest::Approx(0.0F));
    CHECK(origin.y == doctest::Approx(0.0F));
    const Vec2 east = groundUv({48.0F, 0.0F});
    CHECK(east.x == doctest::Approx(1.0F)); // one whole texture to the east
    CHECK(east.y == doctest::Approx(0.0F));
    // North is the top of the screen. The top of a texture is v = 0, so v
    // must shrink going north.
    const Vec2 north = groundUv({0.0F, 24.0F});
    CHECK(north.x == doctest::Approx(0.0F));
    CHECK(north.y == doctest::Approx(-0.5F));
}

TEST_CASE("the ground is one bare earth rectangle under the whole map") {
    CityInfo city;
    city.boundsMin = {-100.0F, -50.0F};
    city.boundsMax = {200.0F, 80.0F};
    const MaterialMesh ground = buildGroundMesh(city);
    CHECK(ground.material == Material::BareEarth);
    REQUIRE(ground.mesh.triangleCount() == 2);
    float minX = 0.0F;
    float maxX = 0.0F;
    for (std::size_t i = 0; i < ground.mesh.positions.size(); ++i) {
        const Vec3 p = ground.mesh.positions[i];
        CHECK(p.y == doctest::Approx(0.0F));
        checkWorldUv(p, ground.mesh.uvs.at(i));
        minX = std::min(minX, p.x);
        maxX = std::max(maxX, p.x);
    }
    CHECK(minX == doctest::Approx(-100.0F - kGroundMargin));
    CHECK(maxX == doctest::Approx(200.0F + kGroundMargin));
    CHECK(normalOf(ground.mesh, 0).y > 0.0F);
    CHECK(normalOf(ground.mesh, 1).y > 0.0F);
}

TEST_CASE("each material but Plain draws with its own surface texture") {
    CHECK_FALSE(materialTexture(Material::Plain).has_value());
    const std::vector<std::pair<Material, SurfaceTexture>> expected{
        {Material::Asphalt, SurfaceTexture::Asphalt},
        {Material::SidewalkPavers, SurfaceTexture::SidewalkPavers},
        {Material::SharedStreetPavers, SurfaceTexture::SharedStreetPavers},
        {Material::Lawn, SurfaceTexture::Lawn},
        {Material::YardGround, SurfaceTexture::YardGround},
        {Material::BareEarth, SurfaceTexture::BareEarth},
        {Material::Footpath, SurfaceTexture::Footpath},
    };
    for (const auto& [material, texture] : expected) {
        CHECK(materialTexture(material) == texture);
        // These materials all lie flat on the ground and use groundUv(). Its
        // 48 m rule only fits a texture of kGroundTextureSize pixels. A
        // smaller one would look stretched.
        CHECK(surfaceTextureSize(texture) == kGroundTextureSize);
    }
}

TEST_CASE("the batcher sorts meshes by draw step, then by material") {
    MeshBatcher batcher;
    const auto addOne = [](MeshData& mesh) {
        mesh.addGroundTriangle({0, 0}, {1, 0}, {0, 1}, 0.0F, Rgba{});
    };
    addOne(batcher.meshFor(2, Material::Lawn));
    addOne(batcher.meshFor(0, Material::BareEarth));
    addOne(batcher.meshFor(0, Material::Asphalt));
    addOne(batcher.meshFor(2, Material::Lawn)); // joins the first mesh
    (void)batcher.meshFor(1, Material::Plain);  // asked for, but stays empty

    const std::vector<MaterialMesh> parts = batcher.takeMeshes();
    REQUIRE(parts.size() == 3);
    CHECK(parts[0].material == Material::Asphalt);
    CHECK(parts[1].material == Material::BareEarth);
    CHECK(parts[2].material == Material::Lawn);
    CHECK(parts[2].mesh.triangleCount() == 2);
    CHECK(batcher.takeMeshes().empty()); // taking the meshes empties the batcher
}

TEST_CASE("every vertex has one UV and one color") {
    const std::vector<MapBuilding> buildings{squareBuilding(9.0F)};
    const MeshData mesh = buildBuildingMesh(buildings);
    CHECK(mesh.uvs.size() == mesh.positions.size());
    CHECK(mesh.colors.size() == mesh.positions.size());
}

TEST_CASE("any OSM id picks a building color, even the smallest int64") {
    MapBuilding b = squareBuilding(5.0F);
    for (const std::int64_t id : {std::numeric_limits<std::int64_t>::min(), std::int64_t{-1},
                                  std::int64_t{0}, std::numeric_limits<std::int64_t>::max()}) {
        b.osmId = id;
        const std::vector<MapBuilding> buildings{b};
        CHECK(buildBuildingMesh(buildings).triangleCount() == kFlatSquareTriangles);
    }
}
