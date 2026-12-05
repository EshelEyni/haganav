#include "core/art/mulberry32.hpp"
#include "core/art/surface_textures.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/sun_shadow.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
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

// A flat roof square: 4 walls of 3 quads each (split where the grime ends,
// and at the slab, where the parapet starts), the roof slab, and a parapet
// (a band on top and an inner wall on each side).
constexpr std::size_t kFlatSquareTriangles = (4 * 6) + 2 + (4 * 2) + (4 * 2);

int brightness(Rgba c) {
    return c.r + c.g + c.b;
}

// The part of a building mesh with `material`, or an empty mesh.
MeshData partOf(const std::vector<MaterialMesh>& parts, Material material) {
    for (const MaterialMesh& part : parts) {
        if (part.material == material) {
            return part.mesh;
        }
    }
    return {};
}

// Every part of the building meshes in one mesh, for tests that look at
// whole buildings.
MeshData buildingMesh(const std::vector<MapBuilding>& buildings) {
    MeshData all;
    for (const MaterialMesh& part : buildBuildingMeshes(buildings)) {
        all.positions.insert(all.positions.end(), part.mesh.positions.begin(),
                             part.mesh.positions.end());
        all.uvs.insert(all.uvs.end(), part.mesh.uvs.begin(), part.mesh.uvs.end());
        all.colors.insert(all.colors.end(), part.mesh.colors.begin(), part.mesh.colors.end());
    }
    return all;
}

// A 14 x 9 m house with a hip roof. Its id is the first one, from `firstId`
// on, that gets a hip roof.
MapBuilding hipHouse(std::int64_t firstId = 1) {
    MapBuilding b = squareBuilding(6.0F); // 6 m means "no height in OSM"
    b.kind = "house";
    b.footprint = {{0, 0}, {14, 0}, {14, 9}, {0, 9}};
    for (b.osmId = firstId; shapeBuilding(b).roof != RoofShape::Hip; ++b.osmId) {
        REQUIRE(b.osmId < firstId + 50);
    }
    return b;
}

// True when x is a whole number, give or take float rounding.
bool isWhole(float x) {
    return std::abs(x - std::round(x)) < 1e-3F;
}

} // namespace

TEST_CASE("a square block has 4 walls, a flat roof and a parapet") {
    const std::vector<MapBuilding> buildings{squareBuilding(12.0F)};
    const MeshData mesh = buildingMesh(buildings);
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
        const MeshData mesh = buildingMesh(buildings);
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
    const std::vector<MapBuilding> buildings{hipHouse()};
    const BuildingShape shape = shapeBuilding(buildings[0]);
    const std::vector<MaterialMesh> parts = buildBuildingMeshes(buildings);
    const MeshData walls = partOf(parts, Material::Walls);
    const MeshData tiles = partOf(parts, Material::RoofTiles);
    CHECK(walls.triangleCount() == 4 * 4);                      // 4 walls of 2 quads
    REQUIRE(tiles.triangleCount() == 6);                        // 2 end triangles, 2 side quads
    CHECK(partOf(parts, Material::Plain).triangleCount() == 2); // the ridge cap
    CHECK(partOf(parts, Material::FlatRoof).positions.empty());

    for (std::size_t i = 0; i < walls.triangleCount(); ++i) {
        CHECK(std::abs(normalOf(walls, i).y) < 1e-4F); // walls stand straight up
    }
    for (const Vec3& p : walls.positions) {
        CHECK(p.y <= shape.wallHeight + 1e-4F);
    }
    float maxY = 0.0F;
    for (std::size_t i = 0; i < tiles.triangleCount(); ++i) {
        CHECK(normalOf(tiles, i).y > 0.0F); // every roof face faces up
    }
    for (const Vec3& p : tiles.positions) {
        maxY = std::max(maxY, p.y);
    }
    CHECK(maxY == doctest::Approx(shape.topHeight));
    CHECK_FALSE(walls.colors.front() == tiles.colors.front()); // tiles are not wall colored
}

TEST_CASE("hip roof faces are lit toward the sun, and up to 28% darker away from it") {
    MapBuilding house = hipHouse();
    // Turn the house so its south face looks straight at the sun, in the
    // south-west. Then its north face looks straight away from it.
    // The mesh code's kTowardSun: shadows fall the other way. Using the real
    // constant keeps this test right if the sun ever moves.
    const Vec2 towardSun{-kShadowPerMeter.x, -kShadowPerMeter.y};
    const float sunLength = std::hypot(towardSun.x, towardSun.y);
    const Vec2 sun{towardSun.x / sunLength, towardSun.y / sunLength};
    // Turning by `angle` takes the south direction (0, -1) to (sin, -cos).
    const float angle = std::atan2(sun.x, -sun.y);
    const float cosA = std::cos(angle);
    const float sinA = std::sin(angle);
    for (Vec2& p : house.footprint) {
        p = {(p.x * cosA) - (p.y * sinA), (p.x * sinA) + (p.y * cosA)};
    }
    REQUIRE(shapeBuilding(house).roof == RoofShape::Hip);
    const std::vector<MapBuilding> one{house};
    const MeshData tiles = partOf(buildBuildingMeshes(one), Material::RoofTiles);
    REQUIRE(tiles.triangleCount() == 6);

    // How much each face looks toward the sun: 1 straight at it, -1 away.
    std::vector<float> cosines;
    float sunFace = 0.0F; // the brightness of the face that looks at the sun
    for (std::size_t i = 0; i < tiles.triangleCount(); ++i) {
        const Vec3 n = normalOf(tiles, i);
        const float run = std::hypot(n.x, n.z);
        cosines.push_back(((n.x * sun.x) - (n.z * sun.y)) / run); // render z = -north
        if (cosines.back() > 0.999F) {
            sunFace = static_cast<float>(brightness(tiles.colors.at(i * 3)));
        }
    }
    REQUIRE(sunFace > 0.0F);
    float darkest = 1.0F;
    for (std::size_t i = 0; i < tiles.triangleCount(); ++i) {
        INFO("face " << i << " looks toward the sun by " << cosines[i]);
        const float shade = static_cast<float>(brightness(tiles.colors.at(i * 3))) / sunFace;
        // The shade falls smoothly from 1 (toward the sun) to 0.72 (away).
        CHECK(shade == doctest::Approx(1.0F - (0.28F * (1.0F - cosines[i]) / 2.0F)).epsilon(0.02));
        darkest = std::min(darkest, shade);
    }
    CHECK(darkest == doctest::Approx(0.72F).epsilon(0.02)); // the north face
}

TEST_CASE("walls that face the sun are brighter than walls that face away") {
    const std::vector<MapBuilding> buildings{squareBuilding(5.0F)};
    const MeshData mesh = buildingMesh(buildings);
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
        if (a.y < 1e-4F) {
            continue; // only above the grime, which darkens the foot of every wall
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
    CHECK(buildBuildingMeshes(buildings).empty());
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

TEST_CASE("a road end at a junction stays square, and a dead end is round") {
    // A 10 m wide road from (0, 0) east to (100, 0). Its end at (0, 0) is a
    // junction. A round end there would reach 5 m west, past the far side of
    // a narrower crossing road, and cut its curb.
    const std::vector<Road> roads{makeRoad("primary", true, {{0, 0}, {100, 0}}, 10.0F)};
    const std::vector<Vec2> junctions{{0.0F, 0.0F}};
    const std::vector<MaterialMesh> parts = buildRoadMeshes(roads, junctions);
    REQUIRE(parts.size() == 1);
    const MeshData& mesh = parts[0].mesh;
    // 1 segment x 2 triangles + 1 disc x 8 triangles, at the dead end only.
    CHECK(mesh.triangleCount() == 2 + 8);
    float west = 0.0F;
    float east = 0.0F;
    for (const Vec3& p : mesh.positions) {
        west = std::min(west, p.x);
        east = std::max(east, p.x);
    }
    CHECK(west == doctest::Approx(0.0F));   // square
    CHECK(east == doctest::Approx(105.0F)); // round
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
    // The 70 m reference view is 120 x 75 m. It shows only 2.5 x about 1.6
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
        {Material::FlatRoof, SurfaceTexture::FlatRoof},
    };
    for (const auto& [material, texture] : expected) {
        CHECK(materialTexture(material) == texture);
        // These materials all lie flat (on the ground, or as a flat roof
        // slab) and use groundUv(). Its 48 m rule only fits a texture of
        // kGroundTextureSize pixels. A smaller one would look stretched.
        CHECK(surfaceTextureSize(texture) == kGroundTextureSize);
    }
    // Walls and tiled roofs have their own UVs: whole window cells, and
    // 12 m of roof slope per texture. So their textures are the small size.
    const std::vector<std::pair<Material, SurfaceTexture>> small{
        {Material::Walls, SurfaceTexture::Facade},
        {Material::RoofTiles, SurfaceTexture::RoofTiles},
    };
    for (const auto& [material, texture] : small) {
        CHECK(materialTexture(material) == texture);
        CHECK(surfaceTextureSize(texture) == kSurfaceTextureSize);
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
    const std::vector<MapBuilding> buildings{squareBuilding(9.0F), hipHouse()};
    for (const MaterialMesh& part : buildBuildingMeshes(buildings)) {
        CHECK(part.mesh.uvs.size() == part.mesh.positions.size());
        CHECK(part.mesh.colors.size() == part.mesh.positions.size());
    }
}

TEST_CASE("any OSM id picks a building color, even the smallest int64") {
    MapBuilding b = squareBuilding(5.0F);
    for (const std::int64_t id : {std::numeric_limits<std::int64_t>::min(), std::int64_t{-1},
                                  std::int64_t{0}, std::numeric_limits<std::int64_t>::max()}) {
        b.osmId = id;
        const std::vector<MapBuilding> buildings{b};
        CHECK(buildingMesh(buildings).triangleCount() == kFlatSquareTriangles);
    }
}

namespace {

// The foot of one outer wall: the first triangle of its lower quad. Its
// corners are the wall's left foot, its right foot, and the point above the
// right foot where the grime ends.
struct WallFoot {
    Vertex left;
    Vertex right;
    Vertex rightUp;
};

std::vector<WallFoot> wallFeet(const MeshData& walls) {
    std::vector<WallFoot> feet;
    for (std::size_t i = 0; i + 2 < walls.positions.size(); i += 3) {
        const auto corner = [&walls, i](std::size_t k) {
            return Vertex{walls.positions[i + k], walls.uvs[i + k], walls.colors[i + k]};
        };
        const Vertex a = corner(0);
        const Vertex b = corner(1);
        const Vertex c = corner(2);
        if (a.position.y == 0.0F && b.position.y == 0.0F && c.position.y > 0.0F) {
            feet.push_back({a, b, c});
        }
    }
    return feet;
}

// How far, in texture pixels, u is from the nearest edge between two cells.
float pixelsFromCellEdge(float u) {
    const float cells = u * kFacadeBaysPerTexture;
    return std::abs(cells - std::round(cells)) * kFacadeCellSize;
}

} // namespace

TEST_CASE("facade layout: whole floors near 3.1 m and whole bays near 3.4 m") {
    for (int step = 5; step <= 300; ++step) {
        const float top = static_cast<float>(step) / 10.0F; // 0.5 to 30 m
        INFO("floors top: " << top);
        const FacadeLayout layout = facadeLayout(10.0F, top);
        REQUIRE(layout.floors >= 1);
        CHECK(static_cast<float>(layout.floors) * layout.floorHeight == doctest::Approx(top));
        if (top >= 1.5F * kFacadeFloorHeight) { // two floors or more
            CHECK(layout.floorHeight >= 0.75F * kFacadeFloorHeight);
            CHECK(layout.floorHeight <= 1.25F * kFacadeFloorHeight);
        }
    }
    for (int step = 1; step <= 600; ++step) {
        const float length = static_cast<float>(step) / 10.0F; // 0.1 to 60 m
        INFO("wall length: " << length);
        const FacadeLayout layout = facadeLayout(length, 6.0F);
        if (length < 1.65F) {
            CHECK(layout.bays == 0); // shorter than half a bay: no window
        } else if (length > 1.75F) {
            REQUIRE(layout.bays >= 1);
            const float bay = length / static_cast<float>(layout.bays);
            CHECK(bay >= 0.5F * kFacadeBayWidth);
            CHECK(bay <= 1.5F * kFacadeBayWidth);
            if (length > 5.2F) { // two bays or more
                CHECK(bay >= 0.75F * kFacadeBayWidth);
                CHECK(bay <= 1.25F * kFacadeBayWidth);
            }
        }
    }
}

TEST_CASE("facade UVs give whole windows: whole cells per bay and per floor") {
    MapBuilding notched = squareBuilding(7.0F);
    notched.footprint = {{0, 0}, {10, 0}, {10, 5}, {9, 6}, {0, 6}}; // one 1.4 m wall
    std::vector<MapBuilding> cases{squareBuilding(3.5F), squareBuilding(12.0F),
                                   squareBuilding(40.0F), notched, hipHouse()};
    cases[2].footprint = {{0, 0}, {23.7F, 0}, {23.7F, 9.5F}, {0, 9.5F}};
    for (const MapBuilding& building : cases) {
        const BuildingShape shape = shapeBuilding(building);
        const bool flat = shape.roof == RoofShape::Flat;
        // The floors stop at the roof slab, under the parapet.
        const float floorsTop = flat ? shape.wallHeight - kParapetHeight : shape.wallHeight;
        INFO("height " << building.height << ", floors top " << floorsTop);
        const std::vector<MapBuilding> one{building};
        const std::vector<WallFoot> feet =
            wallFeet(partOf(buildBuildingMeshes(one), Material::Walls));
        REQUIRE(feet.size() == building.footprint.size());
        for (const WallFoot& foot : feet) {
            // v: the ground is an edge between two cell rows, and so is the
            // top of the floors. In between lie whole floors.
            const float vGround = foot.right.uv.y;
            CHECK(foot.left.uv.y == doctest::Approx(vGround));
            CHECK(isWhole(vGround * kFacadeFloorsPerTexture));
            const float vPerMeter = (foot.rightUp.uv.y - vGround) / foot.rightUp.position.y;
            const float floors = -vPerMeter * floorsTop * kFacadeFloorsPerTexture;
            CHECK(isWhole(floors));
            const Vec3 l = foot.left.position;
            const Vec3 r = foot.right.position;
            const float length = std::hypot(r.x - l.x, r.z - l.z);
            const FacadeLayout layout = facadeLayout(length, floorsTop);
            CHECK(std::lround(floors) == layout.floors);

            // u grows from left to right, seen from outside.
            const float cells = (foot.right.uv.x - foot.left.uv.x) * kFacadeBaysPerTexture;
            CHECK(cells > 0.0F);
            if (layout.bays > 0) {
                CHECK(isWhole(foot.left.uv.x * kFacadeBaysPerTexture));
                CHECK(isWhole(cells));
                CHECK(std::lround(cells) == layout.bays);
            } else {
                // A wall with no window stays on the plain strip between two windows.
                CHECK(pixelsFromCellEdge(foot.left.uv.x) <= kFacadeSideMargin);
                CHECK(pixelsFromCellEdge(foot.right.uv.x) <= kFacadeSideMargin);
            }
        }
    }
}

TEST_CASE("the parapet shows only the plain strip under the windows") {
    // 2.0 and 2.5 m: a low building squeezes its one floor. The parapet
    // must still use the texture's own scale, or a sill would show on it.
    for (const float height : {2.0F, 2.5F, 3.5F, 7.0F, 12.0F, 40.0F}) {
        INFO("height " << height);
        const std::vector<MapBuilding> one{squareBuilding(height)};
        const float slab = shapeBuilding(one[0]).wallHeight - kParapetHeight;
        const MeshData walls = partOf(buildBuildingMeshes(one), Material::Walls);
        int above = 0;
        for (std::size_t i = 0; i < walls.positions.size(); ++i) {
            if (walls.positions[i].y < slab - 1e-3F) {
                continue;
            }
            // Pixels up from the bottom edge of the cell this point is in.
            const float cells = walls.uvs[i].y * kFacadeFloorsPerTexture;
            const float pixelsUp = (std::ceil(cells - 1e-3F) - cells) * kFacadeCellSize;
            CHECK(pixelsUp <= kFacadeFootMargin + 0.01F);
            ++above;
        }
        CHECK(above > 0);
    }
}

TEST_CASE("walls get darker toward the ground") {
    const std::vector<MapBuilding> one{squareBuilding(9.0F)};
    const std::vector<WallFoot> feet = wallFeet(partOf(buildBuildingMeshes(one), Material::Walls));
    REQUIRE(feet.size() == 4);
    for (const WallFoot& foot : feet) {
        // The grime ends at mid-height, the top of the lower quad.
        CHECK(foot.rightUp.position.y == doctest::Approx(4.5F));
        const float ratio = static_cast<float>(brightness(foot.right.color)) /
                            static_cast<float>(brightness(foot.rightUp.color));
        // rgba(45, 38, 30, 0.45) over the plaster: about a third darker.
        CHECK(ratio == doctest::Approx(0.64F).epsilon(0.03));
        CHECK(foot.left.color == foot.right.color);
    }
}

TEST_CASE("roof tiles run down each face, with each tile's lit side toward the sun") {
    MapBuilding house = hipHouse();
    // Turn the house by 30 degrees, so no face looks along an axis.
    const float cosA = std::cos(0.5236F);
    const float sinA = std::sin(0.5236F);
    for (Vec2& p : house.footprint) {
        p = {(p.x * cosA) - (p.y * sinA), (p.x * sinA) + (p.y * cosA)};
    }
    const std::vector<MapBuilding> one{house};
    const BuildingShape shape = shapeBuilding(house);
    REQUIRE(shape.roof == RoofShape::Hip);
    const MeshData tiles = partOf(buildBuildingMeshes(one), Material::RoofTiles);
    REQUIRE(tiles.triangleCount() == 6);
    const float meters = static_cast<float>(kSurfaceTextureSize) / kTexelsPerMeter;
    // The mesh code's kTowardSun: shadows fall the other way. Using the real
    // constant keeps this test right if the sun ever moves.
    const Vec2 towardSun{-kShadowPerMeter.x, -kShadowPerMeter.y};

    for (std::size_t i = 0; i < tiles.triangleCount(); ++i) {
        const Vec3 n = normalOf(tiles, i);
        const float run = std::hypot(n.x, n.z);
        const Vec2 downhill{n.x / run, -n.z / run}; // the way the face looks, on the ground
        Vec2 along{-downhill.y, downhill.x};
        if ((along.x * towardSun.x) + (along.y * towardSun.y) > 0.0F) {
            along = {-along.x, -along.y}; // u must grow away from the sun
        }
        const float sinSlope = run / std::hypot(run, n.y);
        for (std::size_t k = 0; k < 3; ++k) {
            const Vec3 p = tiles.positions.at((i * 3) + k);
            const Vec2 uv = tiles.uvs.at((i * 3) + k);
            // v is 0 at the eave, and grows by the distance up the slope.
            CHECK(uv.y * meters == doctest::Approx((p.y - shape.wallHeight) / sinSlope));
            // Between two corners, u changes by their distance along the eave.
            const Vec3 q = tiles.positions.at(i * 3);
            const Vec2 uvQ = tiles.uvs.at(i * 3);
            const float alongMeters = ((p.x - q.x) * along.x) - ((p.z - q.z) * along.y);
            CHECK((uv.x - uvQ.x) * meters == doctest::Approx(alongMeters).epsilon(1e-3));
        }
    }
}

TEST_CASE("each house gets its own roof tile color") {
    std::vector<Rgba> seen;
    std::int64_t nextId = 1;
    for (int house = 0; house < 24; ++house) {
        const std::vector<MapBuilding> one{hipHouse(nextId)};
        nextId = one[0].osmId + 1;
        // The same footprint gives the same first face, with the same sun
        // shade. So only the tile color can make it differ.
        const Rgba c = partOf(buildBuildingMeshes(one), Material::RoofTiles).colors.at(0);
        // The GPU multiplies the texture by this tint. So the roof shows
        // about the texture's main color times the tint: still red-brown.
        const auto shown = [](std::uint8_t tint, std::uint8_t base) { return tint * base / 255; };
        CHECK(shown(c.r, kRoofTileBase.r) > shown(c.g, kRoofTileBase.g));
        CHECK(shown(c.g, kRoofTileBase.g) > shown(c.b, kRoofTileBase.b));
        if (std::ranges::find(seen, c) == seen.end()) {
            seen.push_back(c);
        }
    }
    CHECK(seen.size() >= 3); // the art doc has four tile colors
    CHECK(seen.size() <= 4);
}

TEST_CASE("a hip roof has a ridge cap along its ridge") {
    const std::vector<MapBuilding> one{hipHouse()};
    const BuildingShape shape = shapeBuilding(one[0]);
    const MeshData cap = partOf(buildBuildingMeshes(one), Material::Plain);
    REQUIRE(cap.triangleCount() == 2);
    CHECK(normalOf(cap, 0).y > 0.0F);
    CHECK(normalOf(cap, 1).y > 0.0F);
    const Vec2 a = shape.ridgeStart;
    const Vec2 b = shape.ridgeEnd;
    const float length = std::hypot(b.x - a.x, b.y - a.y);
    for (std::size_t i = 0; i < cap.positions.size(); ++i) {
        const Vec3 p = cap.positions[i];
        CHECK(p.y > shape.topHeight); // just above the roof faces
        CHECK(p.y < shape.topHeight + 0.1F);
        // Distance from the ridge line, on the ground: half the cap's width.
        const float across = std::abs(((p.x - a.x) * (b.y - a.y)) - ((-p.z - a.y) * (b.x - a.x)));
        CHECK(across / length == doctest::Approx(0.15F));
        CHECK(cap.colors[i] == cap.colors.front());
    }
}

namespace {

// How bright a color looks to the eye (Rec. 709 luma), 0 to 255.
float luma(float r, float g, float b) {
    return (0.2126F * r) + (0.7152F * g) + (0.0722F * b);
}

// The mean color of a texture, shown by the GPU under `tint`. The GPU
// multiplies each texel by tint / 255, so the mean is multiplied too.
float shownLuma(const ImageRgba& texture, Rgba tint) {
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
    for (const Rgba& texel : texture.pixels()) {
        r += texel.r;
        g += texel.g;
        b += texel.b;
    }
    const auto count = static_cast<double>(texture.pixels().size());
    const auto mean = [count](double sum, std::uint8_t channel) {
        return static_cast<float>(sum / count * channel / 255.0);
    };
    return luma(mean(r, tint.r), mean(g, tint.g), mean(b, tint.b));
}

} // namespace

TEST_CASE("the ridge cap is darker than every roof face of its own house") {
    // The cap has no texture, so it shows its own color. The faces show the
    // tile texture times their tint. The renderer paints with seed 1.
    const ImageRgba tilesTexture = makeSurfaceTexture(SurfaceTexture::RoofTiles, 1);
    std::int64_t nextId = 1;
    std::vector<Rgba> caps;
    for (int house = 0; house < 24; ++house) {
        const std::vector<MapBuilding> one{hipHouse(nextId)};
        nextId = one[0].osmId + 1;
        const std::vector<MaterialMesh> parts = buildBuildingMeshes(one);
        const MeshData tiles = partOf(parts, Material::RoofTiles);
        const Rgba cap = partOf(parts, Material::Plain).colors.at(0);
        // The cap keeps the red-brown of the tiles.
        CHECK(cap.r > cap.g);
        CHECK(cap.g > cap.b);
        // Darker than the darkest face, by a clear margin. A face turned
        // fully away from the sun is 28% darker than one that faces it. So
        // 0.72 times the brightest face is at least as dark as any face this
        // house could have, whichever way it is turned.
        float darkest = 255.0F;
        for (const Rgba& faceTint : tiles.colors) {
            darkest = std::min(darkest, shownLuma(tilesTexture, faceTint));
        }
        const Rgba litTint = *std::ranges::max_element(
            tiles.colors, [](Rgba a, Rgba b) { return brightness(a) < brightness(b); });
        const float worstFace = shownLuma(tilesTexture, litTint) * 0.72F;
        const float capLuma = luma(cap.r, cap.g, cap.b);
        INFO("cap " << capLuma << ", darkest face " << darkest << ", worst face " << worstFace);
        CHECK(capLuma < 0.85F * darkest);
        CHECK(capLuma < 0.85F * worstFace);
        if (std::ranges::find(caps, cap) == caps.end()) {
            caps.push_back(cap);
        }
    }
    CHECK(caps.size() >= 3); // each tile color gets its own cap color
}

TEST_CASE("the inset ring of an L shape turns the inward corner right") {
    // The corner at (7, 7) points into the building (a reflex corner).
    const std::vector<Vec2> l{{0, 0}, {14, 0}, {14, 7}, {7, 7}, {7, 14}, {0, 14}};
    const std::optional<std::vector<Vec2>> inner = insetRing(l, 0.35F);
    REQUIRE(inner.has_value());
    const std::vector<Vec2> expected{{0.35F, 0.35F}, {13.65F, 0.35F}, {13.65F, 6.65F},
                                     {6.65F, 6.65F}, {6.65F, 13.65F}, {0.35F, 13.65F}};
    REQUIRE(inner->size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        INFO("corner " << i);
        CHECK((*inner)[i].x == doctest::Approx(expected[i].x));
        CHECK((*inner)[i].y == doctest::Approx(expected[i].y));
    }

    // The parapet's top band faces up and covers the band between the two
    // rings exactly once: no gap and no overlap at the inward corner.
    MapBuilding building = squareBuilding(9.0F);
    building.footprint = l;
    const std::vector<MapBuilding> one{building};
    const MeshData walls = partOf(buildBuildingMeshes(one), Material::Walls);
    float bandArea = 0.0F;
    for (std::size_t i = 0; i < walls.triangleCount(); ++i) {
        const Vec3 n = normalOf(walls, i);
        if (std::abs(n.y) > 1e-4F) {
            CHECK(n.y > 0.0F);
            bandArea += n.y / 2.0F; // a flat triangle's normal is twice its area
        }
    }
    const float outerArea = 147.0F;                         // 14 x 14, less the 7 x 7 notch
    const float innerArea = (13.3F * 6.3F) + (6.3F * 7.0F); // the same L, moved in
    CHECK(bandArea == doctest::Approx(outerArea - innerArea));
}

TEST_CASE("a footprint too thin for a parapet gets none, so nothing folds") {
    // Thinner than two parapet widths: the two long sides would cross over.
    const std::vector<Vec2> thin{{0, 0}, {10, 0}, {10, 0.5F}, {0, 0.5F}};
    CHECK_FALSE(insetRing(thin, kParapetWidth).has_value());
    // Two rooms joined by a 0.5 m neck: the neck's two sides would cross.
    const std::vector<Vec2> neck{{0, 0},   {10, 0},  {10, 4.75F}, {14, 4.75F}, {14, 0},  {24, 0},
                                 {24, 10}, {14, 10}, {14, 5.25F}, {10, 5.25F}, {10, 10}, {0, 10}};
    CHECK_FALSE(insetRing(neck, kParapetWidth).has_value());
    // A short 0.2 m step in a wall is fine: nothing folds there.
    const std::vector<Vec2> step{{0, 0}, {10, 0}, {10, 0.2F}, {20, 0.2F}, {20, 10}, {0, 10}};
    CHECK(insetRing(step, kParapetWidth).has_value());

    // The thin building gets walls and a slab on top of them, and no parapet.
    MapBuilding building = squareBuilding(5.0F);
    building.footprint = thin;
    const std::vector<MapBuilding> one{building};
    const std::vector<MaterialMesh> parts = buildBuildingMeshes(one);
    const MeshData walls = partOf(parts, Material::Walls);
    CHECK(walls.triangleCount() == 4 * 4); // 4 walls of 2 quads, nothing else
    for (std::size_t i = 0; i < walls.triangleCount(); ++i) {
        CHECK(std::abs(normalOf(walls, i).y) < 1e-4F); // no parapet top
    }
    const MeshData slab = partOf(parts, Material::FlatRoof);
    REQUIRE(slab.triangleCount() == 2);
    for (const Vec3& p : slab.positions) {
        CHECK(p.y == doctest::Approx(5.0F)); // right on top of the walls
    }
}

TEST_CASE("a flat roof slab has concrete texture in world space") {
    const std::vector<MapBuilding> one{squareBuilding(9.0F)};
    const MeshData slab = partOf(buildBuildingMeshes(one), Material::FlatRoof);
    REQUIRE(slab.triangleCount() == 2);
    for (std::size_t i = 0; i < slab.positions.size(); ++i) {
        CHECK(slab.positions[i].y == doctest::Approx(9.0F - kParapetHeight));
        checkWorldUv(slab.positions[i], slab.uvs[i]);
        const Rgba tint = slab.colors[i];
        CHECK(tint.r == tint.g); // a gray tint keeps the concrete's own color
        CHECK(tint.g == tint.b);
        CHECK(tint.r >= 230);
    }
}
