#include "core/map/building_shape.hpp"
#include "core/map/city_mesh.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

using namespace haganav::core;

namespace {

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
    Road road;
    road.kind = "residential";
    road.drivable = true;
    road.width = 6.0F;
    road.points = {{0, 0}, {100, 0}, {100, 50}};
    const std::vector<Road> roads{road};
    const MeshData mesh = buildRoadMesh(roads);
    // 2 segments x 2 triangles + 3 joint discs x 8 triangles
    CHECK(mesh.triangleCount() == (2 * 2) + (3 * 8));
    for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
        CHECK(normalOf(mesh, i).y > 0.0F);
    }
    for (const Vec3& p : mesh.positions) {
        CHECK(p.y == doctest::Approx(kRoadLayerHeight));
    }
}

TEST_CASE("major roads sit above minor roads and paths") {
    CHECK(kLandUseLayerHeight < kPathLayerHeight);
    CHECK(kPathLayerHeight < kRoadLayerHeight);
    CHECK(kRoadLayerHeight < kMajorRoadLayerHeight);

    Road path;
    path.kind = "footway";
    path.width = 2.0F;
    path.points = {{0, 0}, {10, 0}};
    Road primary = path;
    primary.kind = "primary";
    primary.drivable = true;
    const std::vector<Road> roads{primary, path};
    const MeshData mesh = buildRoadMesh(roads);
    // Paths are drawn first, big roads last.
    CHECK(mesh.positions.front().y == doctest::Approx(kPathLayerHeight));
    CHECK(mesh.positions.back().y == doctest::Approx(kMajorRoadLayerHeight));
}

TEST_CASE("land use polygons become upward triangles with their kind's color") {
    LandUse park;
    park.kind = LandUseKind::Park;
    park.polygon = {{0, 0}, {30, 0}, {30, 30}, {0, 30}};
    LandUse water = park;
    water.kind = LandUseKind::Water;
    const std::vector<LandUse> areas{park, water};
    const MeshData mesh = buildLandUseMesh(areas);
    REQUIRE(mesh.triangleCount() == 4);
    CHECK(normalOf(mesh, 0).y > 0.0F);
    CHECK_FALSE(mesh.colors.front() == mesh.colors.back()); // park and water differ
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
