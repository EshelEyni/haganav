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

MapBuilding squareBuilding(float height) {
    MapBuilding b;
    b.osmId = 7;
    b.height = height;
    b.footprint = {{0, 0}, {10, 0}, {10, 10}, {0, 10}}; // counter-clockwise
    return b;
}

} // namespace

TEST_CASE("a square building has 4 walls and a roof") {
    const std::vector<MapBuilding> buildings{squareBuilding(12.0F)};
    const MeshData mesh = buildBuildingMesh(buildings);
    CHECK(mesh.triangleCount() == (4 * 2) + 2);
    CHECK(mesh.colors.size() == mesh.positions.size());

    float maxY = 0.0F;
    for (const Vec3& p : mesh.positions) {
        maxY = std::max(maxY, p.y);
    }
    CHECK(maxY == doctest::Approx(12.0F));
}

TEST_CASE("walls face outward and the roof faces up, for either winding") {
    MapBuilding clockwise = squareBuilding(5.0F);
    std::reverse(clockwise.footprint.begin(), clockwise.footprint.end());
    for (const MapBuilding& building : {squareBuilding(5.0F), clockwise}) {
        const std::vector<MapBuilding> buildings{building};
        const MeshData mesh = buildBuildingMesh(buildings);
        REQUIRE(mesh.triangleCount() == (4 * 2) + 2);
        // The square's center in render space is (5, *, -5).
        for (std::size_t i = 0; i < mesh.triangleCount(); ++i) {
            const Vec3 n = normalOf(mesh, i);
            const Vec3 a = mesh.positions.at(i * 3);
            if (std::abs(n.y) > 0.5F) {
                CHECK(n.y > 0.0F); // roof
            } else {
                // From the center to the wall and the wall normal point the same way.
                const float dot = ((a.x - 5.0F) * n.x) + ((a.z + 5.0F) * n.z);
                CHECK(dot > 0.0F);
            }
        }
    }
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
        CHECK(buildBuildingMesh(buildings).triangleCount() == (4 * 2) + 2);
    }
}
