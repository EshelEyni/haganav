#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/street_details.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

Road makeRoad(std::string kind, std::vector<Vec2> points, float width) {
    Road road;
    road.kind = std::move(kind);
    road.drivable = road.kind != "footway";
    road.width = width;
    road.points = std::move(points);
    return road;
}

// One edge from node `from` to node `to`, along road `road`.
void addEdge(CityMap& map, std::size_t from, std::size_t to, std::size_t road) {
    const Vec2 a = map.graph.nodes[from];
    const Vec2 b = map.graph.nodes[to];
    map.graph.edges.push_back({from, to, std::hypot(b.x - a.x, b.y - a.y), road});
}

// A two-way link: one edge each way.
void addTwoWay(CityMap& map, std::size_t a, std::size_t b, std::size_t road) {
    addEdge(map, a, b, road);
    addEdge(map, b, a, road);
}

// A T junction at (0, 0). An 8 m tertiary road runs east-west through it
// (road 0). A 6.5 m road of `sideKind` leaves it to the north (road 1).
// Nodes: 0 west end, 1 junction, 2 east end, 3 north end.
CityMap tJunction(const std::string& sideKind = "residential") {
    CityMap map;
    map.roads.push_back(
        makeRoad("tertiary", {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}}, 8.0F));
    map.roads.push_back(makeRoad(sideKind, {{0.0F, 0.0F}, {0.0F, 100.0F}}, 6.5F));
    map.graph.nodes = {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}, {0.0F, 100.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 0);
    addTwoWay(map, 1, 3, 1);
    return map;
}

// The centroid of triangle i, on the ground (render z is minus north).
Vec2 groundCentroid(const MeshData& mesh, std::size_t i) {
    Vec2 sum;
    for (std::size_t k = 0; k < 3; ++k) {
        const Vec3 p = mesh.positions.at((i * 3) + k);
        sum = {sum.x + p.x, sum.y - p.z};
    }
    return {sum.x / 3.0F, sum.y / 3.0F};
}

// The up (y) part of triangle i's normal. Positive means it faces up.
float upwardNormal(const MeshData& mesh, std::size_t i) {
    const Vec3 a = mesh.positions.at(i * 3);
    const Vec3 b = mesh.positions.at((i * 3) + 1);
    const Vec3 c = mesh.positions.at((i * 3) + 2);
    return ((b.z - a.z) * (c.x - a.x)) - ((b.x - a.x) * (c.z - a.z));
}

} // namespace

TEST_CASE("a two-way road that passes through a node does not make a junction") {
    CityMap map = tJunction();
    map.graph.edges.resize(4); // drop the side road: node 1 keeps 2 arms, west and east
    CHECK(findJunctions(map.graph, map.roads).empty());
}

TEST_CASE("three arms make a junction, and a two-way link is one arm") {
    const CityMap map = tJunction();
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    REQUIRE(junctions.size() == 1);
    CHECK(junctions[0].node == 1);
    CHECK(junctions[0].position.x == 0.0F);
    CHECK(junctions[0].position.y == 0.0F);
    // Six edges touch node 1, but they lead to only 3 neighbors.
    REQUIRE(junctions[0].arms.size() == 3);
    CHECK(junctions[0].arms[0].neighbor == 0);
    CHECK(junctions[0].arms[1].neighbor == 2);
    CHECK(junctions[0].arms[2].neighbor == 3);
    CHECK(junctions[0].arms[2].road == 1);
}

TEST_CASE("a one-way road is an arm too, whichever way it drives") {
    CityMap map = tJunction();
    map.graph.edges.resize(4);
    SUBCASE("toward the junction") {
        addEdge(map, 3, 1, 1);
    }
    SUBCASE("away from the junction") {
        addEdge(map, 1, 3, 1);
    }
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    REQUIRE(junctions.size() == 1);
    CHECK(junctions[0].arms.size() == 3);
}

TEST_CASE("a service road (a driveway) does not make a junction") {
    const CityMap map = tJunction("service");
    CHECK(findJunctions(map.graph, map.roads).empty());
}

TEST_CASE("two roads between the same two nodes are one arm") {
    CityMap map = tJunction();
    map.roads.push_back(makeRoad("residential", {{0.0F, 100.0F}, {0.0F, 0.0F}}, 6.5F));
    addTwoWay(map, 3, 1, 2);
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    REQUIRE(junctions.size() == 1);
    REQUIRE(junctions[0].arms.size() == 3);
    CHECK(junctions[0].arms[2].road == 1); // the lower road index wins
}

TEST_CASE("street styles follow the road kind") {
    const StreetStyle residential = streetStyle(makeRoad("residential", {}, 6.5F));
    CHECK(residential.sidewalk == doctest::Approx(2.4F));
    CHECK(residential.curb == CurbPaint::White);

    const StreetStyle tertiary = streetStyle(makeRoad("tertiary", {}, 8.0F));
    CHECK(tertiary.sidewalk == doctest::Approx(3.2F));
    CHECK(tertiary.curb == CurbPaint::BlueWhite);

    // A slip road between big roads gets a narrow sidewalk and a plain curb.
    const StreetStyle link = streetStyle(makeRoad("secondary_link", {}, 6.0F));
    CHECK(link.sidewalk == doctest::Approx(1.5F));
    CHECK(link.curb == CurbPaint::White);

    // Shared streets are pavers from edge to edge. Highways, driveways and
    // footways get no sidewalk and no curb.
    for (const char* kind : {"living_street", "motorway", "trunk", "service", "footway"}) {
        CAPTURE(kind);
        const StreetStyle style = streetStyle(makeRoad(kind, {}, 6.0F));
        CHECK(style.sidewalk == 0.0F);
        CHECK(style.curb == CurbPaint::None);
    }
}

TEST_CASE("curbs are red-white within 20 m of a junction, along the road") {
    SUBCASE("a junction at the start") {
        const std::vector<float> stations{0.0F};
        const std::vector<CurbSpan> spans = curbSpans(100.0F, stations, CurbPaint::BlueWhite);
        REQUIRE(spans.size() == 2);
        CHECK(spans[0].start == 0.0F);
        CHECK(spans[0].end == doctest::Approx(20.0F));
        CHECK(spans[0].paint == CurbPaint::RedWhite);
        CHECK(spans[1].start == doctest::Approx(20.0F));
        CHECK(spans[1].end == doctest::Approx(100.0F));
        CHECK(spans[1].paint == CurbPaint::BlueWhite);
    }
    SUBCASE("a junction in the middle") {
        const std::vector<float> stations{50.0F};
        const std::vector<CurbSpan> spans = curbSpans(100.0F, stations, CurbPaint::White);
        REQUIRE(spans.size() == 3);
        CHECK(spans[0].paint == CurbPaint::White);
        CHECK(spans[0].end == doctest::Approx(30.0F));
        CHECK(spans[1].paint == CurbPaint::RedWhite);
        CHECK(spans[1].start == doctest::Approx(30.0F));
        CHECK(spans[1].end == doctest::Approx(70.0F));
        CHECK(spans[2].paint == CurbPaint::White);
        CHECK(spans[2].start == doctest::Approx(70.0F));
        CHECK(spans[2].end == doctest::Approx(100.0F));
    }
    SUBCASE("two junctions close together share one red span") {
        const std::vector<float> stations{50.0F, 30.0F}; // in any order
        const std::vector<CurbSpan> spans = curbSpans(100.0F, stations, CurbPaint::White);
        REQUIRE(spans.size() == 3);
        CHECK(spans[0].end == doctest::Approx(10.0F));
        CHECK(spans[1].paint == CurbPaint::RedWhite);
        CHECK(spans[1].start == doctest::Approx(10.0F));
        CHECK(spans[1].end == doctest::Approx(70.0F));
    }
    SUBCASE("no junction") {
        const std::vector<CurbSpan> spans = curbSpans(30.0F, {}, CurbPaint::White);
        REQUIRE(spans.size() == 1);
        CHECK(spans[0].start == 0.0F);
        CHECK(spans[0].end == doctest::Approx(30.0F));
        CHECK(spans[0].paint == CurbPaint::White);
    }
}

TEST_CASE("sidewalks, then curbs, as flat meshes that face up") {
    const std::vector<MaterialMesh> meshes = buildSidewalkAndCurbMeshes(tJunction());
    REQUIRE(meshes.size() == 2);
    CHECK(meshes[0].material == Material::SidewalkPavers);
    CHECK(meshes[1].material == Material::Plain);
    const std::vector<std::pair<const MeshData*, float>> layers{
        {&meshes[0].mesh, kSidewalkLayerHeight},
        {&meshes[1].mesh, kCurbLayerHeight},
    };
    for (const auto& [mesh, height] : layers) {
        REQUIRE(mesh->triangleCount() > 0);
        for (std::size_t i = 0; i < mesh->triangleCount(); ++i) {
            CHECK(upwardNormal(*mesh, i) > 0.0F); // the GPU would hide a face turned down
        }
        for (const Vec3& p : mesh->positions) {
            CHECK(p.y == doctest::Approx(height));
        }
    }
    // The tertiary road is 8 m wide with 3.2 m sidewalks: 7.2 m from its
    // center. (The side road's sidewalks reach 100 m north, to its end.)
    float reach = 0.0F;
    for (const Vec3& p : meshes[0].mesh.positions) {
        if (std::abs(p.x) < 50.0F && std::abs(p.z) < 50.0F) {
            reach = std::max(reach, std::abs(p.z));
        }
    }
    CHECK(reach == doctest::Approx(7.2F));
}

TEST_CASE("curb stripes: red near the junction, blue along the big road, white on the small one") {
    const std::vector<MaterialMesh> meshes = buildSidewalkAndCurbMeshes(tJunction());
    REQUIRE(meshes.size() == 2);
    const MeshData& curbs = meshes[1].mesh;
    const Rgba red{0x8e, 0x3a, 0x33, 255};
    const Rgba blue{0x3a, 0x58, 0x78, 255};
    int reds = 0;
    int blues = 0;
    for (std::size_t i = 0; i < curbs.triangleCount(); ++i) {
        // A curb triangle spans its whole road, so its centroid lies near the
        // center line. Its station is its distance along the road from the
        // junction at (0, 0).
        const Vec2 c = groundCentroid(curbs, i);
        const bool onSideRoad = c.y > 4.5F;
        const float station = onSideRoad ? c.y : std::abs(c.x);
        const Rgba color = curbs.colors.at(i * 3);
        if (color == red) {
            ++reds;
            CHECK(station < kRedCurbReach);
        } else if (color == blue) {
            ++blues;
            CHECK_FALSE(onSideRoad); // a residential curb stays white away from junctions
            CHECK(station > kRedCurbReach - 0.01F);
        }
    }
    CHECK(reds > 0);
    CHECK(blues > 0);
}
