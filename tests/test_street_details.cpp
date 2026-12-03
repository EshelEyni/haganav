#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/street_details.hpp"
#include "core/map/triangulate.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

Road makeRoad(std::string kind, std::vector<Vec2> points, float width, bool oneway = false) {
    Road road;
    road.kind = std::move(kind);
    road.drivable = road.kind != "footway";
    road.width = width;
    road.oneway = oneway;
    road.points = std::move(points);
    return road;
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// One edge from node `from` to node `to`, along road `road`.
void addEdge(CityMap& map, std::size_t from, std::size_t to, std::size_t road) {
    map.graph.edges.push_back(
        {from, to, distanceBetween(map.graph.nodes[from], map.graph.nodes[to]), road});
}

// A two-way link: one edge each way.
void addTwoWay(CityMap& map, std::size_t a, std::size_t b, std::size_t road) {
    addEdge(map, a, b, road);
    addEdge(map, b, a, road);
}

// A T junction at (0, 0). An 8 m tertiary road runs east-west through it
// (road 0). A 6.5 m residential road leaves it to the north (road 1).
// Nodes: 0 west end, 1 junction, 2 east end, 3 north end.
CityMap tJunction(float sideLength = 100.0F, std::string sideKind = "residential") {
    CityMap map;
    map.roads.push_back(
        makeRoad("tertiary", {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}}, 8.0F));
    map.roads.push_back(makeRoad(std::move(sideKind), {{0.0F, 0.0F}, {0.0F, sideLength}}, 6.5F));
    map.graph.nodes = {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}, {0.0F, sideLength}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 0);
    addTwoWay(map, 1, 3, 1);
    return map;
}

std::vector<PaintPiece> piecesOf(const std::vector<PaintPiece>& pieces, PaintKind kind) {
    std::vector<PaintPiece> found;
    std::ranges::copy_if(pieces, std::back_inserter(found),
                         [kind](const PaintPiece& p) { return p.kind == kind; });
    return found;
}

// True when every point of the piece is inside the box.
bool inside(const PaintPiece& piece, Vec2 min, Vec2 max) {
    constexpr float kSlack = 0.001F;
    return std::ranges::all_of(piece.outline, [&](Vec2 p) {
        return p.x >= min.x - kSlack && p.x <= max.x + kSlack && p.y >= min.y - kSlack &&
               p.y <= max.y + kSlack;
    });
}

Vec2 centerOf(const PaintPiece& piece) {
    Vec2 sum;
    for (const Vec2 p : piece.outline) {
        sum = {sum.x + p.x, sum.y + p.y};
    }
    const auto n = static_cast<float>(piece.outline.size());
    return {sum.x / n, sum.y / n};
}

// Triangle i of a mesh, on the ground plane (render z is minus north).
Vec2 groundCentroid(const MeshData& mesh, std::size_t i) {
    Vec2 sum;
    for (std::size_t k = 0; k < 3; ++k) {
        const Vec3 p = mesh.positions.at((i * 3) + k);
        sum = {sum.x + p.x, sum.y - p.z};
    }
    return {sum.x / 3.0F, sum.y / 3.0F};
}

// The y part of a triangle's normal. Positive means it faces up.
float upwardNormal(const MeshData& mesh, std::size_t i) {
    const Vec3 a = mesh.positions.at(i * 3);
    const Vec3 b = mesh.positions.at((i * 3) + 1);
    const Vec3 c = mesh.positions.at((i * 3) + 2);
    return ((b.z - a.z) * (c.x - a.x)) - ((b.x - a.x) * (c.z - a.z));
}

} // namespace

TEST_CASE("a two-way road that passes through a node does not make a junction") {
    CityMap map = tJunction();
    map.graph.edges.resize(4); // drop the side road: node 1 keeps 2 arms (west, east)
    CHECK(findJunctions(map.graph, map.roads).empty());
}

TEST_CASE("three arms make a junction, and a two-way link is one arm") {
    const CityMap map = tJunction();
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    REQUIRE(junctions.size() == 1);
    CHECK(junctions[0].node == 1);
    CHECK(junctions[0].position.x == 0.0F);
    REQUIRE(junctions[0].arms.size() == 3); // six edges touch node 1, but only 3 neighbors
    CHECK(junctions[0].arms[0].neighbor == 0);
    CHECK(junctions[0].arms[1].neighbor == 2);
    CHECK(junctions[0].arms[2].neighbor == 3);
    CHECK(junctions[0].arms[2].road == 1);
    for (const JunctionArm& arm : junctions[0].arms) {
        CHECK(arm.inbound);
    }
}

TEST_CASE("a one-way arm counts, and is inbound only when it drives toward the junction") {
    CityMap map = tJunction();
    map.roads[1].oneway = true;
    map.graph.edges.resize(4);

    SUBCASE("toward the junction") {
        addEdge(map, 3, 1, 1);
        const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
        REQUIRE(junctions.size() == 1);
        CHECK(junctions[0].arms[2].inbound);
    }
    SUBCASE("away from the junction") {
        addEdge(map, 1, 3, 1);
        const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
        REQUIRE(junctions.size() == 1);
        CHECK_FALSE(junctions[0].arms[2].inbound);
    }
}

TEST_CASE("a service road (a driveway) does not make a junction") {
    const CityMap map = tJunction(100.0F, "service");
    CHECK(findJunctions(map.graph, map.roads).empty());
}

TEST_CASE("two roads between the same two nodes are one arm") {
    CityMap map = tJunction();
    map.roads.push_back(makeRoad("residential", {{0.0F, 0.0F}, {0.0F, 100.0F}}, 6.5F));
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
    CHECK_FALSE(residential.centerLine);

    const StreetStyle tertiary = streetStyle(makeRoad("tertiary", {}, 8.0F));
    CHECK(tertiary.sidewalk == doctest::Approx(3.2F));
    CHECK(tertiary.curb == CurbPaint::BlueWhite);
    CHECK(tertiary.centerLine);
    CHECK(tertiary.rank > residential.rank);

    // A one-lane tertiary road has no center line.
    CHECK_FALSE(streetStyle(makeRoad("tertiary", {}, 3.3F)).centerLine);
    // A slip road has a narrow sidewalk and a plain curb.
    const StreetStyle link = streetStyle(makeRoad("secondary_link", {}, 6.0F));
    CHECK(link.sidewalk == doctest::Approx(1.5F));
    CHECK(link.curb == CurbPaint::White);

    // Shared streets are pavers from edge to edge. Highways, driveways and
    // footways get no sidewalk and no curb.
    for (const char* kind : {"living_street", "motorway", "service", "footway"}) {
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
        CHECK(spans[2].end == doctest::Approx(100.0F));
    }
    SUBCASE("two junctions close together share one red span") {
        const std::vector<float> stations{50.0F, 30.0F};
        const std::vector<CurbSpan> spans = curbSpans(100.0F, stations, CurbPaint::White);
        REQUIRE(spans.size() == 3);
        CHECK(spans[1].paint == CurbPaint::RedWhite);
        CHECK(spans[1].start == doctest::Approx(10.0F));
        CHECK(spans[1].end == doctest::Approx(70.0F));
    }
    SUBCASE("no junction") {
        const std::vector<CurbSpan> spans = curbSpans(30.0F, {}, CurbPaint::White);
        REQUIRE(spans.size() == 1);
        CHECK(spans[0].end == doctest::Approx(30.0F));
        CHECK(spans[0].paint == CurbPaint::White);
    }
}

TEST_CASE("a T junction gets a crossing on every arm and a stop on the minor arm") {
    const CityMap map = tJunction();
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    const std::vector<PaintPiece> paint = layoutRoadPaint(map, junctions);

    for (const PaintPiece& piece : paint) {
        CHECK(signedArea2(piece.outline) > 0.0F); // counter-clockwise: faces up
        // Worn paint: 55% to 90% opacity.
        CHECK(piece.alpha >= 140);
        CHECK(piece.alpha <= 230);
    }

    // The crossings start past the corner of the widest road and its
    // sidewalk: 4 m + 3.2 m + 0.8 m = 8 m from the center. They are 3 m long.
    const std::vector<PaintPiece> stripes = piecesOf(paint, PaintKind::ZebraStripe);
    const auto count = [&](Vec2 min, Vec2 max) {
        return std::ranges::count_if(stripes,
                                     [&](const PaintPiece& p) { return inside(p, min, max); });
    };
    CHECK(count({-3.25F, 8.0F}, {3.25F, 11.0F}) == 6); // north: 6.5 m wide
    CHECK(count({8.0F, -4.0F}, {11.0F, 4.0F}) == 7);   // east: 8 m wide
    CHECK(count({-11.0F, -4.0F}, {-8.0F, 4.0F}) == 7); // west
    CHECK(stripes.size() == 20);

    // Only the residential arm ranks below the junction's biggest road. Its
    // cars drive south, so with right-hand traffic their lane is the west
    // half. The stop line spans that lane, 1 m past the crossing.
    const std::vector<PaintPiece> stopLines = piecesOf(paint, PaintKind::StopLine);
    REQUIRE(stopLines.size() == 1);
    CHECK(inside(stopLines[0], {-3.25F, 12.0F}, {0.0F, 12.5F}));

    // עצור lies in the same lane, past the stop line. It faces the driver,
    // so the reader's right is west. Ayin, the first letter, is the
    // westernmost one, and its tail points north, away from the junction.
    const std::vector<PaintPiece> letters = piecesOf(paint, PaintKind::StopText);
    REQUIRE(letters.size() == 4);
    for (const PaintPiece& letter : letters) {
        CHECK(inside(letter, {-3.25F, 14.0F}, {0.0F, 16.0F}));
    }
    const auto westmost =
        std::ranges::min_element(letters, {}, [](const PaintPiece& p) { return centerOf(p).x; });
    const auto reachNorth = [](const PaintPiece& p) {
        return std::ranges::max(p.outline, {}, &Vec2::y).y;
    };
    for (const PaintPiece& letter : letters) {
        if (&letter != &*westmost) {
            CHECK(reachNorth(letter) < reachNorth(*westmost));
        }
    }

    // A dashed center line on the tertiary road only. It stops 1 m past the
    // crossings: 8 + 3 + 1 = 12 m from the center.
    const std::vector<PaintPiece> dashes = piecesOf(paint, PaintKind::CenterDash);
    CHECK(dashes.size() > 10);
    for (const PaintPiece& dash : dashes) {
        CHECK(inside(dash, {-100.0F, -0.1F}, {100.0F, 0.1F}));
        CHECK(std::abs(centerOf(dash).x) > 12.0F);
    }
}

TEST_CASE("markings that do not fit on a short arm are left out") {
    SUBCASE("a dead end 15 m away: no room for the word") {
        const CityMap map = tJunction(15.0F);
        const std::vector<PaintPiece> paint =
            layoutRoadPaint(map, findJunctions(map.graph, map.roads));
        CHECK(piecesOf(paint, PaintKind::ZebraStripe).size() == 20);
        CHECK(piecesOf(paint, PaintKind::StopLine).size() == 1);
        CHECK(piecesOf(paint, PaintKind::StopText).empty());
    }
    SUBCASE("a second junction 24 m away: each gets half of the arm") {
        CityMap map = tJunction(24.0F);
        map.roads.push_back(
            makeRoad("residential", {{-50.0F, 24.0F}, {0.0F, 24.0F}, {50.0F, 24.0F}}, 6.5F));
        map.graph.nodes.push_back({-50.0F, 24.0F});
        map.graph.nodes.push_back({50.0F, 24.0F});
        addTwoWay(map, 4, 3, 2);
        addTwoWay(map, 3, 5, 2);
        const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
        REQUIRE(junctions.size() == 2);
        const std::vector<PaintPiece> paint = layoutRoadPaint(map, junctions);
        // The lower crossing ends 11 m up the arm, within its 12 m half. The
        // stop line would end at 12.5 m, so it is left out.
        CHECK(piecesOf(paint, PaintKind::StopLine).empty());
        // Both junctions still get a crossing on the shared arm, and the two
        // never overlap.
        const std::vector<PaintPiece> stripes = piecesOf(paint, PaintKind::ZebraStripe);
        const auto onArm = std::ranges::count_if(
            stripes, [](const PaintPiece& p) { return inside(p, {-3.25F, 4.0F}, {3.25F, 20.0F}); });
        CHECK(onArm == 12);
    }
}

TEST_CASE("street detail meshes: sidewalks, then curbs under the roads, paint over them") {
    const CityMap map = tJunction();
    const StreetDetailMeshes meshes = buildStreetDetailMeshes(map);
    REQUIRE(meshes.underRoads.size() == 2);
    CHECK(meshes.underRoads[0].material == Material::SidewalkPavers);
    CHECK(meshes.underRoads[1].material == Material::Plain);
    REQUIRE(meshes.overRoads.size() == 1);
    CHECK(meshes.overRoads[0].material == Material::Plain);

    const std::vector<std::pair<const MeshData*, float>> layers{
        {&meshes.underRoads[0].mesh, kSidewalkLayerHeight},
        {&meshes.underRoads[1].mesh, kCurbLayerHeight},
        {&meshes.overRoads[0].mesh, kPaintLayerHeight},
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

    // Curb colors. Every curb triangle spans its road, so its centroid lies
    // near the center line. Measure along the road from the junction.
    const Rgba red{0x8e, 0x3a, 0x33, 255};
    const Rgba blue{0x3a, 0x58, 0x78, 255};
    const MeshData& curbs = meshes.underRoads[1].mesh;
    int reds = 0;
    int blues = 0;
    for (std::size_t i = 0; i < curbs.triangleCount(); ++i) {
        const Rgba color = curbs.colors.at(i * 3);
        const Vec2 c = groundCentroid(curbs, i);
        const bool onSideRoad = c.y > 4.5F;
        const float station = onSideRoad ? c.y : std::abs(c.x);
        if (color == red) {
            ++reds;
            CHECK(station < kRedCurbReach);
        } else if (color == blue) {
            ++blues;
            CHECK_FALSE(onSideRoad); // a residential curb is white away from junctions
            CHECK(station > kRedCurbReach - 0.01F);
        }
    }
    CHECK(reds > 0);
    CHECK(blues > 0);
}
