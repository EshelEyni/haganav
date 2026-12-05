#include "core/file_io.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/street_details.hpp"
#include "core/map/triangulate.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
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
CityMap tJunction(float sideLength = 100.0F, const std::string& sideKind = "residential") {
    CityMap map;
    map.roads.push_back(
        makeRoad("tertiary", {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}}, 8.0F));
    map.roads.push_back(makeRoad(sideKind, {{0.0F, 0.0F}, {0.0F, sideLength}}, 6.5F));
    map.graph.nodes = {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}, {0.0F, sideLength}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 0);
    addTwoWay(map, 1, 3, 1);
    return map;
}

// Splits the side road of tJunction into two OSM ways, `at` meters north of
// the junction. The new node has 2 arms, so it is not a junction.
void splitSideRoad(CityMap& map, float at) {
    const Road side = map.roads[1];
    const std::size_t far = 3; // the side road's north end
    const std::size_t split = map.graph.nodes.size();
    const std::size_t second = map.roads.size();
    map.roads[1].points = {side.points.front(), {0.0F, at}};
    map.roads.push_back(makeRoad(side.kind, {{0.0F, at}, side.points.back()}, side.width));
    map.graph.nodes.push_back({0.0F, at});
    std::erase_if(map.graph.edges, [](const RoadEdge& edge) { return edge.road == 1; });
    addTwoWay(map, 1, split, 1);
    addTwoWay(map, split, far, second);
}

// Two T junctions only 3 m apart on the tertiary road of tJunction, as on a
// divided road. Their side roads run north side by side, so the crossings on
// the side roads would overlap.
CityMap closeJunctions() {
    CityMap map = tJunction();
    map.roads[0].points = {{-100.0F, 0.0F}, {0.0F, 0.0F}, {3.0F, 0.0F}, {100.0F, 0.0F}};
    map.roads.push_back(makeRoad("residential", {{3.0F, 0.0F}, {3.0F, 100.0F}}, 6.5F));
    map.graph.nodes.push_back({3.0F, 0.0F});   // node 4: the second junction
    map.graph.nodes.push_back({3.0F, 100.0F}); // node 5: the end of its side road
    map.graph.edges.clear();
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 4, 0);
    addTwoWay(map, 4, 2, 0);
    addTwoWay(map, 1, 3, 1);
    addTwoWay(map, 4, 5, 2);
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

// The box around a piece of paint.
GroundBox boxOf(const PaintPiece& piece) {
    GroundBox box{piece.outline.at(0), piece.outline.at(0)};
    for (const Vec2 p : piece.outline) {
        box.min = {std::min(box.min.x, p.x), std::min(box.min.y, p.y)};
        box.max = {std::max(box.max.x, p.x), std::max(box.max.y, p.y)};
    }
    return box;
}

// True when the boxes of two pieces overlap by more than a hair. Pieces that
// only touch do not count.
bool boxesOverlap(const PaintPiece& a, const PaintPiece& b) {
    constexpr float kHair = 0.001F;
    const GroundBox p = boxOf(a);
    const GroundBox q = boxOf(b);
    return p.max.x > q.min.x + kHair && q.max.x > p.min.x + kHair && p.max.y > q.min.y + kHair &&
           q.max.y > p.min.y + kHair;
}

std::vector<PaintPiece> paintOf(const CityMap& map) {
    return layoutRoadPaint(map, findJunctions(map.graph, map.roads));
}

// ---- saved paint ----
// The paint of two maps is saved in tests/data. A test checks that the paint
// stays the same. After a planned change to the paint, save new files with:
//   haganav_tests --no-skip --test-case="save the paint files"

std::filesystem::path dataFile(std::string_view name) {
    return std::filesystem::path(HAGANAV_TEST_DATA_DIR) / name;
}

// The sample town: a T junction of a primary road and a one-way side street.
CityMap sampleTown() {
    MapLoadResult loaded = loadCityMap(dataFile("sample_map.json"));
    REQUIRE(loaded.map);
    return std::move(*loaded.map);
}

// The paint as text, one piece per line: its kind, its alpha and its point
// count, then x and y of each point, to 0.1 mm.
std::string paintText(const std::vector<PaintPiece>& paint) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(4);
    for (const PaintPiece& piece : paint) {
        out << static_cast<int>(piece.kind) << ' ' << static_cast<int>(piece.alpha) << ' '
            << piece.outline.size();
        for (const Vec2 p : piece.outline) {
            out << ' ' << p.x << ' ' << p.y;
        }
        out << '\n';
    }
    return out.str();
}

// Reads paint written by paintText().
std::vector<PaintPiece> parsePaint(const std::string& text) {
    std::istringstream in(text);
    std::vector<PaintPiece> paint;
    int kind = 0;
    int alpha = 0;
    std::size_t count = 0;
    while (in >> kind >> alpha >> count) {
        PaintPiece& piece = paint.emplace_back();
        piece.kind = static_cast<PaintKind>(kind);
        piece.alpha = static_cast<std::uint8_t>(alpha);
        piece.outline.resize(count);
        for (Vec2& p : piece.outline) {
            in >> p.x >> p.y;
        }
    }
    return paint;
}

// True when two pieces have the same kind, alpha and point count, and each
// point is within 1 mm. (The text keeps 0.1 mm.)
bool samePiece(const PaintPiece& a, const PaintPiece& b) {
    constexpr float kMillimeter = 0.001F;
    if (a.kind != b.kind || a.alpha != b.alpha || a.outline.size() != b.outline.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.outline.size(); ++i) {
        if (std::abs(a.outline[i].x - b.outline[i].x) > kMillimeter ||
            std::abs(a.outline[i].y - b.outline[i].y) > kMillimeter) {
            return false;
        }
    }
    return true;
}

const Rgba kRed{0x8e, 0x3a, 0x33, 255};
const Rgba kBlue{0x3a, 0x58, 0x78, 255};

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
    for (const JunctionArm& arm : junctions[0].arms) {
        CHECK(arm.inbound); // two-way: cars drive in on every arm
    }
}

TEST_CASE("a one-way arm counts, and is inbound only when it drives toward the junction") {
    CityMap map = tJunction();
    map.graph.edges.resize(4);
    bool inbound = false;
    SUBCASE("toward the junction") {
        addEdge(map, 3, 1, 1);
        inbound = true;
    }
    SUBCASE("away from the junction") {
        addEdge(map, 1, 3, 1);
    }
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    REQUIRE(junctions.size() == 1);
    REQUIRE(junctions[0].arms.size() == 3);
    CHECK(junctions[0].arms[2].inbound == inbound);
}

TEST_CASE("a service road (a driveway) does not make a junction") {
    const CityMap map = tJunction(100.0F, "service");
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
    CHECK_FALSE(residential.centerLine);

    const StreetStyle tertiary = streetStyle(makeRoad("tertiary", {}, 8.0F));
    CHECK(tertiary.sidewalk == doctest::Approx(3.2F));
    CHECK(tertiary.curb == CurbPaint::BlueWhite);
    CHECK(tertiary.centerLine);
    CHECK(tertiary.rank > residential.rank);

    // A one-lane tertiary road has no center line.
    CHECK_FALSE(streetStyle(makeRoad("tertiary", {}, 3.3F)).centerLine);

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
    SUBCASE("junctions past the ends of the road") {
        // 5 m before the start: red for the first 15 m. 5 m past the end:
        // red for the last 15 m. 25 m past the end: too far to matter.
        const std::vector<float> stations{-5.0F, 105.0F, 125.0F};
        const std::vector<CurbSpan> spans = curbSpans(100.0F, stations, CurbPaint::White);
        REQUIRE(spans.size() == 3);
        CHECK(spans[0].paint == CurbPaint::RedWhite);
        CHECK(spans[0].start == 0.0F);
        CHECK(spans[0].end == doctest::Approx(15.0F));
        CHECK(spans[1].paint == CurbPaint::White);
        CHECK(spans[2].paint == CurbPaint::RedWhite);
        CHECK(spans[2].start == doctest::Approx(85.0F));
        CHECK(spans[2].end == doctest::Approx(100.0F));
    }
    SUBCASE("no junction") {
        const std::vector<CurbSpan> spans = curbSpans(30.0F, {}, CurbPaint::White);
        REQUIRE(spans.size() == 1);
        CHECK(spans[0].start == 0.0F);
        CHECK(spans[0].end == doctest::Approx(30.0F));
        CHECK(spans[0].paint == CurbPaint::White);
    }
}

TEST_CASE("each road's curb spans: red near the junction, also on a way past a split") {
    CityMap map = tJunction();
    splitSideRoad(map, 10.0F); // road 1 is 0-10 m north, road 2 is 10-100 m north
    map.roads.push_back(makeRoad("footway", {{10.0F, 10.0F}, {30.0F, 30.0F}}, 2.0F));
    const std::vector<std::vector<CurbSpan>> spans =
        roadCurbSpans(map, findJunctions(map.graph, map.roads));
    REQUIRE(spans.size() == map.roads.size());

    // The main road meets the junction in its middle, 100 m along.
    REQUIRE(spans[0].size() == 3);
    CHECK(spans[0][0].paint == CurbPaint::BlueWhite);
    CHECK(spans[0][1].paint == CurbPaint::RedWhite);
    CHECK(spans[0][1].start == doctest::Approx(80.0F));
    CHECK(spans[0][1].end == doctest::Approx(120.0F));
    CHECK(spans[0][2].paint == CurbPaint::BlueWhite);

    // The short way is red all along.
    REQUIRE(spans[1].size() == 1);
    CHECK(spans[1][0].paint == CurbPaint::RedWhite);

    // The far way starts 10 m from the junction, so its first 10 m are red.
    REQUIRE(spans[2].size() == 2);
    CHECK(spans[2][0].paint == CurbPaint::RedWhite);
    CHECK(spans[2][0].end == doctest::Approx(10.0F));
    CHECK(spans[2][1].paint == CurbPaint::White);
    CHECK(spans[2][1].end == doctest::Approx(90.0F));

    CHECK(spans[3].empty()); // a footway has no curb
}

TEST_CASE("street meshes: sidewalks and curbs, then roads, then paint, all facing up") {
    const StreetMeshes meshes = buildStreetMeshes(tJunction());
    REQUIRE(meshes.underRoads.size() == 2);
    CHECK(meshes.underRoads[0].material == Material::SidewalkPavers);
    CHECK(meshes.underRoads[1].material == Material::Plain);
    CHECK_FALSE(meshes.roads.empty());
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
    CHECK(kRoadLayerHeight < kPaintLayerHeight);
    // The tertiary road is 8 m wide with 3.2 m sidewalks: 7.2 m from its
    // center. (The side road's sidewalks reach 100 m north, to its end.)
    float reach = 0.0F;
    for (const Vec3& p : meshes.underRoads[0].mesh.positions) {
        if (std::abs(p.x) < 50.0F && std::abs(p.z) < 50.0F) {
            reach = std::max(reach, std::abs(p.z));
        }
    }
    CHECK(reach == doctest::Approx(7.2F));
}

TEST_CASE("a sidewalk end at a junction stays square, and a dead end is round") {
    const StreetMeshes meshes = buildStreetMeshes(tJunction());
    const MeshData& sidewalks = meshes.underRoads.at(0).mesh;
    // The side road's sidewalk reaches 3.25 + 2.4 = 5.65 m from its center.
    // A round end at the junction would put points 5.65 m south of (0, 0).
    constexpr float kHalf = 5.65F;
    float north = 0.0F;
    for (const Vec3& p : sidewalks.positions) {
        const Vec2 ground{p.x, -p.z};
        north = std::max(north, ground.y);
        if (std::abs(ground.x) < 50.0F && ground.y < -0.5F) {
            CHECK(std::hypot(ground.x, ground.y) != doctest::Approx(kHalf));
        }
    }
    CHECK(north == doctest::Approx(100.0F + kHalf)); // round at the dead end
}

TEST_CASE("curb stripes: red near the junction, blue along the big road, white on the small one") {
    const StreetMeshes meshes = buildStreetMeshes(tJunction());
    const MeshData& curbs = meshes.underRoads.at(1).mesh;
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
        if (color == kRed) {
            ++reds;
            CHECK(station < kRedCurbReach);
        } else if (color == kBlue) {
            ++blues;
            CHECK_FALSE(onSideRoad); // a residential curb stays white away from junctions
            CHECK(station > kRedCurbReach - 0.01F);
        }
    }
    CHECK(reds > 0);
    CHECK(blues > 0);
}

TEST_CASE("painted curb stones are 1 m long, with a 1 m white stone between them") {
    const StreetMeshes meshes = buildStreetMeshes(tJunction());
    const MeshData& curbs = meshes.underRoads.at(1).mesh;
    int stones = 0;
    for (std::size_t i = 0; i < curbs.triangleCount(); ++i) {
        if (curbs.colors.at(i * 3) != kRed || groundCentroid(curbs, i).y < 4.5F) {
            continue; // only the red stones of the side road, which runs north from 0
        }
        float south = 1e9F;
        float north = -1e9F;
        for (std::size_t k = 0; k < 3; ++k) {
            const float y = -curbs.positions.at((i * 3) + k).z;
            south = std::min(south, y);
            north = std::max(north, y);
        }
        // Stone n covers n to n + 1 m. The odd stones are painted.
        const auto stone = static_cast<int>(std::lround(south));
        CHECK(south == doctest::Approx(static_cast<float>(stone)));
        CHECK(north == doctest::Approx(static_cast<float>(stone + 1)));
        CHECK(stone % 2 == 1);
        ++stones;
    }
    CHECK(stones == 2 * 8); // stones 5, 7, ..., 19: two triangles each
}

TEST_CASE("a road split into two ways near a junction still gets red curbs past the split") {
    CityMap map = tJunction();
    splitSideRoad(map, 10.0F);
    REQUIRE(findJunctions(map.graph, map.roads).size() == 1); // the split is not a junction
    const StreetMeshes meshes = buildStreetMeshes(map);
    const MeshData& curbs = meshes.underRoads.at(1).mesh;
    int pastSplit = 0;
    for (std::size_t i = 0; i < curbs.triangleCount(); ++i) {
        const Vec2 c = groundCentroid(curbs, i);
        if (curbs.colors.at(i * 3) == kRed && c.y > 4.5F) {
            CHECK(c.y < kRedCurbReach);
            if (c.y > 10.0F) {
                ++pastSplit; // on the second way, which does not touch the junction
            }
        }
    }
    CHECK(pastSplit > 0);
}

TEST_CASE("a T junction gets a crossing on every arm and a stop on the minor arm") {
    CityMap map = tJunction();
    // A road split in two ways changes nothing: the markings follow the street.
    SUBCASE("one way") {
    }
    SUBCASE("split inside the crossing") {
        splitSideRoad(map, 9.5F);
    }
    SUBCASE("split before the junction's markings") {
        splitSideRoad(map, 5.0F);
    }
    const std::vector<PaintPiece> paint = paintOf(map);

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

TEST_CASE("a one-way minor road gets a stop line only when it drives toward the junction") {
    CityMap map = tJunction();
    map.roads[1].oneway = true;
    map.graph.edges.resize(4);
    SUBCASE("toward the junction: the whole road is one lane") {
        addEdge(map, 3, 1, 1);
        const std::vector<PaintPiece> paint = paintOf(map);
        const std::vector<PaintPiece> stopLines = piecesOf(paint, PaintKind::StopLine);
        REQUIRE(stopLines.size() == 1);
        CHECK(inside(stopLines[0], {-2.95F, 12.0F}, {2.95F, 12.5F}));
        CHECK_FALSE(inside(stopLines[0], {-2.95F, 12.0F}, {0.0F, 12.5F}));
        const std::vector<PaintPiece> letters = piecesOf(paint, PaintKind::StopText);
        REQUIRE(letters.size() == 4);
        for (const PaintPiece& letter : letters) {
            CHECK(inside(letter, {-1.3F, 14.0F}, {1.3F, 16.0F})); // in the middle of the road
        }
    }
    SUBCASE("away from the junction: nobody drives in, so nobody stops") {
        addEdge(map, 1, 3, 1);
        const std::vector<PaintPiece> paint = paintOf(map);
        CHECK(piecesOf(paint, PaintKind::ZebraStripe).size() == 20);
        CHECK(piecesOf(paint, PaintKind::StopLine).empty());
        CHECK(piecesOf(paint, PaintKind::StopText).empty());
    }
}

TEST_CASE("markings that do not fit on a short arm are left out") {
    SUBCASE("a dead end 15 m away: no room for the word") {
        const std::vector<PaintPiece> paint = paintOf(tJunction(15.0F));
        CHECK(piecesOf(paint, PaintKind::ZebraStripe).size() == 20);
        CHECK(piecesOf(paint, PaintKind::StopLine).size() == 1);
        CHECK(piecesOf(paint, PaintKind::StopText).empty());
    }
    SUBCASE("a dead end 10 m away: no room for a crossing") {
        const std::vector<PaintPiece> paint = paintOf(tJunction(10.0F));
        CHECK(piecesOf(paint, PaintKind::ZebraStripe).size() == 14); // east and west only
        CHECK(piecesOf(paint, PaintKind::StopLine).empty());
    }
}

TEST_CASE("two junctions share the arm between them, and their markings never meet") {
    // A second junction 24 m north, where the side road meets a cross road.
    CityMap map = tJunction(24.0F);
    map.roads.push_back(
        makeRoad("residential", {{-50.0F, 24.0F}, {0.0F, 24.0F}, {50.0F, 24.0F}}, 6.5F));
    map.graph.nodes.push_back({-50.0F, 24.0F});
    map.graph.nodes.push_back({50.0F, 24.0F});
    addTwoWay(map, 4, 3, 2);
    addTwoWay(map, 3, 5, 2);
    // The prototype missed the second junction when the arm between them was
    // split into two OSM ways. The walk along the street finds it.
    SUBCASE("one way") {
    }
    SUBCASE("two ways") {
        splitSideRoad(map, 6.0F);
    }
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    REQUIRE(junctions.size() == 2);
    const std::vector<PaintPiece> paint = layoutRoadPaint(map, junctions);
    // Each junction gets 12 m of the arm. The lower crossing ends 11 m up
    // the arm. The stop line would end at 12.5 m, so it is left out.
    CHECK(piecesOf(paint, PaintKind::StopLine).empty());
    CHECK(piecesOf(paint, PaintKind::StopText).empty());
    // Both junctions still get a crossing on the shared arm. The lower one
    // covers 8 to 11 m, and the upper one 14.55 to 17.55 m.
    const std::vector<PaintPiece> stripes = piecesOf(paint, PaintKind::ZebraStripe);
    const auto between = [&](float south, float north) {
        return std::ranges::count_if(stripes, [&](const PaintPiece& p) {
            return inside(p, {-3.25F, south}, {3.25F, north});
        });
    };
    CHECK(between(8.0F, 11.0F) == 6);
    CHECK(between(14.55F, 17.55F) == 6);
    CHECK(between(4.0F, 20.0F) == 12);
}

TEST_CASE("a marking that would land on another junction's marking is left out") {
    const CityMap map = closeJunctions();
    REQUIRE(findJunctions(map.graph, map.roads).size() == 2);
    const std::vector<PaintPiece> paint = paintOf(map);

    // The first junction keeps its west and north crossings, and the second
    // one its east crossing. The 3 m between them is too short for the two
    // crossings that face each other. The second junction's north crossing
    // would overlap the first one's, so it is left out, and so are its stop
    // line and word.
    CHECK(piecesOf(paint, PaintKind::ZebraStripe).size() == 7 + 6 + 7);
    CHECK(piecesOf(paint, PaintKind::StopLine).size() == 1);
    CHECK(piecesOf(paint, PaintKind::StopText).size() == 4);

    std::vector<PaintPiece> marks; // everything but the center line
    std::ranges::copy_if(paint, std::back_inserter(marks),
                         [](const PaintPiece& p) { return p.kind != PaintKind::CenterDash; });
    for (std::size_t i = 0; i < marks.size(); ++i) {
        for (std::size_t k = i + 1; k < marks.size(); ++k) {
            CHECK_FALSE(boxesOverlap(marks[i], marks[k]));
        }
    }
}

TEST_CASE("a closed one-way loop: markings and red curbs follow it across its seam") {
    // A one-way loop around a 60 m square. The way starts and ends at its
    // seam, (0, 0). That is a graph node with 2 arms. The junction is 5 m
    // further on, where a side road leaves south.
    CityMap map;
    map.roads.push_back(makeRoad(
        "residential",
        {{0.0F, 0.0F}, {5.0F, 0.0F}, {60.0F, 0.0F}, {60.0F, 60.0F}, {0.0F, 60.0F}, {0.0F, 0.0F}},
        6.5F, true));
    map.roads.push_back(makeRoad("residential", {{5.0F, 0.0F}, {5.0F, -60.0F}}, 6.5F));
    // Nodes: 0 seam, 1 junction, 2 a corner node, 3 the side road's end.
    map.graph.nodes = {{0.0F, 0.0F}, {5.0F, 0.0F}, {60.0F, 0.0F}, {5.0F, -60.0F}};
    addEdge(map, 0, 1, 0);
    addEdge(map, 1, 2, 0);
    addEdge(map, 2, 0, 0); // up, west along the top, and down to the seam
    addTwoWay(map, 1, 3, 1);
    REQUIRE(findJunctions(map.graph, map.roads).size() == 1);

    // Every arm gets its crossing, 6.45 to 9.45 m from the junction. The
    // west arm reaches the seam after 5 m and goes on north up the loop. A
    // walk that took the short way from the seam to node 2 would turn back
    // east, through the junction itself.
    const std::vector<PaintPiece> stripes = piecesOf(paintOf(map), PaintKind::ZebraStripe);
    const auto count = [&](Vec2 min, Vec2 max) {
        return std::ranges::count_if(stripes,
                                     [&](const PaintPiece& p) { return inside(p, min, max); });
    };
    CHECK(count({-3.25F, 1.45F}, {3.25F, 4.45F}) == 6);   // west arm, past the seam
    CHECK(count({11.45F, -3.25F}, {14.45F, 3.25F}) == 6); // east arm
    CHECK(count({1.75F, -9.45F}, {8.25F, -6.45F}) == 6);  // south arm
    CHECK(stripes.size() == 18);

    // The curb is red within 20 m of the junction. Measured back across the
    // seam, that reaches 15 m up the west side of the loop.
    const StreetMeshes meshes = buildStreetMeshes(map);
    const MeshData& curbs = meshes.underRoads.at(1).mesh;
    int pastSeam = 0;
    for (std::size_t i = 0; i < curbs.triangleCount(); ++i) {
        const Vec2 c = groundCentroid(curbs, i);
        if (curbs.colors.at(i * 3) == kRed && std::abs(c.x) < 4.5F && c.y > 4.0F) {
            CHECK(c.y < 15.0F);
            ++pastSeam;
        }
    }
    CHECK(pastSeam > 0);
}

TEST_CASE("a roundabout ring: every arm gets its crossing, and red carries past the seam") {
    // A one-way ring of 12 points, 25 m around (0, 0), counter-clockwise.
    // Its seam is at point 0. Three entries meet it at points 1, 3 and 5. The
    // ring from point 5 back to the seam has no node, and it is the longer
    // way round. Taking the short way would run back through the entries.
    constexpr float kRadius = 25.0F;
    constexpr float kEntry = 85.0F; // where each entry road starts
    const auto onCircle = [](float radius, int index) {
        const float angle = static_cast<float>(index) * std::numbers::pi_v<float> / 6.0F;
        return Vec2{radius * std::cos(angle), radius * std::sin(angle)};
    };
    CityMap map;
    std::vector<Vec2> ring;
    for (int i = 0; i <= 12; ++i) {
        ring.push_back(onCircle(kRadius, i % 12));
    }
    map.roads.push_back(makeRoad("residential", ring, 6.5F, true));
    // Nodes: 0 seam, 1-3 the junctions at points 1, 3 and 5, 4-6 the entry ends.
    map.graph.nodes = {ring[0], ring[1], ring[3], ring[5]};
    for (const int point : {1, 3, 5}) {
        map.graph.nodes.push_back(onCircle(kEntry, point));
        map.roads.push_back(
            makeRoad("residential", {onCircle(kEntry, point), onCircle(kRadius, point)}, 6.5F));
    }
    addEdge(map, 0, 1, 0);
    addEdge(map, 1, 2, 0);
    addEdge(map, 2, 3, 0);
    addEdge(map, 3, 0, 0);
    for (std::size_t entry = 0; entry < 3; ++entry) {
        addTwoWay(map, 4 + entry, 1 + entry, 1 + entry);
    }
    REQUIRE(findJunctions(map.graph, map.roads).size() == 3);

    // 3 junctions with 3 arms each: 9 crossings of 6 stripes, none left out.
    // Before the fix, the arm from point 5 toward the seam ran back toward
    // point 3. Its crossing landed on the other one, and was left out.
    CHECK(piecesOf(paintOf(map), PaintKind::ZebraStripe).size() == 9 * 6);

    // The junction at point 1 is 13 m past the seam. So the ring is red for
    // the last 7 m before the seam too, below the x axis.
    const StreetMeshes meshes = buildStreetMeshes(map);
    const MeshData& curbs = meshes.underRoads.at(1).mesh;
    int beforeSeam = 0;
    for (std::size_t i = 0; i < curbs.triangleCount(); ++i) {
        const Vec2 c = groundCentroid(curbs, i);
        const Vec2 seam = ring[0];
        if (curbs.colors.at(i * 3) == kRed && c.y < -0.5F &&
            std::hypot(c.x - seam.x, c.y - seam.y) < 8.0F) {
            ++beforeSeam;
        }
    }
    CHECK(beforeSeam > 0);
}

TEST_CASE("layoutCrossings gives each painted zebra, in the middle of its stripes") {
    CityMap map = tJunction();
    std::size_t northRoad = 1; // the road under the north crossing, 8 to 11 m up
    SUBCASE("a T junction") {
    }
    SUBCASE("a side street split before its crossing") {
        splitSideRoad(map, 5.0F);
        northRoad = 2; // the second way, from 5 m on
    }
    SUBCASE("a side street split past its crossing") {
        splitSideRoad(map, 12.0F);
    }
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    const std::vector<ZebraCrossing> zebras = layoutCrossings(map, junctions);
    const std::vector<PaintPiece> stripes =
        piecesOf(layoutRoadPaint(map, junctions), PaintKind::ZebraStripe);
    REQUIRE(zebras.size() == 3);

    // Each stripe's middle lies inside exactly one zebra's rectangle: up to
    // halfLength across the road, and half the zebra's length along it.
    std::size_t matched = 0;
    for (const ZebraCrossing& zebra : zebras) {
        CAPTURE(zebra.center.x);
        CAPTURE(zebra.center.y);
        CHECK(zebra.node == 1);
        CHECK(std::hypot(zebra.across.x, zebra.across.y) == doctest::Approx(1.0F));
        Vec2 sum;
        std::size_t count = 0;
        for (const PaintPiece& stripe : stripes) {
            const Vec2 c = centerOf(stripe);
            const Vec2 offset{c.x - zebra.center.x, c.y - zebra.center.y};
            const float across = (offset.x * zebra.across.x) + (offset.y * zebra.across.y);
            const float along = (offset.x * zebra.across.y) - (offset.y * zebra.across.x);
            if (std::abs(across) <= zebra.halfLength && std::abs(along) <= kCrossingLength / 2.0F) {
                sum = {sum.x + c.x, sum.y + c.y};
                ++count;
            }
        }
        // The stripes are spread evenly, so their middle is the zebra's center.
        REQUIRE(count > 0);
        const auto n = static_cast<float>(count);
        CHECK(std::abs((sum.x / n) - zebra.center.x) <= 0.01F);
        CHECK(std::abs((sum.y / n) - zebra.center.y) <= 0.01F);
        matched += count;

        if (std::abs(zebra.center.x) < 0.01F) { // the north crossing
            CHECK(zebra.road == northRoad);
            CHECK(zebra.halfLength == doctest::Approx(3.25F));
            CHECK(zebra.center.y == doctest::Approx(9.5F));
        } else { // west or east: the 8 m tertiary road
            CHECK(zebra.road == 0);
            CHECK(zebra.halfLength == doctest::Approx(4.0F));
            CHECK(std::abs(zebra.center.x) == doctest::Approx(9.5F));
        }
    }
    CHECK(matched == stripes.size());
}

TEST_CASE("layoutCrossings leaves out a crossing that the paint leaves out") {
    // closeJunctions paints 3 crossings: the first junction's west and north
    // ones, and the second junction's east one.
    const CityMap map = closeJunctions();
    const std::vector<ZebraCrossing> zebras =
        layoutCrossings(map, findJunctions(map.graph, map.roads));
    REQUIRE(zebras.size() == 3);
    CHECK(zebras[0].node == 1);
    CHECK(zebras[0].center.x < 0.0F); // west
    CHECK(zebras[1].node == 1);
    CHECK(zebras[1].center.y > 0.0F); // north
    CHECK(zebras[2].node == 4);
    CHECK(zebras[2].center.x > 3.0F); // east
}

TEST_CASE("edgeCenterLines gives the road points of each asked edge") {
    // The main road of tJunction has 3 points, and a graph node on each.
    // The side street is split into two ways 40 m north of the junction.
    CityMap map = tJunction();
    splitSideRoad(map, 40.0F);
    // Find the edges by their nodes, so the test does not count on edge order.
    const auto edgeOf = [&](std::size_t from, std::size_t to) {
        const auto found = std::ranges::find_if(map.graph.edges, [&](const RoadEdge& edge) {
            return edge.from == from && edge.to == to;
        });
        REQUIRE(found != map.graph.edges.end());
        return static_cast<std::size_t>(found - map.graph.edges.begin());
    };
    const std::size_t split = map.graph.nodes.size() - 1;
    const std::vector<std::size_t> asked{edgeOf(0, 1), edgeOf(1, 0), edgeOf(1, split),
                                         edgeOf(split, 3), map.graph.edges.size()};
    const std::vector<std::vector<Vec2>> lines = edgeCenterLines(map, asked);
    REQUIRE(lines.size() == asked.size());

    // West end to the junction, then back: the same points, reversed.
    REQUIRE(lines[0].size() == 2);
    CHECK(lines[0][0].x == doctest::Approx(-100.0F));
    CHECK(lines[0][1].x == doctest::Approx(0.0F));
    REQUIRE(lines[1].size() == 2);
    CHECK(lines[1][0].x == doctest::Approx(0.0F));
    CHECK(lines[1][1].x == doctest::Approx(-100.0F));
    // The two ways of the split side street each give their own stretch.
    REQUIRE(lines[2].size() == 2);
    CHECK(lines[2][1].y == doctest::Approx(40.0F));
    REQUIRE(lines[3].size() == 2);
    CHECK(lines[3][0].y == doctest::Approx(40.0F));
    CHECK(lines[3][1].y == doctest::Approx(100.0F));
    // An index past the last edge gives an empty line.
    CHECK(lines[4].empty());
}

TEST_CASE("the paint stays the same as the saved paint") {
    // Each piece in order: the same kind, alpha and points as the saved file.
    const auto check = [](const CityMap& map, std::string_view file) {
        const std::optional<std::string> text = readTextFile(dataFile(file));
        REQUIRE(text);
        const std::vector<PaintPiece> saved = parsePaint(*text);
        CHECK_FALSE(saved.empty());
        const std::vector<PaintPiece> paint = paintOf(map);
        REQUIRE(paint.size() == saved.size());
        for (std::size_t i = 0; i < paint.size(); ++i) {
            CAPTURE(i);
            CHECK(samePiece(paint[i], saved[i]));
        }
    };
    SUBCASE("the sample town") {
        check(sampleTown(), "sample_map_paint.txt");
    }
    SUBCASE("two junctions built in code") {
        check(closeJunctions(), "close_junctions_paint.txt");
    }
}

// Saves the paint files that the test above reads. It is skipped by default.
TEST_CASE("save the paint files" * doctest::skip()) {
    const auto save = [](const CityMap& map, std::string_view file) {
        // Binary mode writes '\n' as it is, so the file has the same bytes
        // on every system.
        std::ofstream out(dataFile(file), std::ios::binary);
        REQUIRE(out);
        out << paintText(paintOf(map));
    };
    save(sampleTown(), "sample_map_paint.txt");
    save(closeJunctions(), "close_junctions_paint.txt");
}
