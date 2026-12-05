#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/street_index.hpp"
#include "core/math.hpp"
#include "core/traffic/lanes.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr Vec2 kHalfSize{2.2F, 0.9F}; // a life-size car: 4.4 m long, 1.8 m wide

// A two-way 6.5 m road with no parking keeps each lane in the middle of its
// half: 6.5 / 4 = 1.625 m from the center line.
constexpr float kHalfLane = 1.625F;

Road makeRoad(std::string kind, std::vector<Vec2> points, float width, bool oneway = false) {
    Road road;
    road.kind = std::move(kind);
    road.drivable = true;
    road.width = width;
    road.oneway = oneway;
    road.points = std::move(points);
    return road;
}

float lengthAlong(std::span<const Vec2> line) {
    float total = 0.0F;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        total += lengthOf(sub(line[i + 1], line[i]));
    }
    return total;
}

// A map with one road. Its two ends are graph nodes 0 and 1. A two-way road
// gets an edge each way, a one-way road one edge along its points.
CityMap oneRoad(const std::string& kind, std::vector<Vec2> points, float width,
                bool oneway = false) {
    CityMap map;
    map.graph.nodes = {points.front(), points.back()};
    const float length = lengthAlong(points);
    map.roads.push_back(makeRoad(kind, std::move(points), width, oneway));
    map.graph.edges.push_back({0, 1, length, 0});
    if (!oneway) {
        map.graph.edges.push_back({1, 0, length, 0});
    }
    return map;
}

// A straight road, 200 m long, whose points run east.
const std::vector<Vec2> kEastward{{-100.0F, 0.0F}, {100.0F, 0.0F}};

float distanceToLine(std::span<const Vec2> line, Vec2 p) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        best = std::min(best, distanceToSegment(p, line[i], line[i + 1]));
    }
    return best;
}

// The point of the line nearest to p.
Vec2 nearestOnLine(std::span<const Vec2> line, Vec2 p) {
    Vec2 best = line.front();
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const Vec2 along = sub(line[i + 1], line[i]);
        const float t = std::clamp(dot(sub(p, line[i]), along) / dot(along, along), 0.0F, 1.0F);
        const Vec2 candidate = add(line[i], scaled(along, t));
        if (lengthOf(sub(p, candidate)) < lengthOf(sub(p, best))) {
            best = candidate;
        }
    }
    return best;
}

// + when b points to the left of a.
float cross(Vec2 a, Vec2 b) {
    return (a.x * b.y) - (a.y * b.x);
}

// Checks every lane point against the expected points, within 1 cm.
void checkPoints(const Lane& lane, const std::vector<Vec2>& expected) {
    REQUIRE(lane.points.size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        CAPTURE(i);
        CHECK(std::abs(lane.points[i].x - expected[i].x) <= 0.01F);
        CHECK(std::abs(lane.points[i].y - expected[i].y) <= 0.01F);
    }
}

// Israel drives on the right. So the road's center line must be on the
// lane's left, `offset` meters away. Each lane segment's middle is checked.
void checkKeepsRight(const Lane& lane, std::span<const Vec2> center, float offset) {
    REQUIRE(lane.points.size() >= 2);
    for (std::size_t i = 0; i + 1 < lane.points.size(); ++i) {
        CAPTURE(i);
        const Vec2 middle = lerp(lane.points[i], lane.points[i + 1], 0.5F);
        const Vec2 nearest = nearestOnLine(center, middle);
        CHECK(cross(sub(lane.points[i + 1], lane.points[i]), sub(nearest, middle)) > 0.0F);
        CHECK(std::abs(lengthOf(sub(nearest, middle)) - offset) <= 0.01F);
    }
}

bool near(Vec2 a, Vec2 b, float distance) {
    return lengthOf(sub(a, b)) <= distance;
}

} // namespace

TEST_CASE("speed limits and AI access follow the road kind") {
    struct Row {
        const char* kind;
        float limit;
        bool ai;
    };
    const std::vector<Row> rows{
        {"primary", 13.9F, true},
        {"secondary", 13.9F, true},
        {"tertiary", 12.5F, true},
        {"primary_link", 11.1F, true},
        {"secondary_link", 11.1F, true},
        {"tertiary_link", 11.1F, true},
        {"motorway_link", 11.1F, true},
        {"trunk_link", 11.1F, true},
        {"residential", 9.7F, true},
        {"unclassified", 9.7F, true},
        {"road", 9.7F, true},
        {"motorway", 9.7F, true},
        {"trunk", 9.7F, true},
        {"track", 9.7F, false},
        {"service", 5.6F, false},
        {"living_street", 4.2F, false},
    };
    for (const Row& row : rows) {
        CAPTURE(row.kind);
        CHECK(laneSpeedLimit(row.kind) == doctest::Approx(row.limit));
        CHECK(aiMayDrive(row.kind) == row.ai);
    }
    // A lane takes both from its road.
    const std::vector<Lane> service =
        buildLanes(oneRoad("service", kEastward, 4.0F), {}, kHalfSize);
    REQUIRE(service.size() == 2);
    CHECK(service[0].speedLimit == doctest::Approx(5.6F));
    CHECK_FALSE(service[0].aiAllowed);
    const std::vector<Lane> tertiary =
        buildLanes(oneRoad("tertiary", kEastward, 8.0F), {}, kHalfSize);
    REQUIRE(tertiary.size() == 2);
    CHECK(tertiary[1].speedLimit == doctest::Approx(12.5F));
    CHECK(tertiary[1].aiAllowed);
}

TEST_CASE("the worked example: a two-way 6.5 m road with its right side parked") {
    const CityMap map = oneRoad("residential", kEastward, 6.5F);
    // The points run east, so the right side is the south side.
    const std::vector<ParkedCar> parked{
        {.center = {0.0F, -2.2F}, .heading = 0.0F, .look = 0, .road = 0, .side = -1.0F}};
    const std::vector<Lane> lanes = buildLanes(map, parked, kHalfSize);
    REQUIRE(lanes.size() == 2);
    // The parked side gives up 1.8 + 0.2 = 2 m. The open part runs from -1.25
    // to +3.25, and its middle is +1. The forward lane is the middle of the
    // right half, the backward lane the middle of the left half.
    CHECK(lanes[0].edge == 0);
    checkPoints(lanes[0], {{-100.0F, -0.125F}, {100.0F, -0.125F}});
    CHECK(lanes[1].edge == 1);
    checkPoints(lanes[1], {{100.0F, 2.125F}, {-100.0F, 2.125F}});
}

TEST_CASE("a parked car only narrows its own side of its own road") {
    const CityMap map = oneRoad("residential", kEastward, 6.5F);
    const std::vector<ParkedCar> parked{
        // No road placed this car, like the test scene's cars.
        {.center = {0.0F, -2.2F}, .heading = 0.0F, .look = 0},
        // A car on a road this map does not have.
        {.center = {0.0F, 2.2F}, .heading = 0.0F, .look = 0, .road = 7, .side = 1.0F},
    };
    const std::vector<Lane> lanes = buildLanes(map, parked, kHalfSize);
    REQUIRE(lanes.size() == 2);
    checkPoints(lanes[0], {{-100.0F, -kHalfLane}, {100.0F, -kHalfLane}});
    checkPoints(lanes[1], {{100.0F, kHalfLane}, {-100.0F, kHalfLane}});
}

TEST_CASE("a one-way road gets one lane in the middle of its open part") {
    SUBCASE("eastward, no parking: on the center line") {
        const std::vector<Lane> lanes =
            buildLanes(oneRoad("residential", kEastward, 6.5F, true), {}, kHalfSize);
        REQUIRE(lanes.size() == 1);
        checkPoints(lanes[0], {{-100.0F, 0.0F}, {100.0F, 0.0F}});
    }
    SUBCASE("westward, no parking: on the center line, driving west") {
        const std::vector<Lane> lanes = buildLanes(
            oneRoad("residential", {{100.0F, 0.0F}, {-100.0F, 0.0F}}, 6.5F, true), {}, kHalfSize);
        REQUIRE(lanes.size() == 1);
        checkPoints(lanes[0], {{100.0F, 0.0F}, {-100.0F, 0.0F}});
    }
    SUBCASE("eastward, left side parked: the open part runs from -3.25 to +1.25") {
        const std::vector<ParkedCar> parked{
            {.center = {0.0F, 2.2F}, .heading = 0.0F, .look = 0, .road = 0, .side = 1.0F}};
        const std::vector<Lane> lanes =
            buildLanes(oneRoad("residential", kEastward, 6.5F, true), parked, kHalfSize);
        REQUIRE(lanes.size() == 1);
        checkPoints(lanes[0], {{-100.0F, -1.0F}, {100.0F, -1.0F}});
    }
}

TEST_CASE("a two-way 6.5 m road with no parking has lanes at -1.625 and +1.625") {
    const std::vector<Lane> lanes =
        buildLanes(oneRoad("residential", kEastward, 6.5F), {}, kHalfSize);
    REQUIRE(lanes.size() == 2);
    // Each lane runs from its edge's `from` node to its `to` node.
    checkPoints(lanes[0], {{-100.0F, -1.625F}, {100.0F, -1.625F}});
    checkPoints(lanes[1], {{100.0F, 1.625F}, {-100.0F, 1.625F}});
}

TEST_CASE("a closed two-way road split into two edges each way keeps each lane on its right") {
    SUBCASE("a square, cut at opposite corners: both halves are 80 m long") {
        // The edges come in the map pipeline's order: along each half, the
        // forward edge, then the backward one. Both halves have the same
        // length, so the length alone cannot tell them apart.
        const std::vector<Vec2> loop{
            {0.0F, 0.0F}, {40.0F, 0.0F}, {40.0F, 40.0F}, {0.0F, 40.0F}, {0.0F, 0.0F}};
        CityMap map;
        map.roads.push_back(makeRoad("residential", loop, 6.5F));
        map.graph.nodes = {{0.0F, 0.0F}, {40.0F, 40.0F}};
        map.graph.edges = {{0, 1, 80.0F, 0}, {1, 0, 80.0F, 0}, {1, 0, 80.0F, 0}, {0, 1, 80.0F, 0}};
        const std::vector<Lane> lanes = buildLanes(map, {}, kHalfSize);
        REQUIRE(lanes.size() == 4);
        for (std::size_t i = 0; i < lanes.size(); ++i) {
            CAPTURE(i);
            const RoadEdge& edge = map.graph.edges[i];
            REQUIRE(lanes[i].points.size() == 3);
            checkKeepsRight(lanes[i], loop, kHalfLane);
            CHECK(near(lanes[i].points.front(), map.graph.nodes[edge.from], 1.7F));
            CHECK(near(lanes[i].points.back(), map.graph.nodes[edge.to], 1.7F));
        }
        // The first two lanes use the half through (40, 0), the last two the
        // half through (0, 40). A corner's lane point is 1.625 * sqrt(2) away.
        CHECK(near(lanes[0].points[1], {40.0F, 0.0F}, 2.4F));
        CHECK(near(lanes[1].points[1], {40.0F, 0.0F}, 2.4F));
        CHECK(near(lanes[2].points[1], {0.0F, 40.0F}, 2.4F));
        CHECK(near(lanes[3].points[1], {0.0F, 40.0F}, 2.4F));
    }
    SUBCASE("a rectangle with a 60 m half and a 100 m half: the length picks the half") {
        const std::vector<Vec2> loop{
            {0.0F, 0.0F}, {60.0F, 0.0F}, {60.0F, 20.0F}, {0.0F, 20.0F}, {0.0F, 0.0F}};
        CityMap map;
        map.roads.push_back(makeRoad("residential", loop, 6.5F));
        map.graph.nodes = {{0.0F, 0.0F}, {60.0F, 0.0F}};
        // The long half's edges come first, so the order cannot pick the half.
        map.graph.edges = {
            {0, 1, 100.0F, 0}, {1, 0, 100.0F, 0}, {0, 1, 60.0F, 0}, {1, 0, 60.0F, 0}};
        const std::vector<Lane> lanes = buildLanes(map, {}, kHalfSize);
        REQUIRE(lanes.size() == 4);
        for (const Lane& lane : lanes) {
            checkKeepsRight(lane, loop, kHalfLane);
        }
        // The long half has 4 points: it runs around three sides.
        CHECK(lanes[0].points.size() == 4);
        CHECK(lanes[1].points.size() == 4);
        CHECK(lanes[2].points.size() == 2);
        CHECK(lanes[3].points.size() == 2);
        CHECK(near(lanes[0].points.front(), {0.0F, 0.0F}, 1.7F));
        CHECK(near(lanes[0].points.back(), {60.0F, 0.0F}, 1.7F));
        CHECK(near(lanes[1].points.front(), {60.0F, 0.0F}, 1.7F));
        CHECK(near(lanes[1].points.back(), {0.0F, 0.0F}, 1.7F));
    }
}

TEST_CASE("on a bend, each lane point away from a miter cap is its offset from the center line") {
    // West to east, then a left turn of 90 degrees along a 30 m arc, north,
    // and a hairpin back south. Each arc point turns 10 degrees.
    std::vector<Vec2> center{{-50.0F, 0.0F}};
    constexpr float kRadius = 30.0F;
    for (int degrees = 0; degrees <= 90; degrees += 10) {
        const float a = static_cast<float>(degrees) * 3.14159265F / 180.0F;
        center.push_back({kRadius * std::sin(a), kRadius - (kRadius * std::cos(a))});
    }
    center.push_back({30.0F, 80.0F});
    center.push_back({24.0F, 40.0F}); // the hairpin turns about 171 degrees
    const CityMap map = oneRoad("residential", center, 6.5F);
    const std::vector<Lane> lanes = buildLanes(map, {}, kHalfSize);
    REQUIRE(lanes.size() == 2);

    const std::size_t count = center.size();
    std::size_t capped = 0;
    for (std::size_t l = 0; l < lanes.size(); ++l) {
        REQUIRE(lanes[l].points.size() == count);
        for (std::size_t i = 0; i < count; ++i) {
            CAPTURE(l);
            CAPTURE(i);
            // The backward lane runs against the points.
            const std::size_t c = l == 0 ? i : count - 1 - i;
            const Vec2 p = lanes[l].points[i];
            REQUIRE(isFinite(p));
            if (c > 0 && c + 1 < count) {
                // The cosine of half the turn. The miter reaches the offset
                // divided by it. Below 1/2, the cap holds the point back.
                const Vec2 in = unit(sub(center[c], center[c - 1]));
                const Vec2 out = unit(sub(center[c + 1], center[c]));
                const float cosHalfTurn = std::sqrt((1.0F + dot(in, out)) / 2.0F);
                if (cosHalfTurn * kMaxMiterRatio < 1.0F) {
                    ++capped;
                    CHECK(lengthOf(sub(p, center[c])) <= (kMaxMiterRatio * kHalfLane) + 0.001F);
                    continue;
                }
            }
            CHECK(std::abs(distanceToLine(center, p) - kHalfLane) <= 0.05F);
        }
    }
    CHECK(capped == 2); // the hairpin, once in each lane
}

TEST_CASE("a road that turns straight back on itself still gives finite lane points") {
    const CityMap map = oneRoad("residential", {{0.0F, 0.0F}, {50.0F, 0.0F}, {10.0F, 0.0F}}, 6.5F);
    const std::vector<Lane> lanes = buildLanes(map, {}, kHalfSize);
    REQUIRE(lanes.size() == 2);
    for (const Lane& lane : lanes) {
        REQUIRE(lane.points.size() == 3);
        CHECK(std::ranges::all_of(lane.points, [](Vec2 p) { return isFinite(p); }));
        CHECK(near(lane.points[1], {50.0F, 0.0F}, (kMaxMiterRatio * kHalfLane) + 0.001F));
    }
}

TEST_CASE("buildLanes gives one lane per edge, in edge order, and the same lanes every time") {
    const MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    REQUIRE_FALSE(map.graph.edges.empty());
    const std::vector<Lane> lanes = buildLanes(map, {}, kHalfSize);
    REQUIRE(lanes.size() == map.graph.edges.size());
    for (std::size_t i = 0; i < lanes.size(); ++i) {
        CAPTURE(i);
        const RoadEdge& edge = map.graph.edges[i];
        const float halfWidth = map.roads[edge.road].width / 2.0F;
        CHECK(lanes[i].edge == i);
        REQUIRE(lanes[i].points.size() >= 2);
        CHECK(std::ranges::all_of(lanes[i].points, [](Vec2 p) { return isFinite(p); }));
        // A lane starts at its `from` node and ends at its `to` node, moved
        // sideways onto its own side of the road.
        CHECK(near(lanes[i].points.front(), map.graph.nodes[edge.from], halfWidth));
        CHECK(near(lanes[i].points.back(), map.graph.nodes[edge.to], halfWidth));
    }

    const std::vector<Lane> again = buildLanes(map, {}, kHalfSize);
    REQUIRE(again.size() == lanes.size());
    for (std::size_t i = 0; i < lanes.size(); ++i) {
        CHECK(again[i].edge == lanes[i].edge);
        CHECK(again[i].speedLimit == lanes[i].speedLimit);
        CHECK(again[i].aiAllowed == lanes[i].aiAllowed);
        REQUIRE(again[i].points.size() == lanes[i].points.size());
        for (std::size_t k = 0; k < lanes[i].points.size(); ++k) {
            CHECK(again[i].points[k].x == lanes[i].points[k].x);
            CHECK(again[i].points[k].y == lanes[i].points[k].y);
        }
    }
}

TEST_CASE("an edge with a bad index still gets its lane, with no points") {
    CityMap map = oneRoad("residential", kEastward, 6.5F);
    map.graph.edges.push_back({0, 1, 200.0F, 5}); // there is no road 5
    const std::vector<Lane> lanes = buildLanes(map, {}, kHalfSize);
    REQUIRE(lanes.size() == 3);
    CHECK(lanes[2].edge == 2);
    CHECK(lanes[2].points.empty());
    CHECK_FALSE(lanes[2].aiAllowed);
    CHECK(lanes[0].points.size() == 2);
}

// A timing check for the real city. It is skipped by default, because it
// reads a big file and its time depends on the machine. Run it with:
//   haganav_tests --no-skip --test-case="*lanes*whole city*"
TEST_CASE("time building the lanes for the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed);
    const auto start = std::chrono::steady_clock::now();
    const std::vector<Lane> lanes = buildLanes(map, parked, kCarHalfSize);
    const auto built = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(built - start).count();
    const auto aiLanes =
        std::ranges::count_if(lanes, [](const Lane& lane) { return lane.aiAllowed; });
    MESSAGE(lanes.size() << " lanes (" << aiLanes << " open to AI cars) built in " << ms << " ms");
    CHECK(lanes.size() == map.graph.edges.size());
    for (const Lane& lane : lanes) {
        CAPTURE(lane.edge);
        CHECK(lane.points.size() >= 2);
        CHECK(std::ranges::all_of(lane.points, [](Vec2 p) { return isFinite(p); }));
    }
}
