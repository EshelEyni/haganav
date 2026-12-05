#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kRadiansPerDegree = std::numbers::pi_v<float> / 180.0F;

// The city test counts the turns sharper than this, for the record.
constexpr float kNearUTurnDegrees = 120.0F;

// A two-way 6.5 m street. Each lane runs 6.5 / 4 = 1.625 m right of the
// center line. A junction of such streets has a setback of
// 6.5 / 2 + 1.5 = 4.75 m, raised to kMinJunctionSetback (6.5 m).
constexpr float kStreetWidth = 6.5F;
constexpr float kHalfLane = 1.625F;
constexpr float kStreetSetback = kMinJunctionSetback;

// The index of the graph node at p, if there is one.
std::optional<std::size_t> findNode(const CityMap& map, Vec2 p) {
    for (std::size_t i = 0; i < map.graph.nodes.size(); ++i) {
        if (map.graph.nodes[i].x == p.x && map.graph.nodes[i].y == p.y) {
            return i;
        }
    }
    return std::nullopt;
}

// The index of the graph node at p. A new node if there is none yet.
std::size_t nodeAt(CityMap& map, Vec2 p) {
    if (const std::optional<std::size_t> found = findNode(map, p)) {
        return *found;
    }
    map.graph.nodes.push_back(p);
    return map.graph.nodes.size() - 1;
}

// The index of the graph node at p, which must be there.
std::size_t nodeIndex(const CityMap& map, Vec2 p) {
    const std::optional<std::size_t> found = findNode(map, p);
    REQUIRE(found.has_value());
    return found.value_or(0);
}

// Adds a road. Its first and last points are graph nodes. A two-way road
// gets an edge each way, a one-way road one edge along its points.
void addRoad(CityMap& map, std::vector<Vec2> points, float width = kStreetWidth,
             const std::string& kind = "residential", bool oneway = false) {
    const std::size_t from = nodeAt(map, points.front());
    const std::size_t to = nodeAt(map, points.back());
    float length = 0.0F;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += lengthOf(sub(points[i], points[i - 1]));
    }
    Road road;
    road.kind = kind;
    road.drivable = true;
    road.width = width;
    road.oneway = oneway;
    road.points = std::move(points);
    const std::size_t index = map.roads.size();
    map.roads.push_back(std::move(road));
    map.graph.edges.push_back({from, to, length, index});
    if (!oneway) {
        map.graph.edges.push_back({to, from, length, index});
    }
}

// The first edge from the node at `from` to the node at `to`.
std::size_t edgeBetween(const CityMap& map, Vec2 from, Vec2 to) {
    for (std::size_t e = 0; e < map.graph.edges.size(); ++e) {
        const RoadEdge& edge = map.graph.edges[e];
        const Vec2 a = map.graph.nodes[edge.from];
        const Vec2 b = map.graph.nodes[edge.to];
        if (a.x == from.x && a.y == from.y && b.x == to.x && b.y == to.y) {
            return e;
        }
    }
    FAIL("no such edge");
    return 0;
}

Routes routesFor(const CityMap& map) {
    return {map, buildLanes(map, {}, kCarHalfSize)};
}

// A plus junction at (0, 0). Its four arms run 100 m north, east, south and
// west. A square ring road joins the arms' far ends, round the corners at
// (+-100, +-100). So every road leads on, and no street is a dead end.
const Vec2 kCenter{0.0F, 0.0F};
const Vec2 kNorth{0.0F, 100.0F};
const Vec2 kEast{100.0F, 0.0F};
const Vec2 kSouth{0.0F, -100.0F};
const Vec2 kWest{-100.0F, 0.0F};

CityMap plusInARing() {
    CityMap map;
    for (const Vec2 end : {kNorth, kEast, kSouth, kWest}) {
        addRoad(map, {kCenter, end});
    }
    addRoad(map, {kNorth, {100.0F, 100.0F}, kEast});
    addRoad(map, {kEast, {100.0F, -100.0F}, kSouth});
    addRoad(map, {kSouth, {-100.0F, -100.0F}, kWest});
    addRoad(map, {kWest, {-100.0F, 100.0F}, kNorth});
    return map;
}

bool near(Vec2 a, Vec2 b, float distance) {
    return lengthOf(sub(a, b)) <= distance;
}

// The checks every lane path and turn path must pass.
void checkPath(std::span<const PathPoint> path, float limit) {
    REQUIRE_FALSE(path.empty());
    for (std::size_t i = 0; i < path.size(); ++i) {
        CAPTURE(i);
        CHECK(isFinite(path[i].point));
        CHECK(std::isfinite(path[i].maxSpeed));
        CHECK(path[i].maxSpeed >= std::min(limit, kMinCornerSpeed));
        CHECK(path[i].maxSpeed <= limit);
        if (i > 0) {
            CHECK(lengthOf(sub(path[i].point, path[i - 1].point)) <= 1.05F);
        }
    }
}

float slowest(std::span<const PathPoint> path) {
    return std::ranges::min(path, {}, &PathPoint::maxSpeed).maxSpeed;
}

} // namespace

TEST_CASE("a junction's setback comes from its widest arm, kept between 6.5 and 12 m") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    CHECK(routes.setback(0) == doctest::Approx(kStreetSetback)); // the plus junction: 4 arms
    CHECK(routes.setback(1) == doctest::Approx(kStreetSetback)); // the north end: 3 arms

    // A T junction with one 12 m wide arm: 12 / 2 + 1.5 = 7.5 m.
    CityMap mainRoad;
    addRoad(mainRoad, {kCenter, kNorth}, 12.0F, "primary");
    addRoad(mainRoad, {kCenter, kEast});
    addRoad(mainRoad, {kCenter, kWest});
    CHECK(routesFor(mainRoad).setback(0) == doctest::Approx(7.5F));

    // A T junction of 3 m wide roads: 3 / 2 + 1.5 = 3 m, raised to 6.5 m.
    CityMap narrow;
    addRoad(narrow, {kCenter, kNorth}, 3.0F);
    addRoad(narrow, {kCenter, kEast}, 3.0F);
    addRoad(narrow, {kCenter, kWest}, 3.0F);
    CHECK(routesFor(narrow).setback(0) == doctest::Approx(kMinJunctionSetback));

    // One 30 m wide arm: 30 / 2 + 1.5 = 16.5 m, cut to 12 m.
    CityMap wide;
    addRoad(wide, {kCenter, kNorth}, 30.0F, "primary");
    addRoad(wide, {kCenter, kEast});
    addRoad(wide, {kCenter, kWest});
    CHECK(routesFor(wide).setback(0) == doctest::Approx(kMaxJunctionSetback));
}

TEST_CASE("a gentle bend has a 3 m setback, a sharp bend the junction setback, a dead end none") {
    // A road from the west to the center, and a second road on from there.
    // The second road turns `degrees` from the first: + is left, - is right.
    // Node 0 is the west end, node 1 the center, node 2 the far end.
    const auto bend = [](float degrees, bool oneway) {
        CityMap map;
        const float angle = degrees * kRadiansPerDegree;
        const Vec2 farEnd{100.0F * std::cos(angle), 100.0F * std::sin(angle)};
        addRoad(map, {kWest, kCenter}, kStreetWidth, "residential", oneway);
        addRoad(map, {kCenter, farEnd}, kStreetWidth, "residential", oneway);
        return map;
    };
    // A one-way road makes one arm, just like a two-way road. So the center
    // has 2 arms either way. kSharpTurnDegrees is 30 degrees.
    for (const bool oneway : {false, true}) {
        CAPTURE(oneway);
        for (const float gentle : {0.0F, 20.0F, -25.0F}) {
            CAPTURE(gentle);
            CHECK(routesFor(bend(gentle, oneway)).setback(1) == doctest::Approx(kTwoArmSetback));
        }
        // The junction setback of two 6.5 m streets.
        for (const float sharp : {35.0F, -60.0F, 90.0F}) {
            CAPTURE(sharp);
            CHECK(routesFor(bend(sharp, oneway)).setback(1) == doctest::Approx(kStreetSetback));
        }
    }
    const Routes routes = routesFor(bend(90.0F, false));
    CHECK(routes.setback(0) == 0.0F);
    CHECK(routes.setback(2) == 0.0F);
}

TEST_CASE("a lane path stops a setback short of each node, on the right of the road") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    const std::vector<PathPoint> path = lanePath(routes, edgeBetween(map, kSouth, kCenter));
    checkPath(path, kSpeedLimitStreet);
    // The lane runs north, so its right side is east (+x).
    CHECK(near(path.front().point, {kHalfLane, -100.0F + kStreetSetback}, 0.01F));
    CHECK(near(path.back().point, {kHalfLane, -kStreetSetback}, 0.01F));
    // A straight lane keeps its speed limit all the way.
    for (const PathPoint& p : path) {
        CHECK(p.maxSpeed == doctest::Approx(kSpeedLimitStreet));
    }
}

TEST_CASE("a lane path slows down at a sharp corner of its road") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    // North end, round the corner at (100, 100), to the east end.
    const std::vector<PathPoint> path = lanePath(routes, edgeBetween(map, kNorth, kEast));
    checkPath(path, kSpeedLimitStreet);
    CHECK(slowest(path) == doctest::Approx(kMinCornerSpeed));
    CHECK(path.front().maxSpeed == doctest::Approx(kSpeedLimitStreet));
    CHECK(path.back().maxSpeed == doctest::Approx(kSpeedLimitStreet));
}

TEST_CASE("a lane shorter than its setbacks plus 1 m keeps only its middle point") {
    // Two T junctions 8 m apart. Their setbacks add up to 13 m.
    CityMap map;
    const Vec2 left{0.0F, 0.0F};
    const Vec2 right{8.0F, 0.0F};
    addRoad(map, {left, right});
    addRoad(map, {left, {0.0F, 50.0F}});
    addRoad(map, {left, {0.0F, -50.0F}});
    addRoad(map, {right, {8.0F, 50.0F}});
    addRoad(map, {right, {8.0F, -50.0F}});
    const Routes routes = routesFor(map);
    const std::size_t edge = edgeBetween(map, left, right);
    const std::vector<PathPoint> path = lanePath(routes, edge);
    REQUIRE(path.size() == 1);
    CHECK(near(path.front().point, {4.0F, -kHalfLane}, 0.01F));
    REQUIRE(routes.trim(edge).has_value());
    CHECK(routes.trim(edge)->start == doctest::Approx(4.0F));
    CHECK(routes.trim(edge)->end == doctest::Approx(4.0F));

    // The turns on either side still meet it.
    const std::size_t in = edgeBetween(map, {0.0F, -50.0F}, left);
    const std::size_t out = edgeBetween(map, right, {8.0F, 50.0F});
    CHECK(near(turnPath(routes, in, edge).back().point, path.front().point, 0.001F));
    CHECK(near(turnPath(routes, edge, out).front().point, path.front().point, 0.001F));
}

TEST_CASE("each of the 12 turns at a plus junction joins its two lane paths") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    const std::size_t center = nodeIndex(map, kCenter);
    int turns = 0;
    for (std::size_t in = 0; in < map.graph.edges.size(); ++in) {
        if (map.graph.edges[in].to != center) {
            continue;
        }
        const std::vector<PathPoint> inLane = lanePath(routes, in);
        for (const std::size_t out : routes.outEdges(center)) {
            if (routes.reverseOf(in) == out) {
                continue; // a U-turn is not a turn
            }
            CAPTURE(in);
            CAPTURE(out);
            const std::vector<PathPoint> turn = turnPath(routes, in, out);
            checkPath(turn, kSpeedLimitStreet);
            CHECK(near(turn.front().point, inLane.back().point, 0.001F));
            CHECK(near(turn.back().point, lanePath(routes, out).front().point, 0.001F));
            ++turns;
        }
    }
    CHECK(turns == 12);
}

TEST_CASE("a right turn is shorter and slower than a left turn, and straight on keeps the limit") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    const std::size_t fromSouth = edgeBetween(map, kSouth, kCenter); // driving north
    const std::vector<PathPoint> right =
        turnPath(routes, fromSouth, edgeBetween(map, kCenter, kEast));
    const std::vector<PathPoint> left =
        turnPath(routes, fromSouth, edgeBetween(map, kCenter, kWest));
    const std::vector<PathPoint> straight =
        turnPath(routes, fromSouth, edgeBetween(map, kCenter, kNorth));

    MESSAGE("right turn " << pathLength(right) << " m, slowest " << slowest(right)
                          << " m/s; left turn " << pathLength(left) << " m, slowest "
                          << slowest(left) << " m/s");
    CHECK(pathLength(right) < pathLength(left));
    CHECK(slowest(right) >= kMinCornerSpeed);
    CHECK(slowest(right) <= kSharpTurnSpeed);
    CHECK(slowest(left) <= kSharpTurnSpeed); // a turn of over 30 degrees
    CHECK(slowest(right) <= slowest(left));
    // The right turn ends on the east arm's lane, which runs on its south side.
    CHECK(near(right.back().point, {kStreetSetback, -kHalfLane}, 0.01F));
    for (const PathPoint& p : straight) {
        CHECK(p.maxSpeed == doctest::Approx(kSpeedLimitStreet));
        CHECK(p.point.x == doctest::Approx(kHalfLane)); // a straight line
    }
}

TEST_CASE("picks at a 4-way junction never U-turn, and go straight twice as often") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    const std::size_t fromSouth = edgeBetween(map, kSouth, kCenter);
    const std::size_t straight = edgeBetween(map, kCenter, kNorth);
    const std::size_t right = edgeBetween(map, kCenter, kEast);
    const std::size_t left = edgeBetween(map, kCenter, kWest);
    const std::size_t back = edgeBetween(map, kCenter, kSouth);
    REQUIRE(routes.reverseOf(fromSouth) == back);

    Mulberry32 rng(2024);
    std::map<std::size_t, int> counts;
    for (int i = 0; i < 1000; ++i) {
        const std::optional<std::size_t> next = pickNextEdge(routes, fromSouth, rng);
        REQUIRE(next.has_value());
        ++counts[*next];
    }
    CHECK(counts[back] == 0);
    CHECK(counts[straight] + counts[right] + counts[left] == 1000);
    MESSAGE("straight " << counts[straight] << ", right " << counts[right] << ", left "
                        << counts[left]);
    for (const std::size_t turn : {right, left}) {
        const double ratio = static_cast<double>(counts[straight]) / counts[turn];
        CHECK(ratio >= 1.6);
        CHECK(ratio <= 2.4);
    }
}

TEST_CASE("the same seed gives the same picks") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    const auto drive = [&](std::uint32_t seed) {
        Mulberry32 rng(seed);
        std::vector<std::size_t> picks;
        std::size_t edge = edgeBetween(map, kSouth, kCenter);
        for (int i = 0; i < 200; ++i) {
            const std::optional<std::size_t> next = pickNextEdge(routes, edge, rng);
            REQUIRE(next.has_value());
            edge = *next;
            picks.push_back(edge);
        }
        return picks;
    };
    CHECK(drive(7) == drive(7));
    CHECK(drive(7) != drive(8));
}

TEST_CASE("dead ends, and streets that only lead to them, are not usable") {
    // A square ring with a dead-end street, a side street that leads only
    // to a dead end, and a service road across the middle.
    CityMap map;
    const Vec2 a{0.0F, 0.0F};
    const Vec2 b{200.0F, 0.0F};
    const Vec2 c{200.0F, 200.0F};
    const Vec2 d{0.0F, 200.0F};
    addRoad(map, {a, b});
    addRoad(map, {b, c});
    addRoad(map, {c, d});
    addRoad(map, {d, a});
    const Vec2 deadEnd{200.0F, -60.0F};
    addRoad(map, {b, deadEnd});
    const Vec2 bend{0.0F, 260.0F}; // two roads meet here: a node with 2 arms
    const Vec2 sideEnd{40.0F, 300.0F};
    addRoad(map, {d, bend});
    addRoad(map, {bend, sideEnd});
    addRoad(map, {a, c}, 5.0F, "service");
    const Routes routes = routesFor(map);

    // The ring is a loop, so every ring edge is usable.
    const std::array<std::pair<Vec2, Vec2>, 4> ring{{{a, b}, {b, c}, {c, d}, {d, a}}};
    for (const auto& [from, to] : ring) {
        CHECK(routes.usable(edgeBetween(map, from, to)));
        CHECK(routes.usable(edgeBetween(map, to, from)));
    }
    CHECK_FALSE(routes.usable(edgeBetween(map, b, deadEnd)));
    CHECK_FALSE(routes.usable(edgeBetween(map, d, bend)));
    CHECK_FALSE(routes.usable(edgeBetween(map, bend, sideEnd)));
    CHECK_FALSE(routes.usable(edgeBetween(map, a, c))); // a service road
    CHECK_FALSE(routes.usable(edgeBetween(map, c, a)));
    // Leaving a dead end is fine: a car there drives out onto the ring and
    // never needs a U-turn. No pick ever sends a car in, though.
    CHECK(routes.usable(edgeBetween(map, deadEnd, b)));
    CHECK(routes.usable(edgeBetween(map, sideEnd, bend)));

    // The next edge after a usable edge is always usable, and starts where
    // the last one ended. The service road is never picked.
    Mulberry32 rng(5);
    for (std::size_t edge = 0; edge < map.graph.edges.size(); ++edge) {
        if (!routes.usable(edge)) {
            continue;
        }
        for (int i = 0; i < 50; ++i) {
            CAPTURE(edge);
            const std::optional<std::size_t> next = pickNextEdge(routes, edge, rng);
            REQUIRE(next.has_value());
            CHECK(routes.usable(*next));
            CHECK(map.graph.edges[*next].from == map.graph.edges[edge].to);
            CHECK(map.roads[map.graph.edges[*next].road].kind != "service");
        }
    }
    // A car at the dead end has nowhere to go but back.
    CHECK_FALSE(pickNextEdge(routes, edgeBetween(map, b, deadEnd), rng).has_value());
}

TEST_CASE("a one-way loop with two nodes is usable, and its next half is not a U-turn") {
    // A one-way square ring, 60 m wide, drawn as one closed road. Its nodes
    // sit in the middle of its south and north sides. Its two halves are
    // two edges of the same road, each from one node to the other.
    CityMap map;
    const Vec2 a{0.0F, -30.0F};
    const Vec2 b{0.0F, 30.0F};
    map.graph.nodes = {a, b};
    Road ring;
    ring.kind = "residential";
    ring.drivable = true;
    ring.width = kStreetWidth;
    ring.oneway = true;
    ring.points = {a, {30.0F, -30.0F}, {30.0F, 30.0F}, b, {-30.0F, 30.0F}, {-30.0F, -30.0F}, a};
    map.roads.push_back(ring);
    const float half = 120.0F;
    map.graph.edges = {{0, 1, half, 0}, {1, 0, half, 0}};
    const Routes routes = routesFor(map);
    CHECK_FALSE(routes.reverseOf(0).has_value());
    CHECK(routes.usable(0));
    CHECK(routes.usable(1));
    Mulberry32 rng(1);
    CHECK(pickNextEdge(routes, 0, rng) == std::optional<std::size_t>{1});
    CHECK(pickNextEdge(routes, 1, rng) == std::optional<std::size_t>{0});

    // The same ring as a two-way road. From each node, two edges lead back:
    // one goes on round the ring, and one turns back. Only the second is
    // the reverse.
    map.roads[0].oneway = false;
    map.graph.edges = {{0, 1, half, 0}, {1, 0, half, 0}, {1, 0, half, 0}, {0, 1, half, 0}};
    const Routes twoWay = routesFor(map);
    REQUIRE(twoWay.reverseOf(0).has_value());
    const std::size_t back = *twoWay.reverseOf(0);
    const std::size_t onward = back == 1 ? 2 : 1;
    REQUIRE((back == 1 || back == 2));
    // How the edge's lane arrives at node 1, and how each lane out of node 1
    // leaves it. The reverse turns back. The other one goes on round.
    const std::vector<Vec2>& lane = twoWay.lanes()[0].points;
    const Vec2 arriving = sub(lane.back(), lane[lane.size() - 2]);
    const auto leaving = [&](std::size_t edge) {
        const std::vector<Vec2>& points = twoWay.lanes()[edge].points;
        return sub(points[1], points[0]);
    };
    CHECK(dot(arriving, leaving(back)) < 0.0F);
    CHECK(dot(arriving, leaving(onward)) > 0.0F);
    CHECK(twoWay.usable(0));
    for (int i = 0; i < 20; ++i) {
        CHECK(pickNextEdge(twoWay, 0, rng) == std::optional<std::size_t>{onward});
    }
}

TEST_CASE("a bad edge or a bad index gives no path, no pick and no usable edge") {
    CityMap map = plusInARing();
    // An edge from the junction to the north end on a road that does not
    // exist. buildLanes gives it a lane with no points.
    map.graph.edges.push_back({0, 1, 100.0F, 99});
    const std::size_t bad = map.graph.edges.size() - 1;
    const Routes routes = routesFor(map);
    CHECK_FALSE(routes.usable(bad));
    CHECK(lanePath(routes, bad).empty());
    CHECK(turnPath(routes, edgeBetween(map, kSouth, kCenter), bad).empty());
    CHECK_FALSE(routes.trim(bad).has_value());
    CHECK(std::ranges::find(routes.outEdges(0), bad) == routes.outEdges(0).end());
    CHECK(routes.setback(0) == doctest::Approx(kStreetSetback)); // still 4 arms

    Mulberry32 rng(3);
    constexpr std::size_t kNoSuchEdge = 999;
    CHECK_FALSE(routes.usable(kNoSuchEdge));
    CHECK_FALSE(routes.reverseOf(kNoSuchEdge).has_value());
    CHECK_FALSE(routes.trim(kNoSuchEdge).has_value());
    CHECK(lanePath(routes, kNoSuchEdge).empty());
    CHECK(turnPath(routes, kNoSuchEdge, 0).empty());
    CHECK(turnPath(routes, 0, kNoSuchEdge).empty());
    CHECK_FALSE(pickNextEdge(routes, kNoSuchEdge, rng).has_value());
    CHECK_FALSE(pickNextEdge(routes, bad, rng).has_value());
    CHECK(routes.outEdges(kNoSuchEdge).empty());
    CHECK(routes.setback(kNoSuchEdge) == 0.0F);

    // Two edges that do not meet make no turn.
    CHECK(turnPath(routes, edgeBetween(map, kSouth, kCenter), edgeBetween(map, kNorth, kEast))
              .empty());
}

// A timing check for the real city. It is skipped by default, because it
// reads a big file and its time depends on the machine. Run it with:
//   haganav_tests --no-skip --test-case="*routes*whole city*"
TEST_CASE("time building the routes for the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed);
    std::vector<Lane> lanes = buildLanes(map, parked, kCarHalfSize);

    const auto start = std::chrono::steady_clock::now();
    const Routes routes(map, std::move(lanes));
    const auto built = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(built - start).count();

    const std::size_t edgeCount = routes.edges().size();
    std::size_t usableCount = 0;
    for (std::size_t e = 0; e < edgeCount; ++e) {
        usableCount += routes.usable(e) ? 1 : 0;
        // Every edge of a two-way road has its reverse. Without it, a dead
        // end would look like a way on, and a car would U-turn there.
        if (routes.trim(e) && !map.roads[routes.edges()[e].road].oneway) {
            CAPTURE(e);
            CHECK(routes.reverseOf(e).has_value());
        }
    }
    // Junctions and sharp bends both get the junction setback.
    std::size_t widened = 0;
    for (std::size_t node = 0; node < map.graph.nodes.size(); ++node) {
        widened += routes.setback(node) >= kMinJunctionSetback ? 1 : 0;
    }
    MESSAGE(usableCount << " of " << edgeCount << " edges usable, " << widened
                        << " junctions and sharp bends; routes built in " << ms << " ms");
#ifdef NDEBUG
    CHECK(ms < 100.0); // the issue's budget, for a release build
#endif

    // Every turn a car can take: it joins its two lane paths, and every
    // path is fine to drive.
    std::size_t turns = 0;
    std::size_t onePointLanes = 0;
    std::size_t sharpTurns = 0; // turns of more than kNearUTurnDegrees
    const auto pathsStart = std::chrono::steady_clock::now();
    for (std::size_t in = 0; in < edgeCount; ++in) {
        if (!routes.usable(in)) {
            continue;
        }
        const std::vector<PathPoint> inLane = lanePath(routes, in);
        checkPath(inLane, routes.lanes()[in].speedLimit);
        onePointLanes += inLane.size() == 1 ? 1 : 0;
        for (const std::size_t out : routes.outEdges(routes.edges()[in].to)) {
            if (!routes.usable(out) || routes.reverseOf(in) == out) {
                continue;
            }
            CAPTURE(in);
            CAPTURE(out);
            const std::vector<PathPoint> turn = turnPath(routes, in, out);
            checkPath(turn, routes.lanes()[in].speedLimit);
            CHECK(near(turn.front().point, inLane.back().point, 0.001F));
            CHECK(near(turn.back().point, lanePath(routes, out).front().point, 0.001F));
            ++turns;
            if (turn.size() >= 3) {
                const Vec2 first = sub(turn[1].point, turn[0].point);
                const Vec2 last = sub(turn.back().point, turn[turn.size() - 2].point);
                const float turned =
                    std::abs(std::atan2((first.x * last.y) - (first.y * last.x), dot(first, last)));
                sharpTurns += turned > kNearUTurnDegrees * kRadiansPerDegree ? 1 : 0;
            }
        }
    }
    const double pathsMs =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pathsStart)
            .count();
    MESSAGE(turns << " turns between usable edges (" << sharpTurns << " sharper than "
                  << kNearUTurnDegrees << " degrees), " << onePointLanes
                  << " usable lanes too short to keep more than their middle point; all lane and "
                     "turn paths built in "
                  << pathsMs << " ms");

    // 10,000 picks in a row from a usable edge never get stuck.
    std::size_t edge = edgeCount;
    for (std::size_t e = 0; e < edgeCount; ++e) {
        if (routes.usable(e)) {
            edge = e;
            break;
        }
    }
    REQUIRE(edge < edgeCount);
    Mulberry32 rng(kParkedCarSeed);
    for (int i = 0; i < 10000; ++i) {
        const std::optional<std::size_t> next = pickNextEdge(routes, edge, rng);
        REQUIRE(next.has_value());
        REQUIRE(routes.usable(*next));
        REQUIRE(routes.edges()[*next].from == routes.edges()[edge].to);
        edge = *next;
    }
}
