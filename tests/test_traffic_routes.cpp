#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/street_index.hpp"
#include "core/math.hpp"
#include "core/traffic/detour.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/road_cover.hpp"
#include "core/traffic/routes.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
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
constexpr float kInf = std::numeric_limits<float>::infinity();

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

// The edge of the next lane that pickWayOn() picks, if it picks one.
std::optional<std::size_t> pickNext(const Routes& routes, std::size_t edge, Mulberry32& rng) {
    const std::optional<WayOn> way = pickWayOn(routes, edge, rng);
    return way ? std::optional<std::size_t>{way->to} : std::nullopt;
}

float slowest(std::span<const PathPoint> path) {
    return std::ranges::min(path, {}, &PathPoint::maxSpeed).maxSpeed;
}

// Where AI cars can get to. A "lane" here is a usable edge. A car can go
// from one lane to another when a way on joins them.
struct ReachReport {
    std::size_t largestSet = 0;         // lanes in the largest strongly connected set
    std::size_t throughLanes = 0;       // one-point lanes on the ways inside that set
    std::size_t cannotReachLargest = 0; // usable lanes with no route into that set
    // Usable lanes with a real path that the roads join to that set, but
    // that no route from the set reaches: a turn on the way is no way on.
    // AI cars appear only in the set, so no car ever drives these lanes.
    // One-point lanes are not listed: no way ends on one, a car only drives
    // through them.
    std::vector<std::size_t> lost;
};

// Kosaraju's method finds the strongly connected sets: the groups of lanes
// where a car can get from any lane to any other. It runs two depth-first
// searches. Both keep their own stack, so a long route cannot overflow the
// call stack.
ReachReport reachOf(const Routes& routes) {
    const std::size_t count = routes.edges().size();
    std::vector<std::vector<std::size_t>> ahead(count);  // the lanes each lane leads to
    std::vector<std::vector<std::size_t>> behind(count); // the lanes that lead to each lane
    for (std::size_t e = 0; e < count; ++e) {
        for (const WayOn& way : routes.waysOn(e)) {
            if (routes.usable(e) && routes.usable(way.to)) {
                ahead[e].push_back(way.to);
                behind[way.to].push_back(e);
            }
        }
    }

    // 1. List the lanes in the order a forward search finishes with them.
    std::vector<bool> seen(count, false);
    std::vector<std::size_t> finished;
    for (std::size_t root = 0; root < count; ++root) {
        if (!routes.usable(root) || seen[root]) {
            continue;
        }
        seen[root] = true;
        std::vector<std::pair<std::size_t, std::size_t>> stack{{root, 0}}; // a lane, its next way
        while (!stack.empty()) {
            const auto [lane, next] = stack.back();
            if (next < ahead[lane].size()) {
                ++stack.back().second;
                const std::size_t to = ahead[lane][next];
                if (!seen[to]) {
                    seen[to] = true;
                    stack.emplace_back(to, 0);
                }
            } else {
                finished.push_back(lane);
                stack.pop_back();
            }
        }
    }

    // 2. Search backward from each lane, the last one finished first. Each
    // search that starts on a new lane finds one whole set.
    std::vector<std::size_t> setOf(count, count); // `count` means "no set yet"
    std::vector<std::size_t> setSizes;
    for (auto lane = finished.rbegin(); lane != finished.rend(); ++lane) {
        if (setOf[*lane] != count) {
            continue;
        }
        const std::size_t set = setSizes.size();
        setSizes.push_back(0);
        setOf[*lane] = set;
        std::vector<std::size_t> stack{*lane};
        while (!stack.empty()) {
            const std::size_t at = stack.back();
            stack.pop_back();
            ++setSizes[set];
            for (const std::size_t from : behind[at]) {
                if (setOf[from] == count) {
                    setOf[from] = set;
                    stack.push_back(from);
                }
            }
        }
    }
    ReachReport report;
    if (setSizes.empty()) {
        return report;
    }
    const auto largest = static_cast<std::size_t>(
        std::distance(setSizes.begin(), std::ranges::max_element(setSizes)));
    report.largestSet = setSizes[largest];

    // 3. The one-point lanes driven through inside the set, and the lanes
    // that can get into it: a backward search from all of it.
    std::vector<bool> through(count, false);
    std::vector<bool> reaches(count, false);
    std::vector<std::size_t> stack;
    for (std::size_t e = 0; e < count; ++e) {
        if (setOf[e] != largest) {
            continue;
        }
        reaches[e] = true;
        stack.push_back(e);
        for (const WayOn& way : routes.waysOn(e)) {
            if (routes.usable(way.to) && setOf[way.to] == largest) {
                for (const std::size_t lane : way.through) {
                    through[lane] = true;
                }
            }
        }
    }
    report.throughLanes = static_cast<std::size_t>(std::ranges::count(through, true));
    while (!stack.empty()) {
        const std::size_t at = stack.back();
        stack.pop_back();
        for (const std::size_t from : behind[at]) {
            if (!reaches[from]) {
                reaches[from] = true;
                stack.push_back(from);
            }
        }
    }
    for (std::size_t e = 0; e < count; ++e) {
        report.cannotReachLargest += routes.usable(e) && !reaches[e] ? 1 : 0;
    }

    // 4. The lanes a car can get to from the set: a forward search from all
    // of it, along the ways on.
    const auto searchFromSet = [&](const auto& nextOf) {
        std::vector<bool> found(count, false);
        for (std::size_t e = 0; e < count; ++e) {
            if (setOf[e] == largest) {
                found[e] = true;
                stack.push_back(e);
            }
        }
        while (!stack.empty()) {
            const std::size_t at = stack.back();
            stack.pop_back();
            for (const std::size_t to : nextOf(at)) {
                if (!found[to]) {
                    found[to] = true;
                    stack.push_back(to);
                }
            }
        }
        return found;
    };
    const std::vector<bool> reached =
        searchFromSet([&](std::size_t at) -> const std::vector<std::size_t>& { return ahead[at]; });
    // 5. The same search on the road graph itself: into every lane open to
    // AI cars out of the node, but never straight back. It does not care
    // whether a turn is a way on. Some lanes no car could get to even so,
    // such as the way out of a dead end. Those are not lost to a turn.
    const std::vector<bool> inGraph = searchFromSet([&](std::size_t at) {
        std::vector<std::size_t> next;
        for (const std::size_t to : routes.outEdges(routes.edges()[at].to)) {
            if (routes.reverseOf(at) != to && routes.lanes()[to].aiAllowed) {
                next.push_back(to);
            }
        }
        return next;
    });
    for (std::size_t e = 0; e < count; ++e) {
        const std::optional<LaneTrim> trim = routes.trim(e);
        const bool realPath = trim && trim->end > trim->start;
        if (routes.usable(e) && realPath && !reached[e] && inGraph[e]) {
            report.lost.push_back(e);
        }
    }
    return report;
}

// The four points where streets meet a ring of this radius round (0, 0):
// east, north, west and south.
std::array<Vec2, 4> ringArms(float radius) {
    return {{{radius, 0.0F}, {0.0F, radius}, {-radius, 0.0F}, {0.0F, -radius}}};
}

// A small roundabout: a one-way ring road round (0, 0), driven
// counter-clockwise, `width` meters wide. Two-way streets meet it from the
// east, north, west and south, and run out to 100 m from the center.
CityMap smallRoundabout(float radius, float width) {
    const std::array<Vec2, 4> arms = ringArms(radius);
    CityMap map;
    for (std::size_t i = 0; i < arms.size(); ++i) {
        std::vector<Vec2> quarter;
        for (int k = 0; k <= 6; ++k) {
            const float angle = (std::numbers::pi_v<float> / 2.0F) *
                                (static_cast<float>(i) + (static_cast<float>(k) / 6.0F));
            quarter.push_back({radius * std::cos(angle), radius * std::sin(angle)});
        }
        // The ends land exactly on the nodes, so the roads join there.
        quarter.front() = arms[i];
        quarter.back() = arms[(i + 1) % arms.size()];
        addRoad(map, quarter, width, "residential", true);
    }
    for (const Vec2 arm : arms) {
        addRoad(map, {arm, scaled(arm, 100.0F / radius)});
    }
    return map;
}

// A one-way street east along y = 0. Two-way side streets leave it to the
// north at x = 0, and to the south at x = 3. The 3 m piece of the one-way
// street between the two junctions is a one-point lane. Every street is
// `width` meters wide.
CityMap staggeredJunction(float width) {
    const Vec2 a{0.0F, 0.0F};
    const Vec2 b{3.0F, 0.0F};
    CityMap map;
    addRoad(map, {{-100.0F, 0.0F}, a}, width, "residential", true);
    addRoad(map, {a, b}, width, "residential", true);
    addRoad(map, {b, {100.0F, 0.0F}}, width, "residential", true);
    addRoad(map, {a, {0.0F, 100.0F}}, width);
    addRoad(map, {b, {3.0F, -100.0F}}, width);
    return map;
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

TEST_CASE("a lane path rounds off a sharp corner of its road, and slows down there") {
    const CityMap map = plusInARing();
    const Routes routes = routesFor(map);
    // North end, round the corner at (100, 100), to the east end.
    const std::size_t edge = edgeBetween(map, kNorth, kEast);
    const std::vector<PathPoint> path = lanePath(routes, edge);
    checkPath(path, kSpeedLimitStreet);
    CHECK(slowest(path) == doctest::Approx(kMinCornerSpeed));
    CHECK(path.front().maxSpeed == doctest::Approx(kSpeedLimitStreet));
    CHECK(path.back().maxSpeed == doctest::Approx(kSpeedLimitStreet));

    // The lane's own corner point. The path passes inside it, on a curve
    // that starts kLaneCornerCut before it and ends kLaneCornerCut after it.
    const std::vector<Vec2>& lane = routes.lanes()[edge].points;
    REQUIRE(lane.size() == 3);
    const Vec2 corner = lane[1];
    const std::optional<PathProjection> nearest = closestOnPath(path, corner);
    REQUIRE(nearest.has_value());
    const float gap = lengthOf(sub(nearest->point, corner));
    MESSAGE("the path passes " << gap << " m inside the corner");
    CHECK(gap > 0.5F);
    CHECK(gap < kLaneCornerCut);
    // The path's ends stay where the trim puts them, on the straight parts.
    // The lane runs east and then south, so its right side is south and
    // then west.
    CHECK(near(path.front().point, {kStreetSetback, 100.0F - kHalfLane}, 0.01F));
    CHECK(near(path.back().point, {100.0F - kHalfLane, kStreetSetback}, 0.01F));
}

// --- Keeping clear of buildings -------------------------------------------------

namespace {

// A straight line 60 m east along y = 0, a point every meter.
std::vector<Vec2> eastLine() {
    std::vector<Vec2> line;
    for (int x = 0; x <= 60; ++x) {
        line.push_back({static_cast<float>(x), 0.0F});
    }
    return line;
}

// The solid test of one box building, from `low` to `high`.
CarSolidTest oneBuilding(Vec2 low, Vec2 high) {
    // The map reaches past the ring road of plusInARing(). Its edge is solid.
    CollisionMap solids({-150.0F, -150.0F}, {150.0F, 150.0F});
    const std::array<Vec2, 4> ring{{low, {high.x, low.y}, high, {low.x, high.y}}};
    solids.addPolygon(ring);
    // The lambda keeps its own copy of the map, so the test can outlive it.
    return [solids = std::move(solids)](const TurnedBox& box) {
        return solids.overlapsBox(box, SolidFilter::CarBlockers);
    };
}

// The car's own box at point i of a line, facing along the line there.
TurnedBox carAt(std::span<const Vec2> line, std::size_t i) {
    const Vec2 along = sub(line[std::min(i + 1, line.size() - 1)], line[i == 0 ? 0 : i - 1]);
    return {line[i], kCarHalfSize, std::atan2(along.y, along.x)};
}

} // namespace

TEST_CASE("clearOfSolids moves a line away from a building, slides over and back, and keeps its "
          "ends") {
    // A building south of the line, from x = 25 to 35. Its north wall is
    // 0.5 m south of the line, so a car on the line would sit 0.4 m deep in
    // it. With kSolidClearance, the line must move more than 0.8 m north.
    const CarSolidTest touchesSolid = oneBuilding({25.0F, -10.0F}, {35.0F, -0.5F});
    const std::vector<Vec2> line = eastLine();
    const std::vector<Vec2> moved = clearOfSolids(line, touchesSolid);
    REQUIRE(moved.size() == line.size());
    CHECK(moved.front().x == line.front().x);
    CHECK(moved.front().y == line.front().y);
    CHECK(moved.back().x == line.back().x);
    CHECK(moved.back().y == line.back().y);
    float most = 0.0F;
    for (std::size_t i = 0; i < moved.size(); ++i) {
        CAPTURE(i);
        // Each point moves only to its side, and only away from the building.
        CHECK(moved[i].x == doctest::Approx(line[i].x));
        CHECK(moved[i].y >= 0.0F);
        CHECK(moved[i].y <= kMaxSolidPush);
        most = std::max(most, moved[i].y);
        // The car's own box never touches the building.
        CHECK_FALSE(touchesSolid(carAt(moved, i)));
        if (i > 0) {
            CHECK(std::abs(moved[i].y - moved[i - 1].y) <= kSolidPushSlope + 1e-4F);
        }
    }
    MESSAGE("the line moves up to " << most << " m north");
    CHECK(most > 0.7F);
    CHECK(most < 1.0F);
    // Far from the building, the line stays where it was.
    CHECK(moved[10].y == 0.0F);
    CHECK(moved[50].y == 0.0F);
}

TEST_CASE("clearOfSolids keeps a line that needs no move, has no test, or cannot get clear") {
    const std::vector<Vec2> line = eastLine();
    const auto same = [&line](const std::vector<Vec2>& moved) {
        REQUIRE(moved.size() == line.size());
        for (std::size_t i = 0; i < line.size(); ++i) {
            CAPTURE(i);
            CHECK(moved[i].x == line[i].x);
            CHECK(moved[i].y == line[i].y);
        }
    };
    // A building 2 m south of the line leaves room enough.
    same(clearOfSolids(line, oneBuilding({25.0F, -10.0F}, {35.0F, -2.0F})));
    // No test: no solids.
    same(clearOfSolids(line, {}));
    // A building across the whole road: no move to the side gets past it.
    same(clearOfSolids(line, oneBuilding({25.0F, -10.0F}, {35.0F, 10.0F})));
    // Two points are both ends. By default the ends stay.
    const std::vector<Vec2> two{{25.0F, 0.0F}, {35.0F, 0.0F}};
    const std::vector<Vec2> kept = clearOfSolids(two, oneBuilding({20.0F, -1.0F}, {40.0F, 0.5F}));
    REQUIRE(kept.size() == 2);
    CHECK(kept[0].y == 0.0F);
    CHECK(kept[1].y == 0.0F);
}

TEST_CASE("a lane path near the end of its lane moves only as far as the slope from that end "
          "allows") {
    // The building's wall sits next to the first 4 m of the line. The first
    // point cannot move, so the points near it move less than they need.
    const CarSolidTest touchesSolid = oneBuilding({-10.0F, -10.0F}, {4.0F, -0.5F});
    const std::vector<Vec2> moved = clearOfSolids(eastLine(), touchesSolid);
    REQUIRE(moved.size() == 61);
    for (std::size_t i = 0; i < moved.size(); ++i) {
        CAPTURE(i);
        CHECK(moved[i].y <= (kSolidPushSlope * static_cast<float>(i)) + 1e-4F);
    }
    CHECK(moved.front().y == 0.0F);
    CHECK(moved[5].y > 0.7F); // far enough from the end to clear the wall
}

TEST_CASE("a lane path and its turns keep clear of a building the routes know of") {
    // The plus junction in a ring. A building pokes 1 m into the street
    // north of the center, on the east side, 40 to 60 m north. The lane
    // north runs on that side, 1.625 m from the street's middle, so a car
    // on it would sit 0.3 m deep in the building.
    const CityMap map = plusInARing();
    const CarSolidTest touchesSolid =
        oneBuilding({kStreetWidth / 2.0F - 1.0F, 40.0F}, {20.0F, 60.0F});
    const Routes blind = routesFor(map);
    const Routes routes(map, buildLanes(map, {}, kCarHalfSize), touchesSolid);
    CHECK(static_cast<bool>(routes.solidTest()));
    const std::size_t north = edgeBetween(map, kCenter, kNorth);
    const std::vector<PathPoint> before = lanePath(blind, north);
    const std::vector<PathPoint> path = lanePath(routes, north);
    checkPath(path, kSpeedLimitStreet);
    const auto touches = [&touchesSolid](std::span<const PathPoint> points) {
        std::vector<Vec2> line;
        for (const PathPoint& p : points) {
            line.push_back(p.point);
        }
        for (std::size_t i = 0; i < line.size(); ++i) {
            if (touchesSolid(carAt(line, i))) {
                return true;
            }
        }
        return false;
    };
    CHECK(touches(before));
    CHECK_FALSE(touches(path));
    // The building is far from both ends, so they stay where they were.
    CHECK(near(path.front().point, before.front().point, 1e-4F));
    CHECK(near(path.back().point, before.back().point, 1e-4F));
    for (const WayOn& way : routes.waysOn(north)) {
        const std::vector<PathPoint> turn = turnPath(routes, north, way.to, way.through);
        CHECK(near(turn.front().point, path.back().point, 1e-4F));
    }
    // The path slows down where it slides over, but it still drives.
    CHECK(slowest(path) >= kMinCornerSpeed);
}

TEST_CASE("clearOfSolids moves the two ends as far as it is told, and slides on from there") {
    const std::vector<Vec2> line = eastLine();
    const CarSolidTest noSolid = [](const TurnedBox&) { return false; };
    const std::vector<Vec2> moved = clearOfSolids(line, noSolid, {.start = 1.0F, .end = -2.0F});
    REQUIRE(moved.size() == line.size());
    CHECK(moved.front().y == doctest::Approx(1.0F)); // left of a line that runs east
    CHECK(moved.back().y == doctest::Approx(-2.0F));
    CHECK(moved[30].y == 0.0F);
    for (std::size_t i = 1; i < moved.size(); ++i) {
        CAPTURE(i);
        CHECK(std::abs(moved[i].y - moved[i - 1].y) <= kSolidPushSlope + 1e-4F);
    }
}

TEST_CASE("clearOfSolids keeps a car on its street when it knows the roads") {
    // A 6.5 m street along y = 0, and a lane 1.6 m south of its middle. A
    // small building stands in that lane. The shortest way past it is on its
    // south side, but there the car would drive on the sidewalk.
    CityMap map;
    addRoad(map, {{0.0F, 0.0F}, {60.0F, 0.0F}});
    const RoadCover roads(map, 10.0F);
    std::vector<Vec2> line = eastLine();
    for (Vec2& p : line) {
        p.y = -1.6F;
    }
    const CarSolidTest touchesSolid = oneBuilding({28.0F, -1.9F}, {32.0F, 0.0F});
    CHECK(clearOfSolids(line, touchesSolid)[30].y < -2.9F);
    const std::vector<Vec2> moved = clearOfSolids(line, touchesSolid, {}, &roads);
    CHECK(moved[30].y > 1.0F);
    for (std::size_t i = 0; i < moved.size(); ++i) {
        CAPTURE(i);
        CHECK_FALSE(touchesSolid(carAt(moved, i)));
        CHECK(roads.outside(moved[i]) <= -kCarHalfSize.y);
    }
}

TEST_CASE("a building at a lane's end moves the lane path and all its turns together") {
    // plusInARing() with a building at the junction, beside the end of the
    // lane that comes in from the west, or beside the start of the lane that
    // goes out to the west. Each time, a car drives in on lane `in`, turns
    // onto lane `out`, and drives on.
    const CityMap map = plusInARing();
    std::size_t in = 0;
    std::size_t out = 0;
    CarSolidTest touchesSolid;
    SUBCASE("in the way of the lane that comes in") {
        in = edgeBetween(map, kWest, kCenter);
        out = edgeBetween(map, kCenter, kEast);
        touchesSolid = oneBuilding({-16.0F, -12.0F}, {-7.0F, -1.7F});
    }
    SUBCASE("in the way of the lane that goes out, after a left turn") {
        in = edgeBetween(map, kSouth, kCenter);
        out = edgeBetween(map, kCenter, kWest);
        touchesSolid = oneBuilding({-16.0F, 1.7F}, {-7.0F, 12.0F});
    }
    // How many boxes touch the building when a car drives this way.
    const auto touches = [&](const Routes& routes) {
        std::vector<PathPoint> path = lanePath(routes, in);
        const std::vector<PathPoint> turn = turnPath(routes, in, out);
        const std::vector<PathPoint> next = lanePath(routes, out);
        checkPath(path, kSpeedLimitStreet);
        checkPath(turn, kSpeedLimitStreet);
        checkPath(next, kSpeedLimitStreet);
        // The paths meet, wherever the ends went.
        CHECK(near(path.back().point, turn.front().point, 1e-4F));
        CHECK(near(turn.back().point, next.front().point, 1e-4F));
        path.insert(path.end(), turn.begin() + 1, turn.end());
        path.insert(path.end(), next.begin() + 1, next.end());
        const Vec2 along = sub(path[1].point, path[0].point);
        const std::vector<TurnedBox> boxes =
            sweptBoxes(path, path[0].point, std::atan2(along.y, along.x), {0.0F, 1.0F}, 130.0F);
        REQUIRE(boxes.size() > 400); // the car got all the way
        return std::ranges::count_if(boxes, touchesSolid);
    };
    CHECK(touches(routesFor(map)) > 0);
    CHECK(touches(Routes(map, buildLanes(map, {}, kCarHalfSize), touchesSolid)) == 0);
}

TEST_CASE("a moved lane path never folds back at a corner right at its end") {
    // A road from the west turns 30 degrees a few meters before a junction.
    // The setback at the junction is 6.5 m, so the lane path ends right
    // beside the corner. A building there pushes the path to the inside of
    // the corner, where the piece of the path past it gets shorter.
    // `up` is +1 or -1. It mirrors the map and swaps the lane's direction.
    // So the corner is at the end of the lane path, or at its start.
    float up = 1.0F;
    SUBCASE("at the end") {
        up = 1.0F;
    }
    SUBCASE("at the start") {
        up = -1.0F;
    }
    for (int cm = 600; cm <= 700; cm += 2) {
        CAPTURE(cm);
        const float d = static_cast<float>(cm) / 100.0F; // from the junction to the corner
        const Vec2 corner{-d * std::cos(std::numbers::pi_v<float> / 6.0F),
                          -d * std::sin(std::numbers::pi_v<float> / 6.0F) * up};
        const Vec2 west{corner.x - 40.0F, corner.y};
        CityMap map;
        addRoad(map, {west, corner, {0.0F, 0.0F}});
        addRoad(map, {{0.0F, 0.0F}, {0.0F, 50.0F}});
        addRoad(map, {{0.0F, 0.0F}, {0.0F, -50.0F}});
        const std::size_t edge =
            up > 0.0F ? edgeBetween(map, west, {0.0F, 0.0F}) : edgeBetween(map, {0.0F, 0.0F}, west);
        const float near = corner.y - (1.7F * up);
        const float far = corner.y - (12.0F * up);
        const CarSolidTest touchesSolid = oneBuilding({corner.x - 9.0F, std::min(near, far)},
                                                      {corner.x + 1.0F, std::max(near, far)});
        const Routes routes(map, buildLanes(map, {}, kCarHalfSize), touchesSolid);
        REQUIRE(routes.trim(edge).has_value());
        const LaneTrim trim = *routes.trim(edge);
        CHECK((up > 0.0F ? trim.endShift : trim.startShift) > 0.5F);
        const std::vector<PathPoint> path = lanePath(routes, edge);
        REQUIRE(path.size() > 10);
        for (std::size_t i = 2; i < path.size(); ++i) {
            // No piece points back against the one before it.
            const Vec2 before = sub(path[i - 1].point, path[i - 2].point);
            const Vec2 after = sub(path[i].point, path[i - 1].point);
            CHECK(dot(before, after) > 0.0F);
        }
    }
}

// Two junctions, `gap` meters apart, in a ring of streets. A street runs from
// one to the other. Its first edge runs east.
CityMap twoJunctions(float gap) {
    CityMap map;
    addRoad(map, {{0.0F, 0.0F}, {gap, 0.0F}});
    addRoad(map, {{0.0F, 0.0F}, {0.0F, 50.0F}});
    addRoad(map, {{0.0F, 0.0F}, {0.0F, -50.0F}});
    addRoad(map, {{0.0F, 0.0F}, {-50.0F, 0.0F}});
    addRoad(map, {{gap, 0.0F}, {gap, 50.0F}});
    addRoad(map, {{gap, 0.0F}, {gap, -50.0F}});
    addRoad(map, {{0.0F, 50.0F}, {gap, 50.0F}});
    addRoad(map, {{0.0F, -50.0F}, {gap, -50.0F}});
    return map;
}

TEST_CASE("the two ends of a short lane move no farther apart than its path can slide") {
    // The lane from one junction to the next is 5 m long. A building stands
    // beside its start only.
    const CityMap map = twoJunctions(18.0F);
    const std::size_t edge = edgeBetween(map, {0.0F, 0.0F}, {18.0F, 0.0F});
    const Routes routes(map, buildLanes(map, {}, kCarHalfSize),
                        oneBuilding({2.0F, -12.0F}, {3.0F, -1.2F}));
    REQUIRE(routes.trim(edge).has_value());
    const LaneTrim trim = *routes.trim(edge);
    CHECK(trim.end - trim.start == doctest::Approx(5.0F));
    CHECK(trim.startShift > 1.0F);
    CHECK(std::abs(trim.startShift - trim.endShift) <=
          (kSolidPushSlope * (trim.end - trim.start)) + 0.001F);
}

TEST_CASE("the turns are asked twice, because one turn can move the end of another") {
    // The building stands in the mouth of the south street, right at the
    // junction. It is in the way of many turns, and they share their ends.
    // With one round of turns, one of the paths still touches it.
    const CityMap map = plusInARing();
    const CarSolidTest touchesSolid = oneBuilding({-0.5F, -7.0F}, {4.0F, -2.0F});
    const Routes routes(map, buildLanes(map, {}, kCarHalfSize), touchesSolid);
    const auto touches = [&](std::span<const PathPoint> path) {
        std::vector<Vec2> line;
        for (const PathPoint& one : path) {
            line.push_back(one.point);
        }
        for (std::size_t i = 0; i < line.size(); ++i) {
            if (touchesSolid(carAt(line, i))) {
                return true;
            }
        }
        return false;
    };
    for (std::size_t e = 0; e < routes.edges().size(); ++e) {
        CAPTURE(e);
        CHECK_FALSE(touches(lanePath(routes, e)));
        for (const WayOn& way : routes.waysOn(e)) {
            CHECK_FALSE(touches(turnPath(routes, e, way.to, way.through)));
        }
    }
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

TEST_CASE("a car drives through a one-point lane on one curve, from the lane before to the one "
          "after") {
    // The same two T junctions 8 m apart. Up the west street, right into
    // the short street, and left up the east street: a jog.
    CityMap map;
    const Vec2 left{0.0F, 0.0F};
    const Vec2 right{8.0F, 0.0F};
    addRoad(map, {left, right});
    addRoad(map, {left, {0.0F, 50.0F}});
    addRoad(map, {left, {0.0F, -50.0F}});
    addRoad(map, {right, {8.0F, 50.0F}});
    addRoad(map, {right, {8.0F, -50.0F}});
    const Routes routes = routesFor(map);
    const std::size_t in = edgeBetween(map, {0.0F, -50.0F}, left);
    const std::size_t jog = edgeBetween(map, left, right);
    const std::size_t out = edgeBetween(map, right, {8.0F, 50.0F});
    REQUIRE(lanePath(routes, jog).size() == 1);

    // No way ends at the one-point lane. A way through it goes on up the
    // east street. Down the east street would be a U-turn in 4.75 m, far
    // too tight, so that is no way on.
    std::vector<std::size_t> throughJog;
    for (const WayOn& way : routes.waysOn(in)) {
        CHECK(way.to != jog);
        CHECK(lanePath(routes, way.to).size() >= 2);
        if (way.through == std::vector<std::size_t>{jog}) {
            throughJog.push_back(way.to);
        }
    }
    CHECK(throughJog == std::vector<std::size_t>{out});

    // The curve joins the two lane paths, and never stops at the one-point
    // lane's point.
    const std::vector<PathPoint> turn = turnPath(routes, in, out, std::vector<std::size_t>{jog});
    checkPath(turn, kSpeedLimitStreet);
    CHECK(near(turn.front().point, lanePath(routes, in).back().point, 0.001F));
    CHECK(near(turn.back().point, lanePath(routes, out).front().point, 0.001F));

    // Edges that do not join up make no turn.
    CHECK(turnPath(routes, in, out).empty());
    CHECK(turnPath(routes, in, out, std::vector<std::size_t>{in}).empty());
    CHECK(turnPath(routes, in, out, std::vector<std::size_t>{jog, jog}).empty());
}

TEST_CASE("a turn too tight for a car is no way on, and a road that only leads to it is not "
          "usable") {
    // A one-way loop: A to V, V to B, and back round to A. At V the loop
    // bends 90 degrees, or turns back in a hairpin.
    const auto loop = [](Vec2 b) {
        CityMap map;
        const Vec2 a{-100.0F, 10.0F};
        const Vec2 v{0.0F, 0.0F};
        addRoad(map, {a, v}, kStreetWidth, "residential", true);
        addRoad(map, {v, b}, kStreetWidth, "residential", true);
        addRoad(map, {b, {-150.0F, b.y}, {-150.0F, 10.0F}, a}, kStreetWidth, "residential", true);
        return map;
    };
    const CityMap bend = loop({0.0F, -100.0F});
    const Routes bendRoutes = routesFor(bend);
    REQUIRE(bendRoutes.waysOn(0).size() == 1);
    CHECK(bendRoutes.waysOn(0)[0].to == 1);
    for (std::size_t edge = 0; edge < 3; ++edge) {
        CHECK(bendRoutes.usable(edge));
    }

    // The hairpin turns back by about 170 degrees. Its curve is far too
    // tight, so it is no way on. Then no road of the loop has a way on
    // forever, so none is usable.
    const CityMap hairpin = loop({-100.0F, -10.0F});
    const Routes hairpinRoutes = routesFor(hairpin);
    CHECK(hairpinRoutes.waysOn(0).empty());
    for (std::size_t edge = 0; edge < 3; ++edge) {
        CHECK_FALSE(hairpinRoutes.usable(edge));
    }
    // turnPath() still draws it for a test that asks.
    CHECK_FALSE(turnPath(hairpinRoutes, 0, 1).empty());
}

TEST_CASE("tightestRadius finds a curve's tightest bend, and 0 where the curve turns back") {
    // A straight line never bends.
    CHECK(std::isinf(tightestRadius({{{0.0F, 0.0F}, {1.0F, 0.0F}, {2.0F, 0.0F}, {3.0F, 0.0F}}})));

    // A quarter circle of radius 10 m, drawn the usual way: each inner
    // control point sits 0.5523 times the radius along its end's direction.
    // A Bezier curve is not quite a circle, so it bends a little tighter in
    // places.
    const float handle = 0.5523F * 10.0F;
    CHECK(tightestRadius({{{10.0F, 0.0F}, {10.0F, handle}, {handle, 10.0F}, {0.0F, 10.0F}}}) ==
          doctest::Approx(10.0F).epsilon(0.02));

    // A sharp corner in the middle of the curve. Its ends are nearly
    // straight: each bends at about 150 m. The tightest bend, about 3.7 m,
    // is near t = 0.5, so the search must look between the ends.
    CHECK(tightestRadius({{{0.0F, 0.0F}, {10.0F, 0.0F}, {11.0F, 0.0F}, {12.0F, 10.0F}}}) ==
          doctest::Approx(3.72F).epsilon(0.02));

    // A curve along one straight line that runs forward, back and forward
    // again. Its velocity never points sideways, so no sample sees it bend.
    // But it turns straight back twice: the tightest bend there is.
    CHECK(tightestRadius({{{1.04F, 0.0F}, {1.456F, 0.0F}, {-0.416F, 0.0F}, {0.0F, 0.0F}}}) == 0.0F);
    // A curve that never moves.
    CHECK(tightestRadius({{{5.0F, 5.0F}, {5.0F, 5.0F}, {5.0F, 5.0F}, {5.0F, 5.0F}}}) == 0.0F);
}

TEST_CASE("a turn through a small roundabout goes round its island, not across it") {
    // A ring of radius 8 m. Each quarter of the ring is about 12.6 m long:
    // shorter than its two 6.5 m setbacks plus 1 m, so each one is a
    // one-point lane. The ring road is 6 m wide, so its island has a radius
    // of 5 m.
    constexpr float kRing = 8.0F;
    constexpr float kRingWidth = 6.0F;
    constexpr float kIsland = kRing - (kRingWidth / 2.0F);
    const std::array<Vec2, 4> arms = ringArms(kRing);
    const CityMap map = smallRoundabout(kRing, kRingWidth);
    const Routes routes = routesFor(map);
    for (std::size_t i = 0; i < arms.size(); ++i) {
        REQUIRE(lanePath(routes, edgeBetween(map, arms[i], arms[(i + 1) % arms.size()])).size() ==
                1);
    }

    // From the south, a car can leave to the east (through one quarter of
    // the ring), the north (two) or the west (three). A single curve to the
    // north or the west would cut straight across the island. Every turn
    // stays outside the island and on the roads (it may round off the
    // corner where a street meets the ring), and passes near each quarter's
    // middle point.
    const RoadCover cover(map, 20.0F);
    const std::size_t in = edgeBetween(map, {0.0F, -100.0F}, arms[3]);
    std::vector<std::size_t> quarters; // how many quarters each way drives through
    for (const WayOn& way : routes.waysOn(in)) {
        CAPTURE(way.to);
        quarters.push_back(way.through.size());
        const std::vector<PathPoint> turn = turnPath(routes, in, way.to, way.through);
        checkPath(turn, kSpeedLimitStreet);
        for (const PathPoint& p : turn) {
            CHECK(lengthOf(p.point) > kIsland);
            CHECK(cover.outside(p.point) <= 1.0F); // like the city test below
        }
        for (const std::size_t lane : way.through) {
            const Vec2 middle = lanePath(routes, lane).front().point;
            float gap = kInf;
            for (const PathPoint& p : turn) {
                gap = std::min(gap, lengthOf(sub(p.point, middle)));
            }
            CHECK(gap <= kThroughGap);
        }
    }
    std::ranges::sort(quarters);
    CHECK(quarters == std::vector<std::size_t>{1, 2, 3});
}

TEST_CASE("a right turn past a short piece of road is one curve if it stays on the asphalt") {
    // From the west, the right turn into the south street drives through the
    // 3 m piece. The piece's middle point is on the one-way street's center
    // line. But the turn ends in the south street's right lane, west of that
    // street's center line. So a chain through the middle point would swing
    // out and back, and bend at about 2 m: too tight (see kMinChainRadius).
    const Vec2 west{-100.0F, 0.0F};
    const Vec2 south{3.0F, -100.0F};

    // Streets 6.5 m wide. The one curve passes about 2.9 m from the middle
    // point: farther than kThroughGap, but within kWideThroughGap. It stays
    // on the asphalt. So it is the turn.
    const CityMap wideMap = staggeredJunction(kStreetWidth);
    const Routes wide = routesFor(wideMap);
    const std::size_t in = edgeBetween(wideMap, west, {0.0F, 0.0F});
    const std::size_t piece = edgeBetween(wideMap, {0.0F, 0.0F}, {3.0F, 0.0F});
    const std::size_t out = edgeBetween(wideMap, {3.0F, 0.0F}, south);
    REQUIRE(lanePath(wide, piece).size() == 1);
    const auto way = std::ranges::find(wide.waysOn(in), out, &WayOn::to);
    REQUIRE(way != wide.waysOn(in).end());
    REQUIRE(way->through == std::vector<std::size_t>{piece});
    const std::vector<PathPoint> turn = turnPath(wide, in, out, way->through);
    checkPath(turn, kSpeedLimitStreet);
    const Vec2 middle = lanePath(wide, piece).front().point;
    float gap = kInf;
    float off = -kInf;
    for (const PathPoint& p : turn) {
        gap = std::min(gap, lengthOf(sub(p.point, middle)));
        off = std::max(off, wide.cover().outside(p.point));
    }
    CHECK(gap > kThroughGap);
    CHECK(gap <= kWideThroughGap);
    CHECK(off <= kMaxTurnOffRoad);

    // Streets 3 m wide. The one curve now cuts the corner about 0.8 m
    // outside the roads, past kMaxTurnOffRoad. So there is no right turn.
    // Straight on is still a way on.
    const CityMap narrowMap = staggeredJunction(3.0F);
    const Routes narrow = routesFor(narrowMap);
    const auto toEdge = [&](std::size_t edge) {
        return std::ranges::find(narrow.waysOn(in), edge, &WayOn::to) != narrow.waysOn(in).end();
    };
    CHECK_FALSE(toEdge(out));
    CHECK(toEdge(edgeBetween(narrowMap, {3.0F, 0.0F}, {100.0F, 0.0F})));
}

TEST_CASE("a left turn at a tiny roundabout never passes the island on the wrong side") {
    // A ring of radius 6.5 m, and a 5 m ring road. From the south, the way
    // west drives through three quarters of the ring: east, north, then
    // west. Its chain bends at about 3.9 m, tighter than kMinChainRadius.
    // The one curve turns straight to the west. It stays within 0.3 m of the
    // asphalt. But it passes the island on its south-west side, against the
    // traffic on that quarter of the ring. It strays about 10 m from the
    // lanes, past kWideThroughGap. So there is no way west.
    constexpr float kRing = 6.5F;
    const std::array<Vec2, 4> arms = ringArms(kRing);
    const CityMap map = smallRoundabout(kRing, 5.0F);
    const Routes routes = routesFor(map);
    const std::size_t in = edgeBetween(map, {0.0F, -100.0F}, arms[3]);
    std::vector<std::size_t> ways;
    for (const WayOn& way : routes.waysOn(in)) {
        ways.push_back(way.to);
    }
    std::ranges::sort(ways);
    // The ways east and north still go round the ring.
    std::vector<std::size_t> roundTheRing{edgeBetween(map, arms[0], {100.0F, 0.0F}),
                                          edgeBetween(map, arms[1], {0.0F, 100.0F})};
    std::ranges::sort(roundTheRing);
    CHECK(ways == roundTheRing);
}

TEST_CASE("a U-turn through a gap in a median is a way on only when the gap is wide enough") {
    // A divided road: a one-way road east along y = 0, and one west along
    // y = gap. A short one-way link at x = 100 crosses the median. Both its
    // ends are junctions, so it is a one-point lane.
    const auto divided = [](float gap) {
        CityMap map;
        const auto oneWay = [&map](Vec2 a, Vec2 b) {
            addRoad(map, {a, b}, kStreetWidth, "residential", true);
        };
        oneWay({0.0F, 0.0F}, {100.0F, 0.0F});   // edge 0
        oneWay({100.0F, 0.0F}, {200.0F, 0.0F}); // edge 1
        oneWay({200.0F, gap}, {100.0F, gap});   // edge 2
        oneWay({100.0F, gap}, {0.0F, gap});     // edge 3
        oneWay({100.0F, 0.0F}, {100.0F, gap});  // edge 4: the link
        return map;
    };
    // An 8 m gap. A single curve would turn back in a hairpin, far before
    // the gap. So the turn is a chain of two curves through the link's
    // middle point. Each bends at about 3 m: two tight bends in a row, too
    // tight for a car (see kMinChainRadius). So the only way on is straight.
    const CityMap narrowMap = divided(8.0F);
    const Routes narrow = routesFor(narrowMap);
    REQUIRE(lanePath(narrow, 4).size() == 1);
    REQUIRE(narrow.waysOn(0).size() == 1);
    CHECK(narrow.waysOn(0)[0].to == 1);

    // A 9.5 m gap. The chain bends at about 3.9 m. A car could drive it, but
    // it would swing too far off its lane. So it is still no way on.
    const CityMap middleMap = divided(9.5F);
    const Routes middle = routesFor(middleMap);
    REQUIRE(lanePath(middle, 4).size() == 1);
    REQUIRE(middle.waysOn(0).size() == 1);
    CHECK(middle.waysOn(0)[0].to == 1);

    // A 12 m gap. The chain bends at about 5.6 m, so the U-turn is a way on.
    // It passes right through the link's middle point, in the gap.
    const CityMap wideMap = divided(12.0F);
    const Routes wide = routesFor(wideMap);
    REQUIRE(lanePath(wide, 4).size() == 1);
    REQUIRE(wide.waysOn(0).size() == 2);
    CHECK(wide.waysOn(0)[0].to == 1);
    CHECK(wide.waysOn(0)[1].to == 3);
    CHECK(wide.waysOn(0)[1].through == std::vector<std::size_t>{4});
    const std::vector<PathPoint> uTurn = turnPath(wide, 0, 3, std::vector<std::size_t>{4});
    checkPath(uTurn, kSpeedLimitStreet);
    const auto atGap = [](const PathPoint& p) { return near(p.point, {100.0F, 6.0F}, 0.001F); };
    CHECK(std::ranges::any_of(uTurn, atGap));
}

TEST_CASE("two ways into the same lane are one way, through the fewest one-point lanes") {
    // A one-way road east to (0, 0), and one on east from (6, 0). Between
    // them, three short one-way links: two round a little diamond, through
    // (3, 3) and (3, -3), and one straight across. Each link is a one-point
    // lane. So three chains of one-point lanes lead from the first road to
    // the last. Each would make pickWayOn() pick the last road once more.
    CityMap map;
    const auto oneWay = [&map](Vec2 a, Vec2 b) {
        addRoad(map, {a, b}, kStreetWidth, "residential", true);
    };
    oneWay({-100.0F, 0.0F}, {0.0F, 0.0F}); // edge 0
    oneWay({0.0F, 0.0F}, {3.0F, 3.0F});    // edges 1 and 2: round the north
    oneWay({3.0F, 3.0F}, {6.0F, 0.0F});
    oneWay({0.0F, 0.0F}, {3.0F, -3.0F}); // edges 3 and 4: round the south
    oneWay({3.0F, -3.0F}, {6.0F, 0.0F});
    oneWay({6.0F, 0.0F}, {100.0F, 0.0F}); // edge 5
    oneWay({0.0F, 0.0F}, {6.0F, 0.0F});   // edge 6: straight across
    const Routes routes = routesFor(map);
    for (const std::size_t link : {1, 2, 3, 4, 6}) {
        REQUIRE(lanePath(routes, link).size() == 1);
    }
    REQUIRE(routes.waysOn(0).size() == 1);
    CHECK(routes.waysOn(0)[0].to == 5);
    CHECK(routes.waysOn(0)[0].through == std::vector<std::size_t>{6});
}

TEST_CASE("a road whose only way on runs through a one-point lane into a dead end is not usable") {
    // One-way roads. A runs east to J. A short link S runs back north-west
    // from J to K. From K, D runs east to a dead end, and E runs west into a
    // loop that comes back to K as G. S itself can turn into E. But from A,
    // that would be a U-turn far too tight. So A's only way on is through S
    // into D, which leads nowhere.
    //
    // A has the highest edge index, so the usable check looks at A before
    // it finds that D is a dead end. Taking D away must then check A again,
    // though A does not end where D starts: S lies between them.
    CityMap map;
    const Vec2 j{100.0F, 0.0F};
    const Vec2 k{96.0F, 4.0F};
    const Vec2 m{96.0F, 50.0F};
    const auto oneWay = [&map](std::vector<Vec2> points) {
        addRoad(map, std::move(points), kStreetWidth, "residential", true);
    };
    oneWay({k, {200.0F, 4.0F}});                                   // edge 0: D
    oneWay({j, k});                                                // edge 1: S
    oneWay({k, {0.0F, 4.0F}, {0.0F, 100.0F}, {96.0F, 100.0F}, m}); // edge 2: E
    oneWay({m, k});                                                // edge 3: G
    oneWay({{0.0F, 0.0F}, j});                                     // edge 4: A
    const Routes routes = routesFor(map);
    REQUIRE(lanePath(routes, 1).size() == 1);
    REQUIRE(routes.waysOn(4).size() == 1);
    CHECK(routes.waysOn(4)[0].to == 0);
    CHECK(routes.waysOn(4)[0].through == std::vector<std::size_t>{1});
    const auto sToE = [](const WayOn& way) { return way.to == 2 && way.through.empty(); };
    CHECK(std::ranges::any_of(routes.waysOn(1), sToE));

    CHECK(routes.usable(1)); // S, into the loop
    CHECK(routes.usable(2));
    CHECK(routes.usable(3));
    CHECK_FALSE(routes.usable(0)); // D, the dead end
    CHECK_FALSE(routes.usable(4)); // A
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
        const std::optional<std::size_t> next = pickNext(routes, fromSouth, rng);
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
            const std::optional<std::size_t> next = pickNext(routes, edge, rng);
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
            const std::optional<std::size_t> next = pickNext(routes, edge, rng);
            REQUIRE(next.has_value());
            CHECK(routes.usable(*next));
            CHECK(map.graph.edges[*next].from == map.graph.edges[edge].to);
            CHECK(map.roads[map.graph.edges[*next].road].kind != "service");
        }
    }
    // A car at the dead end has nowhere to go but back.
    CHECK_FALSE(pickNext(routes, edgeBetween(map, b, deadEnd), rng).has_value());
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
    CHECK(pickNext(routes, 0, rng) == std::optional<std::size_t>{1});
    CHECK(pickNext(routes, 1, rng) == std::optional<std::size_t>{0});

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
        CHECK(pickNext(twoWay, 0, rng) == std::optional<std::size_t>{onward});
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
    CHECK_FALSE(pickNext(routes, kNoSuchEdge, rng).has_value());
    CHECK_FALSE(pickNext(routes, bad, rng).has_value());
    CHECK(routes.outEdges(kNoSuchEdge).empty());
    CHECK(routes.setback(kNoSuchEdge) == 0.0F);

    // Two edges that do not meet make no turn.
    CHECK(turnPath(routes, edgeBetween(map, kSouth, kCenter), edgeBetween(map, kNorth, kEast))
              .empty());
    // A turn cannot drive "through" a lane with a real path, even when the
    // edges join up. It would skip that lane's path.
    const std::vector<std::size_t> realLane{edgeBetween(map, kCenter, kEast)};
    CHECK(turnPath(routes, edgeBetween(map, kSouth, kCenter), edgeBetween(map, kEast, kNorth),
                   realLane)
              .empty());
}

// A timing check for the real city. It is skipped by default, because it
// reads a big file and its time depends on the machine. Run it with:
//   haganav_tests --no-skip --test-case="*routes*whole city*"
// How many of the city's lane paths and turn paths run so close to a
// building or a wall that a car on them would touch it, with paths that know
// the solids (clearOfSolids()) and without. It is skipped by default, because
// it reads a big file. Run it with:
//   haganav_tests --no-skip --test-case="*close to a building*"
TEST_CASE("count the city's paths that run close to a building" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed);
    const CarSolidTest touchesSolid = [&solids](const TurnedBox& box) {
        return solids.overlapsBox(box, SolidFilter::CarBlockers);
    };

    // A path counts as "touching" when the car's own box touches a solid at
    // one of its points, and as "close" when that box with kSolidClearance
    // on every side does.
    struct Count {
        std::size_t paths = 0;
        std::size_t touching = 0;
        std::size_t close = 0;
    };
    const auto count = [&touchesSolid](Count& c, std::span<const PathPoint> path) {
        bool touching = false;
        bool close = false;
        for (std::size_t i = 0; i < path.size(); ++i) {
            const Vec2 along =
                sub(path[std::min(i + 1, path.size() - 1)].point, path[i == 0 ? 0 : i - 1].point);
            const float heading = std::atan2(along.y, along.x);
            touching = touching || touchesSolid({path[i].point, kCarHalfSize, heading});
            const Vec2 roomy{kCarHalfSize.x + kSolidClearance, kCarHalfSize.y + kSolidClearance};
            close = close || touchesSolid({path[i].point, roomy, heading});
        }
        ++c.paths;
        c.touching += touching ? 1 : 0;
        c.close += close ? 1 : 0;
    };
    const auto countAll = [&count](const Routes& routes, Count& lanes, Count& turns) {
        for (std::size_t e = 0; e < routes.edges().size(); ++e) {
            if (!routes.usable(e)) {
                continue;
            }
            count(lanes, lanePath(routes, e));
            for (const WayOn& way : routes.waysOn(e)) {
                if (routes.usable(way.to)) {
                    count(turns, turnPath(routes, e, way.to, way.through));
                }
            }
        }
    };
    Count blindLanes;
    Count blindTurns;
    countAll(Routes(map, buildLanes(map, parked, kCarHalfSize)), blindLanes, blindTurns);
    Count lanes;
    Count turns;
    countAll(Routes(map, buildLanes(map, parked, kCarHalfSize), touchesSolid), lanes, turns);
    MESSAGE("without the solids: of " << blindLanes.paths << " lane paths, " << blindLanes.touching
                                      << " touch and " << blindLanes.close << " come close; of "
                                      << blindTurns.paths << " turn paths, " << blindTurns.touching
                                      << " touch and " << blindTurns.close << " come close");
    MESSAGE("with them: " << lanes.touching << " lane paths touch and " << lanes.close
                          << " come close; " << turns.touching << " turn paths touch and "
                          << turns.close << " come close");
    CHECK(lanes.touching < blindLanes.touching);
    CHECK(lanes.close < blindLanes.close);
    CHECK(turns.touching <= blindTurns.touching);
    CHECK(turns.close <= blindTurns.close);
    // One one-point lane still touches, and so does the turn that starts at
    // it. No car drives them: a car only passes through such a lane, as a
    // part of a longer turn (see WayOn).
    CHECK(lanes.touching <= 1);
    CHECK(turns.touching <= 1);
}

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
    std::size_t throughTurns = 0; // turns through one-point lanes
    std::size_t onePointLanes = 0;
    std::size_t sharpTurns = 0; // turns of more than kNearUTurnDegrees
    // A turn must stay on the roads: it must not cut across a roundabout's
    // island or a block. So count the turns that go more than 1 m outside
    // every drivable road somewhere.
    const RoadCover cover(map, 20.0F);
    std::size_t offRoad = 0;    // turns more than 1 m outside every road
    std::size_t farOffRoad = 0; // turns more than 3 m outside every road
    float farthestOff = -kInf;  // the most any turn goes outside, in meters
    const auto pathsStart = std::chrono::steady_clock::now();
    for (std::size_t in = 0; in < edgeCount; ++in) {
        if (!routes.usable(in)) {
            continue;
        }
        const std::vector<PathPoint> inLane = lanePath(routes, in);
        checkPath(inLane, routes.lanes()[in].speedLimit);
        onePointLanes += inLane.size() == 1 ? 1 : 0;
        for (const WayOn& way : routes.waysOn(in)) {
            if (!routes.usable(way.to)) {
                continue;
            }
            CAPTURE(in);
            CAPTURE(way.to);
            const std::vector<PathPoint> turn = turnPath(routes, in, way.to, way.through);
            checkPath(turn, routes.lanes()[in].speedLimit);
            CHECK(near(turn.front().point, inLane.back().point, 0.001F));
            CHECK(near(turn.back().point, lanePath(routes, way.to).front().point, 0.001F));
            CHECK(lanePath(routes, way.to).size() >= 2);
            ++turns;
            throughTurns += way.through.empty() ? 0 : 1;
            if (turn.size() >= 3) {
                const Vec2 first = sub(turn[1].point, turn[0].point);
                const Vec2 last = sub(turn.back().point, turn[turn.size() - 2].point);
                const float turned =
                    std::abs(std::atan2((first.x * last.y) - (first.y * last.x), dot(first, last)));
                sharpTurns += turned > kNearUTurnDegrees * kRadiansPerDegree ? 1 : 0;
            }
            float off = -kInf;
            for (const PathPoint& p : turn) {
                off = std::max(off, cover.outside(p.point));
            }
            offRoad += off > 1.0F ? 1 : 0;
            farOffRoad += off > 3.0F ? 1 : 0;
            farthestOff = std::max(farthestOff, off);
        }
    }
    const double pathsMs =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pathsStart)
            .count();
    MESSAGE(turns << " turns between usable edges (" << throughTurns << " through one-point lanes, "
                  << sharpTurns << " sharper than " << kNearUTurnDegrees << " degrees), "
                  << onePointLanes
                  << " usable lanes too short to keep more than their middle point; all lane and "
                     "turn paths built in "
                  << pathsMs << " ms");
    MESSAGE(offRoad << " turns go more than 1 m outside every road, " << farOffRoad
                    << " more than 3 m; the farthest goes " << farthestOff << " m outside");
    CHECK(offRoad == 0);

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
        const std::optional<WayOn> way = pickWayOn(routes, edge, rng);
        REQUIRE(way.has_value());
        REQUIRE(routes.usable(way->to));
        for (const std::size_t next : way->through) {
            REQUIRE(routes.edges()[next].from == routes.edges()[edge].to);
            edge = next;
        }
        REQUIRE(routes.edges()[way->to].from == routes.edges()[edge].to);
        edge = way->to;
    }

    // Where a car can get to. Most usable lanes are in one strongly
    // connected set: a car on any of them can reach all the others. The one
    // car that leaves it must never get stuck in a small loop: every usable
    // lane leads back into the big set.
    const ReachReport reach = reachOf(routes);
    MESSAGE(reach.largestSet << " lanes in the largest strongly connected set, with "
                             << reach.throughLanes << " one-point lanes driven through inside it; "
                             << reach.cannotReachLargest << " usable lanes cannot reach it");
    CHECK(reach.cannotReachLargest == 0);

    // The lanes no car from the big set can get to. Each line says where the
    // lane starts and which street it is on, so a reader can find it.
    float lostLength = 0.0F;
    for (const std::size_t e : reach.lost) {
        const LaneTrim trim = routes.trim(e).value_or(LaneTrim{});
        lostLength += trim.end - trim.start;
        const Road& road = map.roads[routes.edges()[e].road];
        const Vec2 from = map.graph.nodes[routes.edges()[e].from];
        const Vec2 to = map.graph.nodes[routes.edges()[e].to];
        MESSAGE("lost lane " << e << " from (" << from.x << ", " << from.y << ") to (" << to.x
                             << ", " << to.y << "), " << trim.end - trim.start << " m, way "
                             << road.osmId << " '" << road.nameEn << "'");
    }
    MESSAGE(reach.lost.size() << " usable lanes (" << lostLength
                              << " m) cannot be reached from the largest set");
    // Each of these is behind a turn too tight for a car (see
    // kMinTurnRadius), often a sharp corner between two streets. A change to
    // the turns that cuts off more lanes fails here.
    CHECK(reach.lost.size() <= 31);
}
