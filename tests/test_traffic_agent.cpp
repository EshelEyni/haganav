#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/spawn.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/detour.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"
#include "core/traffic/traffic.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kPi = std::numbers::pi_v<float>;

int stepsFor(float seconds) {
    return static_cast<int>(std::lround(seconds / kStep));
}

// --- A grid city ----------------------------------------------------------------
// 4 x 4 blocks, so 5 x 5 nodes, 80 m apart. Node (i, j) stands at
// (80 i, 80 j) and has the index j * 5 + i. Each block side is one two-way
// residential street. So the inner nodes are 4-way junctions, the nodes on
// the rim are T junctions, and the 4 corners are bends.
constexpr std::size_t kGridNodes = 5; // on each side
constexpr float kBlock = 80.0F;       // meters
constexpr float kStreetWidth = 6.5F;  // meters, a residential street

// A straight two-way street between two nodes: one edge each way.
void addStreet(CityMap& map, std::size_t from, std::size_t to) {
    Road road;
    road.kind = "residential";
    road.drivable = true;
    road.width = kStreetWidth;
    road.points = {map.graph.nodes[from], map.graph.nodes[to]};
    const float length = lengthOf(sub(road.points[1], road.points[0]));
    map.graph.edges.push_back({from, to, length, map.roads.size()});
    map.graph.edges.push_back({to, from, length, map.roads.size()});
    map.roads.push_back(std::move(road));
}

CityMap gridCity() {
    CityMap map;
    for (std::size_t j = 0; j < kGridNodes; ++j) {
        for (std::size_t i = 0; i < kGridNodes; ++i) {
            map.graph.nodes.push_back(
                {kBlock * static_cast<float>(i), kBlock * static_cast<float>(j)});
        }
    }
    for (std::size_t j = 0; j < kGridNodes; ++j) {
        for (std::size_t i = 0; i < kGridNodes; ++i) {
            const std::size_t node = (j * kGridNodes) + i;
            if (i + 1 < kGridNodes) {
                addStreet(map, node, node + 1); // east
            }
            if (j + 1 < kGridNodes) {
                addStreet(map, node, node + kGridNodes); // north
            }
        }
    }
    return map;
}

Routes routesFor(const CityMap& map) {
    return {map, buildLanes(map, {}, kCarHalfSize)};
}

std::size_t edgeBetween(const CityMap& map, std::size_t from, std::size_t to) {
    for (std::size_t e = 0; e < map.graph.edges.size(); ++e) {
        if (map.graph.edges[e].from == from && map.graph.edges[e].to == to) {
            return e;
        }
    }
    FAIL("no such edge");
    return 0;
}

// Where the cars start: on the street from node (1, 1) east to node (2, 1),
// 20 m along its lane.
constexpr std::size_t kStartFrom = 6;
constexpr std::size_t kStartTo = 7;
constexpr float kStartStation = 20.0F; // meters

// --- The test car ---------------------------------------------------------------

// A car on open ground. Each step calls stepCarMotion(), then moves and
// turns the car by the result, the way Box2D would. There is no Box2D here,
// so nothing can get in the way.
struct TestCar {
    CarMotion motion;
    Vec2 position;

    void step(DriveInput input) {
        motion = stepCarMotion(motion, input, true, kStep);
        position = add(position, scaled(motion.velocity, kStep));
        motion.heading += motion.turnRate * kStep;
    }
    [[nodiscard]] float speed() const { return lengthOf(motion.velocity); }
};

// A car at rest on the edge's lane, `station` meters along it, facing
// along it. That is how the world places a new traffic car.
TestCar carOnLane(const Routes& routes, std::size_t edge, float station) {
    const std::vector<Vec2>& points = routes.lanes()[edge].points;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const Vec2 step = sub(points[i], points[i - 1]);
        const float length = lengthOf(step);
        if (station <= length || i + 1 == points.size()) {
            TestCar car;
            car.position = lerp(points[i - 1], points[i], station / length);
            car.motion.heading = std::atan2(step.y, step.x);
            return car;
        }
        station -= length;
    }
    FAIL("the lane has no segment");
    return {};
}

// A car at rest on the agent's path, at its spot, facing along the path.
// On a lane with a sharp corner, the path rounds the corner off. A car that
// stood right on the corner of the lane itself would stand off its path,
// facing the wrong way.
TestCar carOnPath(const TrafficAgent& agent) {
    TestCar car;
    car.position = pointAlongPath(agent.path, agent.along);
    const Vec2 direction = sub(pointAlongPath(agent.path, agent.along + 0.5F),
                               pointAlongPath(agent.path, agent.along - 0.5F));
    car.motion.heading = std::atan2(direction.y, direction.x);
    return car;
}

// What a long drive saw. Each "worst" is over every step.
struct DriveRecord {
    std::vector<std::size_t> edges; // every edge the car followed, in order
    int junctions = 0;              // junctions passed: nodes with 3 or more ways out
    int bends = 0;                  // corners of the grid passed: nodes with 2 ways out
    int badMoves = 0; // a next edge that turns back, or does not start where the last one ends
    bool stranded = false;
    float worstError = 0.0F;         // the sideways error anywhere
    float worstStraightError = 0.0F; // on lanes, more than 10 m from both of their turns
    float worstOverCap = -kInf;      // the car's speed minus the path's cap at the car
    float widestGap = 0.0F;          // between two neighbor points of the window
    float shortestAhead = kInf;      // how far the window reaches ahead of the car
    float longestBehind = 0.0F;      // how far it reaches behind the car
};

// One AI car drives the grid for `seconds`, from the start spot.
DriveRecord drive(const CityMap& map, const Routes& routes, std::uint32_t seed, float seconds) {
    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    TrafficAgent agent = startAgent(routes, start, kStartStation, seed);
    TestCar car = carOnLane(routes, start, kStartStation);
    DriveRecord record;
    record.edges.push_back(agent.edge);
    std::vector<PathPoint> lane = lanePath(routes, agent.edge); // the lane of agent.edge
    for (int i = 0; i < stepsFor(seconds); ++i) {
        const DriveInput input = stepAgent(agent, routes, car.motion, car.position, kInf);
        if (agent.stranded) {
            record.stranded = true; // the agent gave up: its window stays as it was
            break;
        }

        // A new edge: it must go on from the last one, never back along it.
        const std::size_t last = record.edges.back();
        if (agent.edge != last) {
            const RoadEdge& next = map.graph.edges[agent.edge];
            if (next.from != map.graph.edges[last].to || routes.reverseOf(last) == agent.edge) {
                ++record.badMoves;
            }
            const std::size_t waysOut = routes.outEdges(next.from).size();
            record.junctions += waysOut >= 3 ? 1 : 0;
            record.bends += waysOut == 2 ? 1 : 0;
            record.edges.push_back(agent.edge);
            lane = lanePath(routes, agent.edge);
        }

        // The window, and where the car is on it.
        const std::optional<PathProjection> here = closestOnPath(agent.path, car.position);
        REQUIRE(here);
        record.shortestAhead =
            std::min(record.shortestAhead, pathLength(agent.path) - here->distance);
        record.longestBehind = std::max(record.longestBehind, here->distance);
        for (std::size_t k = 1; k < agent.path.size(); ++k) {
            const float gap = lengthOf(sub(agent.path[k].point, agent.path[k - 1].point));
            record.widestGap = std::max(record.widestGap, gap);
        }
        record.worstOverCap = std::max(record.worstOverCap, car.speed() - here->maxSpeed);
        const float error = std::abs(agent.lateralError);
        record.worstError = std::max(record.worstError, error);
        // A lane path runs from the end of one turn to the start of the
        // next. "More than 10 m from a junction" counts along it, from both
        // ends. While the car is on a turn, `edge` is still the lane before
        // it, so the car is past that lane's end and does not count.
        const std::optional<PathProjection> onLane = closestOnPath(lane, car.position);
        if (onLane && onLane->distance > 10.0F && onLane->distance < pathLength(lane) - 10.0F) {
            record.worstStraightError = std::max(record.worstStraightError, error);
        }

        car.step(input);
    }
    return record;
}

void checkHeldStop(DriveInput input) {
    CHECK(input.throttle == 1.0F);
    CHECK(input.brake == 1.0F);
    CHECK(input.steer == 0.0F);
    CHECK(input.handbrake == 0.0F);
}

} // namespace

TEST_CASE("an AI car drives a grid city for 180 s: through junctions, on its lane, under the "
          "caps") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    // Seed 25 passes junctions and corners. A corner is the tightest turn on
    // the grid.
    const DriveRecord record = drive(map, routes, 25, 180.0F);
    MESSAGE(record.edges.size() << " edges, " << record.junctions << " junctions, " << record.bends
                                << " corners; worst error " << record.worstError << " m ("
                                << record.worstStraightError
                                << " m more than 10 m from a turn); worst speed over the cap "
                                << record.worstOverCap << " m/s; window from "
                                << record.longestBehind << " m behind to " << record.shortestAhead
                                << " m ahead, widest gap " << record.widestGap << " m");
    CHECK(record.junctions >= 10);
    CHECK(record.bends >= 1);
    CHECK(record.badMoves == 0);
    CHECK_FALSE(record.stranded);
    CHECK(record.worstStraightError < 0.2F);
    CHECK(record.worstError < 0.8F);
    CHECK(record.worstOverCap <= 0.5F);
    CHECK(record.widestGap <= 1.05F);
    CHECK(record.shortestAhead >= kMinWindowAhead);
    CHECK(record.longestBehind <= kWindowBehind + 0.01F);
}

TEST_CASE("the same seed gives the same route, and another seed another route") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    const std::vector<std::size_t> first = drive(map, routes, 21, 60.0F).edges;
    CHECK(first.size() >= 5);
    CHECK(drive(map, routes, 21, 60.0F).edges == first);
    CHECK(drive(map, routes, 22, 60.0F).edges != first);
}

TEST_CASE("growWindow shows more of the same route, and never less") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    const auto ahead = [](const TrafficAgent& agent) {
        return pathLength(agent.path) - agent.along;
    };
    TrafficAgent grown = startAgent(routes, start, kStartStation, 7);
    const std::size_t before = grown.path.size();
    growWindow(grown, routes, 10.0F); // it reaches farther already
    CHECK(grown.path.size() == before);
    growWindow(grown, routes, 300.0F);
    CHECK(ahead(grown) >= 300.0F);

    // A second car with the same seed grows its window bit by bit. It picks
    // the same lanes.
    TrafficAgent slow = startAgent(routes, start, kStartStation, 7);
    while (ahead(slow) < 300.0F) {
        growWindow(slow, routes, ahead(slow) + 1.0F);
    }
    REQUIRE(slow.lanesAhead.size() == grown.lanesAhead.size());
    for (std::size_t k = 0; k < slow.lanesAhead.size(); ++k) {
        CHECK(slow.lanesAhead[k].edge == grown.lanesAhead[k].edge);
    }
}

TEST_CASE("a car stops for the caller's stop, and is not stranded there") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    TrafficAgent agent = startAgent(routes, start, kStartStation, 1);
    TestCar car = carOnLane(routes, start, kStartStation);
    // A stop line 30 m ahead of the front bumper. The lane runs east.
    const float stopX = car.position.x + kCarHalfSize.x + 30.0F;
    for (int i = 0; i < stepsFor(20.0F); ++i) {
        const float gap = stopX - (car.position.x + kCarHalfSize.x);
        car.step(stepAgent(agent, routes, car.motion, car.position, gap));
    }
    const float gap = stopX - (car.position.x + kCarHalfSize.x);
    CHECK(gap >= 0.0F);
    CHECK(gap <= 1.0F);
    CHECK(car.speed() < 0.01F);
    CHECK_FALSE(agent.stranded);
}

TEST_CASE("a car moved 3 m sideways is stranded, and holds both pedals from then on") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    TrafficAgent agent = startAgent(routes, start, kStartStation, 1);
    TestCar car = carOnLane(routes, start, kStartStation);
    for (int i = 0; i < stepsFor(3.0F); ++i) {
        car.step(stepAgent(agent, routes, car.motion, car.position, kInf));
    }
    REQUIRE_FALSE(agent.stranded);
    CHECK(agent.strandCause == StrandCause::None);

    // Something shoves the car 3 m to its left.
    const Vec2 left{-std::sin(car.motion.heading), std::cos(car.motion.heading)};
    const Vec2 onLane = car.position;
    checkHeldStop(stepAgent(agent, routes, car.motion, add(onLane, scaled(left, 3.0F)), kInf));
    CHECK(agent.stranded);
    CHECK(agent.strandCause == StrandCause::OffPath);
    CHECK(agent.lateralError == doctest::Approx(3.0F).epsilon(0.05));
    // Back on its lane, it still holds.
    checkHeldStop(stepAgent(agent, routes, car.motion, onLane, kInf));
}

TEST_CASE("a car that gives up its detour gets its own lane back") {
    // The agent takes a path moved 2 m to the left, drives some of it, and
    // gives it up halfway (#242).
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    TrafficAgent agent = startAgent(routes, start, kStartStation, 1);
    TestCar car = carOnLane(routes, start, kStartStation);
    const float laneY = car.position.y; // the lane runs east
    const float from = agent.along;
    const OffsetShape shape{.start = from,
                            .riseEnd = from + 10.0F,
                            .offset = 2.0F,
                            .fallStart = from + 40.0F,
                            .end = from + 50.0F};
    takeDetour(agent, offsetPath(agent.path, shape), shape.end);
    REQUIRE(agent.detourEnd);
    CHECK(agent.lane.size() == agent.path.size());

    SUBCASE("halfway, it is stranded beside its lane") {
        // Long enough to drop points behind the car, and to add some ahead.
        while (car.position.x < (kBlock + kStartStation + 25.0F)) {
            car.step(stepAgent(agent, routes, car.motion, car.position, kInf));
            REQUIRE_FALSE(agent.stranded);
        }
        REQUIRE(agent.detourEnd);
        CHECK(car.position.y - laneY == doctest::Approx(2.0F).epsilon(0.1));
        const std::vector<PathPoint> moved = agent.path;

        leaveDetour(agent, car.position);
        CHECK(agent.stranded);
        CHECK(agent.strandCause == StrandCause::GaveUp);
        CHECK_FALSE(agent.detourEnd);
        CHECK(agent.lane.empty());
        // Its spot is measured from the lane now: beside the car, 2 m off.
        const Vec2 spot = pointAlongPath(agent.path, agent.along);
        CHECK(spot.x == doctest::Approx(car.position.x).epsilon(0.001));
        CHECK(spot.y == doctest::Approx(laneY).epsilon(0.001));
        CHECK(agent.lateralError == doctest::Approx(2.0F).epsilon(0.1));
        // The window ends where it ended before, with no gap in it.
        REQUIRE(agent.path.size() == moved.size());
        CHECK(agent.path.back().point.x == moved.back().point.x);
        CHECK(agent.path.back().point.y == moved.back().point.y);
        for (std::size_t k = 1; k < agent.path.size(); ++k) {
            CHECK(lengthOf(sub(agent.path[k].point, agent.path[k - 1].point)) <= 1.05F);
        }
    }
    SUBCASE("past its end, there is nothing left to give up") {
        for (int i = 0; i < stepsFor(30.0F) && agent.detourEnd; ++i) {
            car.step(stepAgent(agent, routes, car.motion, car.position, kInf));
        }
        REQUIRE_FALSE(agent.detourEnd);
        CHECK(agent.lane.empty());
        leaveDetour(agent, car.position);
        CHECK_FALSE(agent.stranded);
    }
}

TEST_CASE("a car whose nose turns more than 60 degrees from its path is stranded") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    TestCar car = carOnLane(routes, start, kStartStation);
    const auto causeAt = [&](float degrees) {
        TrafficAgent agent = startAgent(routes, start, kStartStation, 1);
        CarMotion turned = car.motion;
        turned.heading += degrees * kPi / 180.0F;
        (void)stepAgent(agent, routes, turned, car.position, kInf);
        CHECK(agent.stranded == (agent.strandCause != StrandCause::None));
        return agent.strandCause;
    };
    CHECK(causeAt(45.0F) == StrandCause::None);
    CHECK(causeAt(-45.0F) == StrandCause::None);
    CHECK(causeAt(90.0F) == StrandCause::TurnedAway);
    CHECK(causeAt(-75.0F) == StrandCause::TurnedAway);
}

TEST_CASE("on a single road with no way on, the car stops before its end and is stranded") {
    // One 150 m street with a dead end at each end. The edge east has no
    // way on but back, so it is not usable. A car can still start on it.
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {150.0F, 0.0F}};
    addStreet(map, 0, 1);
    const Routes routes = routesFor(map);
    const std::size_t edge = edgeBetween(map, 0, 1);
    REQUIRE_FALSE(routes.usable(edge));
    TrafficAgent agent = startAgent(routes, edge, 10.0F, 3);
    TestCar car = carOnLane(routes, edge, 10.0F);

    // A dead end has no setback, so the lane path ends at x = 150.
    const float end = 150.0F;
    float fastest = 0.0F;
    float farthestBumper = 0.0F;
    float speedWhenStranded = -1.0F;
    DriveInput input;
    for (int i = 0; i < stepsFor(40.0F); ++i) {
        input = stepAgent(agent, routes, car.motion, car.position, kInf);
        if (agent.stranded && speedWhenStranded < 0.0F) {
            speedWhenStranded = car.speed();
        }
        car.step(input);
        fastest = std::max(fastest, car.speed());
        farthestBumper = std::max(farthestBumper, car.position.x + kCarHalfSize.x);
    }
    MESSAGE("fastest " << fastest << " m/s; the front bumper stopped " << end - farthestBumper
                       << " m before the end");
    CHECK(fastest > kSpeedLimitStreet - 0.5F); // it really drove
    CHECK(agent.pathEnds);
    CHECK(agent.stranded);
    CHECK(agent.strandCause == StrandCause::DeadEnd);
    CHECK(speedWhenStranded >= 0.0F);
    CHECK(speedWhenStranded <= kCarStopSpeed);
    CHECK(farthestBumper < end);
    CHECK(farthestBumper > end - kStrandedEndGap);
    checkHeldStop(input);
}

TEST_CASE("a window that loops back past the car does not pull the car's spot a lap ahead") {
    // A one-way street from the west into J, and a small one-way block
    // after it: J, K, L, M, and back to J. Every node has just one way on,
    // so the route goes round and round the block. Its 16 m sides leave
    // 3 m lanes between the 6.5 m setbacks.
    CityMap map;
    map.graph.nodes = {{-100.0F, 0.0F}, {0.0F, 0.0F}, {16.0F, 0.0F}, {16.0F, 16.0F}, {0.0F, 16.0F}};
    constexpr std::size_t kW = 0;
    constexpr std::size_t kJ = 1;
    constexpr std::size_t kK = 2;
    constexpr std::size_t kL = 3;
    constexpr std::size_t kM = 4;
    const std::array<std::pair<std::size_t, std::size_t>, 5> streets{
        {{kW, kJ}, {kJ, kK}, {kK, kL}, {kL, kM}, {kM, kJ}}};
    for (const auto& [from, to] : streets) {
        Road road;
        road.kind = "residential";
        road.drivable = true;
        road.oneway = true; // its lane runs down the middle
        road.width = kStreetWidth;
        road.points = {map.graph.nodes[from], map.graph.nodes[to]};
        map.graph.edges.push_back(
            {from, to, lengthOf(sub(road.points[1], road.points[0])), map.roads.size()});
        map.roads.push_back(std::move(road));
    }
    const Routes routes = routesFor(map);
    REQUIRE(routes.setback(kJ) == doctest::Approx(kMinJunctionSetback));
    const std::size_t fromWest = edgeBetween(map, kW, kJ);
    const std::size_t toK = edgeBetween(map, kJ, kK);

    // The car starts at the end of its lane, 6.5 m before J, and drives
    // east along y = 0 through J, to x = 4.9. The window runs a lap round
    // the block and back into J. That later turn comes in from the north
    // and meets the car's line where the lane to K starts, at (6.5, 0).
    TrafficAgent agent = startAgent(routes, fromWest, 100.0F, 1);
    CarMotion motion;
    motion.velocity = {6.0F, 0.0F}; // east at 6 m/s: 0.1 m a step
    for (int i = 1; i <= 114; ++i) {
        const float x = -6.5F + (0.1F * static_cast<float>(i));
        (void)stepAgent(agent, routes, motion, {x, 0.0F}, kInf);
        REQUIRE_FALSE(agent.stranded);
    }
    REQUIRE(agent.edge == fromWest); // still on the straight turn through J
    REQUIRE(agent.lanesAhead.size() >= 5);

    // Now the car drifts a little to its left, onto a point of the later
    // turn, 1.5 m before that turn ends. That point is 0.17 m from the
    // car's own line, and right on the later pass.
    const std::vector<PathPoint> later = turnPath(routes, edgeBetween(map, kM, kJ), toK);
    const Vec2 onLater = pointAlongPath(later, pathLength(later) - 1.5F);
    (void)stepAgent(agent, routes, motion, onLater, kInf);
    MESSAGE("the car is " << agent.lateralError << " m left of its line");

    // The car is still on its own pass, a little to the left.
    CHECK_FALSE(agent.stranded);
    CHECK(agent.edge == fromWest);
    CHECK(agent.lanesAhead.front().edge == toK);
    CHECK(agent.lateralError == doctest::Approx(onLater.y).epsilon(0.01));
    const Vec2 spot = pointAlongPath(agent.path, agent.along);
    CHECK(spot.x == doctest::Approx(onLater.x).epsilon(0.01));
    CHECK(spot.y == doctest::Approx(0.0F).epsilon(0.01));
}

TEST_CASE("a car drives through a lane too short for its own path, on one curve") {
    // A one-way loop: east along y = 0 to J, 4 m north to K, east along
    // y = 4, then back round the outside to the start. J and K are sharp
    // bends, so each has a 6.5 m setback. That leaves the 4 m street from J
    // to K with only its middle point.
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {100.0F, 0.0F}, {100.0F, 4.0F}, {200.0F, 4.0F}};
    constexpr std::size_t kStart = 0;
    constexpr std::size_t kJ = 1;
    constexpr std::size_t kK = 2;
    constexpr std::size_t kEnd = 3;
    const std::array<std::vector<Vec2>, 4> streets{{
        {map.graph.nodes[kStart], map.graph.nodes[kJ]},
        {map.graph.nodes[kJ], map.graph.nodes[kK]},
        {map.graph.nodes[kK], map.graph.nodes[kEnd]},
        {map.graph.nodes[kEnd], {200.0F, 100.0F}, {0.0F, 100.0F}, map.graph.nodes[kStart]},
    }};
    const std::array<std::pair<std::size_t, std::size_t>, 4> ends{
        {{kStart, kJ}, {kJ, kK}, {kK, kEnd}, {kEnd, kStart}}};
    for (std::size_t i = 0; i < streets.size(); ++i) {
        Road road;
        road.kind = "residential";
        road.drivable = true;
        road.oneway = true; // its lane runs down the middle
        road.width = kStreetWidth;
        road.points = streets[i];
        float length = 0.0F;
        for (std::size_t k = 1; k < road.points.size(); ++k) {
            length += lengthOf(sub(road.points[k], road.points[k - 1]));
        }
        map.graph.edges.push_back({ends[i].first, ends[i].second, length, map.roads.size()});
        map.roads.push_back(std::move(road));
    }
    const Routes routes = routesFor(map);
    const std::size_t toJ = edgeBetween(map, kStart, kJ);
    const std::size_t jToK = edgeBetween(map, kJ, kK);
    const std::size_t fromK = edgeBetween(map, kK, kEnd);
    REQUIRE(lanePath(routes, jToK).size() == 1);
    REQUIRE(routes.waysOn(toJ).size() == 1);
    CHECK(routes.waysOn(toJ)[0].to == fromK);
    CHECK(routes.waysOn(toJ)[0].through == std::vector<std::size_t>{jToK});

    // The car follows the loop for 120 s. A lap is 600 m and takes about
    // 70 s, so the car passes the short street twice. Its edge goes through
    // the short street each time, in order. The edge steps on to the short
    // street in the middle of the turn, near that street's middle point at
    // (100, 2). The turn itself starts 6.5 m before J and ends 6.5 m after K.
    TrafficAgent agent = startAgent(routes, toJ, 20.0F, 1);
    TestCar car = carOnLane(routes, toJ, 20.0F);
    std::vector<std::size_t> edges{agent.edge};
    float worstError = 0.0F;
    for (int i = 0; i < stepsFor(120.0F); ++i) {
        car.step(stepAgent(agent, routes, car.motion, car.position, kInf));
        REQUIRE_FALSE(agent.stranded);
        worstError = std::max(worstError, std::abs(agent.lateralError));
        if (agent.edge == jToK && edges.back() != jToK) {
            CHECK(car.position.x > 98.0F);
            CHECK(car.position.x < 102.0F);
        }
        if (agent.edge != edges.back()) {
            edges.push_back(agent.edge);
        }
    }
    MESSAGE(edges.size() << " edges, worst error " << worstError << " m");
    CHECK(std::ranges::count(edges, jToK) >= 2);
    for (std::size_t i = 1; i < edges.size(); ++i) {
        CHECK(map.graph.edges[edges[i]].from == map.graph.edges[edges[i - 1]].to);
    }
    CHECK(worstError < 0.8F);
}

// --- A sharp bend of a narrow street, next to a building (#260) -----------------

namespace {

// A 6.5 m street runs 60 m east to a corner at (0, 0), and then 60 m south.
// A car parks on its left side, so its open part is 4.5 m wide. The lane
// east and then south keeps to the right half of that, 1.125 m from the
// right curb. A building fills the inside of the bend, right up to both
// right curbs. So its corner stands at the inner corner of the road.
struct NarrowBend {
    CityMap map;
    std::vector<ParkedCar> parked;
    CollisionMap solids{{-200.0F, -200.0F}, {200.0F, 200.0F}};
    std::size_t edge = 0; // east, then south
};

NarrowBend narrowBend() {
    constexpr float kCurb = kStreetWidth / 2.0F;
    NarrowBend bend;
    Road road;
    road.kind = "residential";
    road.drivable = true;
    road.width = kStreetWidth;
    road.points = {{-60.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, -60.0F}};
    bend.map.graph.nodes = {road.points.front(), road.points.back()};
    bend.map.graph.edges = {{0, 1, 120.0F, 0}, {1, 0, 120.0F, 0}};
    bend.map.roads.push_back(std::move(road));
    // Only the side counts for the lanes, so one car far from the bend does.
    bend.parked.push_back(
        {.center = {-50.0F, kCurb - 1.0F}, .heading = 0.0F, .look = 0, .road = 0, .side = 1.0F});
    const std::array<Vec2, 4> building{
        {{-40.0F, -40.0F}, {-kCurb, -40.0F}, {-kCurb, -kCurb}, {-40.0F, -kCurb}}};
    bend.solids.addPolygon(building);
    return bend;
}

// What one car saw on its way round the bend.
struct BendDrive {
    int touchSteps = 0; // steps that ended with the car's box touching the building
    bool stranded = false;
    bool rounded = false; // it got 30 m down the street south
    float worstError = 0.0F;
};

// One AI car starts 10 m along the lane east and drives round the bend,
// until it is 30 m down the street south.
BendDrive driveNarrowBend(const NarrowBend& bend, const Routes& routes) {
    TrafficAgent agent = startAgent(routes, bend.edge, 10.0F, 1);
    TestCar car = carOnPath(agent);
    BendDrive drive;
    for (int i = 0; i < stepsFor(40.0F) && !drive.rounded; ++i) {
        car.step(stepAgent(agent, routes, car.motion, car.position, kInf));
        if (agent.stranded) {
            drive.stranded = true;
            break;
        }
        const TurnedBox box{car.position, kCarHalfSize, car.motion.heading};
        drive.touchSteps += bend.solids.overlapsBox(box, SolidFilter::CarBlockers) ? 1 : 0;
        drive.worstError = std::max(drive.worstError, std::abs(agent.lateralError));
        drive.rounded = car.position.y < -30.0F;
    }
    return drive;
}

} // namespace

TEST_CASE("an AI car rounds a sharp bend of a narrow street without touching the building inside "
          "it") {
    const NarrowBend bend = narrowBend();
    const CollisionMap& solids = bend.solids;
    const Routes routes(bend.map, buildLanes(bend.map, bend.parked, kCarHalfSize),
                        [&solids](const TurnedBox& box) {
                            return solids.overlapsBox(box, SolidFilter::CarBlockers);
                        });
    const BendDrive drive = driveNarrowBend(bend, routes);
    MESSAGE("with the solid test: " << drive.touchSteps << " steps touch the building, worst error "
                                    << drive.worstError << " m");
    CHECK_FALSE(drive.stranded);
    CHECK(drive.rounded);
    CHECK(drive.touchSteps == 0);
    CHECK(drive.worstError < kMaxLaneError);

    // The same car on paths that do not know the building. The lane runs
    // 1.125 m from the curb, and its rounded corner cuts in toward the
    // building. So the car scrapes it.
    const Routes blind(bend.map, buildLanes(bend.map, bend.parked, kCarHalfSize));
    const BendDrive scrape = driveNarrowBend(bend, blind);
    MESSAGE("without it: " << scrape.touchSteps << " steps touch the building, worst error "
                           << scrape.worstError << " m");
    CHECK(scrape.touchSteps > 0);
}

TEST_CASE("an edge with no lane, or a car that is not a number, gives a stranded agent") {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    constexpr std::size_t kNoSuchEdge = 999;
    TrafficAgent lost = startAgent(routes, kNoSuchEdge, 0.0F, 1);
    CHECK(lost.stranded);
    CHECK(lost.strandCause == StrandCause::BadInput);
    CHECK(lost.path.empty());
    checkHeldStop(stepAgent(lost, routes, {}, {}, kInf));

    const std::size_t start = edgeBetween(map, kStartFrom, kStartTo);
    TrafficAgent agent = startAgent(routes, start, kStartStation, 1);
    const TestCar car = carOnLane(routes, start, kStartStation);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    checkHeldStop(stepAgent(agent, routes, car.motion, {nan, 0.0F}, kInf));
    CHECK(agent.stranded);
    CHECK(agent.strandCause == StrandCause::BadInput);
}

// --- The whole city ---------------------------------------------------------------

namespace {

// The Rosh HaAyin map and its routes, for the long city tests below.
struct CityRoutes {
    CityMap map;
    Routes routes;
};

std::optional<CityRoutes> loadCityRoutes() {
    MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." / ".." /
                                       "data" / "rosh-haayin.json");
    if (!loaded.map) {
        return std::nullopt;
    }
    CityMap map = std::move(*loaded.map);
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    // The same parked cars as in the game: they move the lanes.
    const ParkingRules rules{.start = findSpawnPoint(map, solids, {0.0F, 0.0F})};
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed, rules);
    Routes routes(map, buildLanes(map, parked, kCarHalfSize));
    return CityRoutes{.map = std::move(map), .routes = std::move(routes)};
}

// A place is a turn: the edge the car came from, and the edge it turns
// into. A car on the turn, or less than 10 m into the next lane, is at that
// turn. A car farther along its lane is at the turn ahead.
using Turn = std::pair<std::size_t, std::size_t>;

// The farthest one car got from its lane, and where.
struct WorstError {
    float error = 0.0F; // meters
    std::size_t startEdge = 0;
    Turn turn{};
};

// What one AI car on every usable lane saw.
struct CityDriveReport {
    int agents = 0;
    std::array<int, 5> byCause{}; // indexed by StrandCause
    std::map<Turn, int> strandsAt;
    std::map<Turn, int> drivenThrough;
    // Each car's own worst sideways error, worst first.
    std::vector<WorstError> worstErrors;
};

// One AI car on every usable lane drives `seconds` on open ground, like the
// grid tests. Each starts at rest, `startShare` of the way along its lane
// path. The car from edge e has the seed e + 1 + seedOffset.
CityDriveReport driveWholeCity(const Routes& routes, float seconds, std::uint32_t seedOffset,
                               float startShare) {
    CityDriveReport report;
    for (std::size_t e = 0; e < routes.edges().size(); ++e) {
        const std::optional<LaneTrim> trim = routes.trim(e);
        if (!routes.usable(e) || !trim) {
            continue;
        }
        const float station = trim->start + ((trim->end - trim->start) * startShare);
        TrafficAgent agent =
            startAgent(routes, e, station, static_cast<std::uint32_t>(e + 1) + seedOffset);
        TestCar car = carOnPath(agent);
        ++report.agents;
        std::size_t cameFrom = e; // the edge before agent.edge, or e at the start
        float laneStart = -kInf;  // where agent.edge's lane path starts, in meters driven
        float driven = 0.0F;
        WorstError worst{.error = 0.0F, .startEdge = e, .turn = {e, e}};
        const auto placeNow = [&] {
            const bool justTurned = driven - laneStart < 10.0F && cameFrom != agent.edge;
            const std::size_t ahead =
                agent.lanesAhead.empty() ? agent.edge : agent.lanesAhead.front().edge;
            return justTurned ? Turn{cameFrom, agent.edge} : Turn{agent.edge, ahead};
        };
        for (int i = 0; i < stepsFor(seconds); ++i) {
            const std::size_t edge = agent.edge;
            const DriveInput input = stepAgent(agent, routes, car.motion, car.position, kInf);
            if (agent.stranded) {
                ++report.byCause.at(static_cast<std::size_t>(agent.strandCause));
                ++report.strandsAt[placeNow()];
                break;
            }
            if (agent.edge != edge) {
                ++report.drivenThrough[{edge, agent.edge}];
                cameFrom = edge;
                laneStart = driven;
            }
            // The same sideways error the world checks against kMaxLaneError.
            if (std::abs(agent.lateralError) > worst.error) {
                worst.error = std::abs(agent.lateralError);
                worst.turn = placeNow();
            }
            car.step(input);
            driven += car.speed() * kStep;
        }
        report.worstErrors.push_back(worst);
    }
    std::ranges::stable_sort(report.worstErrors, std::ranges::greater{}, &WorstError::error);
    return report;
}

// Prints the report, and checks that no car strands and none goes farther
// from its lane than the world allows.
void checkCityDrive(const CityMap& map, const Routes& routes, const CityDriveReport& report) {
    int stranded = 0;
    for (const int count : report.byCause) {
        stranded += count;
    }
    const auto cause = [&](StrandCause c) {
        return report.byCause.at(static_cast<std::size_t>(c));
    };
    MESSAGE(report.agents << " agents, " << stranded
                          << " stranded: " << cause(StrandCause::TurnedAway) << " turned away, "
                          << cause(StrandCause::OffPath) << " off the path, "
                          << cause(StrandCause::DeadEnd) << " at a dead end, "
                          << cause(StrandCause::BadInput) << " bad input; at "
                          << report.strandsAt.size() << " turns");
    const auto nodeOf = [&](const Turn& turn) {
        return map.graph.nodes[routes.edges()[turn.first].to];
    };

    // The worst places first. A turn that strands every car that tries it,
    // and that no car got through, can never be driven.
    std::vector<std::pair<Turn, int>> worst(report.strandsAt.begin(), report.strandsAt.end());
    std::ranges::stable_sort(worst,
                             [](const auto& a, const auto& b) { return a.second > b.second; });
    int neverDriven = 0;
    for (std::size_t k = 0; k < worst.size(); ++k) {
        const auto& [turn, count] = worst[k];
        const auto through = report.drivenThrough.find(turn);
        const int passed = through == report.drivenThrough.end() ? 0 : through->second;
        neverDriven += passed == 0 ? 1 : 0;
        if (k < 10) {
            const Vec2 node = nodeOf(turn);
            MESSAGE("turn " << turn.first << " -> " << turn.second << " at (" << node.x << ", "
                            << node.y << "): " << count << " stranded, " << passed
                            << " drove through");
        }
    }
    MESSAGE(neverDriven << " turns stranded cars that no car drove through");

    // The cars that went farthest from their lane. In the world, a car past
    // kMaxLaneError with nothing touching it fails "AI car N left its lane".
    const auto pastRule = std::ranges::count_if(
        report.worstErrors, [](const WorstError& w) { return w.error > kMaxLaneError; });
    for (std::size_t k = 0; k < std::min<std::size_t>(5, report.worstErrors.size()); ++k) {
        const WorstError& w = report.worstErrors[k];
        const Vec2 node = nodeOf(w.turn);
        MESSAGE("car from edge " << w.startEdge << ": " << w.error << " m off its lane at turn "
                                 << w.turn.first << " -> " << w.turn.second << " near (" << node.x
                                 << ", " << node.y << ")");
    }
    MESSAGE(pastRule << " cars went more than " << kMaxLaneError << " m off their lane");

    CHECK(stranded == 0);
    CHECK(neverDriven == 0);
    CHECK(pastRule == 0);
}

} // namespace

// One AI car on every usable lane of Rosh HaAyin. Each starts at rest in
// the middle of its lane path and drives 30 s on open ground, like the grid
// tests. It is skipped by default, because it takes a while. Run it with:
//   haganav_tests --no-skip --test-case="*whole city*30 s*"
TEST_CASE("AI cars drive the whole city for 30 s, one from every usable lane" * doctest::skip()) {
    const std::optional<CityRoutes> city = loadCityRoutes();
    REQUIRE(city);
    checkCityDrive(city->map, city->routes, driveWholeCity(city->routes, 30.0F, 0, 0.5F));
}

// The same for 60 s, with two other seeds, and each car a quarter of the way
// along its lane. Run it with:
//   haganav_tests --no-skip --test-case="*whole city*60 s*"
TEST_CASE("AI cars drive the whole city for 60 s with two more seeds" * doctest::skip()) {
    const std::optional<CityRoutes> city = loadCityRoutes();
    REQUIRE(city);
    for (const std::uint32_t seedOffset : {100'000U, 200'000U}) {
        CAPTURE(seedOffset);
        MESSAGE("seed offset " << seedOffset);
        checkCityDrive(city->map, city->routes,
                       driveWholeCity(city->routes, 60.0F, seedOffset, 0.25F));
    }
}

// The 180 s drive with 30 seeds, for tuning the driver. It is skipped by
// default, because it takes a while. Run it with:
//   haganav_tests --no-skip --test-case="*30 seeds*"
TEST_CASE("an AI car drives the grid for 180 s with 30 seeds" * doctest::skip()) {
    const CityMap map = gridCity();
    const Routes routes = routesFor(map);
    DriveRecord worst; // the worst of each number over all seeds
    worst.junctions = std::numeric_limits<int>::max();
    for (std::uint32_t seed = 1; seed <= 30; ++seed) {
        const DriveRecord record = drive(map, routes, seed, 180.0F);
        MESSAGE("seed " << seed << ": " << record.junctions << " junctions, error "
                        << record.worstError << " m (" << record.worstStraightError
                        << " m past the turns), over the cap " << record.worstOverCap
                        << " m/s, stranded " << record.stranded);
        worst.junctions = std::min(worst.junctions, record.junctions);
        worst.badMoves += record.badMoves;
        worst.stranded = worst.stranded || record.stranded;
        worst.worstError = std::max(worst.worstError, record.worstError);
        worst.worstStraightError = std::max(worst.worstStraightError, record.worstStraightError);
        worst.worstOverCap = std::max(worst.worstOverCap, record.worstOverCap);
    }
    MESSAGE("all seeds: fewest junctions "
            << worst.junctions << ", worst error " << worst.worstError << " m ("
            << worst.worstStraightError << " m past the turns), over the cap " << worst.worstOverCap
            << " m/s");
    CHECK(worst.junctions >= 10);
    CHECK(worst.badMoves == 0);
    CHECK_FALSE(worst.stranded);
    CHECK(worst.worstStraightError < 0.2F);
    CHECK(worst.worstError < 0.8F);
    CHECK(worst.worstOverCap <= 0.5F);
}
