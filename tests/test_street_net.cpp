#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/math.hpp"
#include "core/police/street_net.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/routes.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kEastward = 0.0F;
constexpr float kWestward = kPi;
constexpr float kFar = 10000.0F;

// Every test street is 6.5 m wide. So a lane of a two-way street runs
// 6.5 / 4 = 1.625 m right of the middle, and a one-way lane in the middle.
constexpr float kWidth = 6.5F;
constexpr float kHalfLane = 1.625F;

// Adds a street with these points. `from` and `to` are the graph nodes at its
// ends. A two-way street gets two edges: first along the points, then back.
void addStreet(CityMap& map, std::size_t from, std::size_t to, std::vector<Vec2> points,
               bool oneway = false, bool drivable = true) {
    float length = 0.0F;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += lengthOf(sub(points[i], points[i - 1]));
    }
    Road road;
    road.kind = "service"; // AI cars never drive here, but police cars do
    road.width = kWidth;
    road.oneway = oneway;
    road.drivable = drivable;
    road.points = std::move(points);
    map.roads.push_back(std::move(road));
    map.graph.edges.push_back({from, to, length, map.roads.size() - 1});
    if (!oneway) {
        map.graph.edges.push_back({to, from, length, map.roads.size() - 1});
    }
}

void addStreet(CityMap& map, std::size_t from, std::size_t to, bool oneway = false) {
    addStreet(map, from, to, {map.graph.nodes[from], map.graph.nodes[to]}, oneway);
}

// A grid of 3 by 3 nodes, 100 m apart, with two-way streets. Node 0 is at
// (0, 0), node 1 at (100, 0), and node 3 at (0, 100).
CityMap grid() {
    CityMap map;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            map.graph.nodes.push_back(
                {100.0F * static_cast<float>(column), 100.0F * static_cast<float>(row)});
        }
    }
    for (std::size_t n = 0; n < 9; ++n) {
        if (n % 3 != 2) {
            addStreet(map, n, n + 1);
        }
        if (n < 6) {
            addStreet(map, n, n + 3);
        }
    }
    return map;
}

StreetNet netOf(const CityMap& map) {
    return {map, Routes(map, buildLanes(map, {}, kCarHalfSize))};
}

// The closest spot, which must be there.
StreetSpot spotAt(const StreetNet& net, Vec2 p, std::optional<float> heading = std::nullopt) {
    const std::optional<StreetSpot> spot = net.closest(p, 20.0F, heading);
    REQUIRE(spot.has_value());
    return spot.value_or(StreetSpot{});
}

float lengthOfWay(std::span<const Vec2> way) {
    float length = 0.0F;
    for (std::size_t i = 1; i < way.size(); ++i) {
        length += lengthOf(sub(way[i], way[i - 1]));
    }
    return length;
}

// The sharpest turn of a way at one of its points, in degrees.
float sharpestTurn(std::span<const Vec2> way) {
    float sharpest = 0.0F;
    for (std::size_t i = 1; i + 1 < way.size(); ++i) {
        const Vec2 in = unit(sub(way[i], way[i - 1]));
        const Vec2 out = unit(sub(way[i + 1], way[i]));
        const float turn = std::acos(std::clamp(dot(in, out), -1.0F, 1.0F));
        sharpest = std::max(sharpest, turn * 180.0F / kPi);
    }
    return sharpest;
}

void checkNear(Vec2 a, Vec2 b, float tolerance = 0.01F) {
    CAPTURE(a.x);
    CAPTURE(a.y);
    CHECK(lengthOf(sub(a, b)) <= tolerance);
}

} // namespace

TEST_CASE("closest() finds the lane on the side of the point") {
    const StreetNet net = netOf(grid());
    // The lane east runs south of the middle, because Israel drives on the right.
    const StreetSpot south = spotAt(net, {30.0F, -5.0F});
    checkNear(south.point, {30.0F, -kHalfLane});
    checkNear(south.direction, {1.0F, 0.0F});
    CHECK(south.station == doctest::Approx(30.0F));
    CHECK(south.distance == doctest::Approx(5.0F - kHalfLane));
    CHECK_FALSE(south.facesBack);

    const StreetSpot north = spotAt(net, {30.0F, 5.0F});
    checkNear(north.direction, {-1.0F, 0.0F});
    CHECK(north.station == doctest::Approx(70.0F));
}

TEST_CASE("closest() prefers the lane that points along the heading") {
    const StreetNet net = netOf(grid());
    // Right on the lane east. The lane west is 3.25 m off, and that is less
    // than the 6 m that the wrong direction costs.
    const Vec2 p{30.0F, -kHalfLane};
    checkNear(spotAt(net, p, kEastward).direction, {1.0F, 0.0F});
    const StreetSpot west = spotAt(net, p, kWestward);
    checkNear(west.direction, {-1.0F, 0.0F});
    CHECK_FALSE(west.facesBack);
    // The heading does not count as distance.
    CHECK(west.distance == doctest::Approx(2.0F * kHalfLane));
}

TEST_CASE("closest() keeps a car on the one-way street that it drives the wrong way") {
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {100.0F, 0.0F}, {50.0F, -50.0F}, {50.0F, 50.0F}};
    addStreet(map, 0, 1, true);
    addStreet(map, 2, 3, true); // crosses the first street, as on a bridge
    const StreetNet net = netOf(map);
    // Right on the first street, and 2 m from the second one.
    const StreetSpot spot = spotAt(net, {52.0F, 0.5F}, kWestward);
    CHECK(spot.edge == 0);
    CHECK(spot.facesBack);
}

TEST_CASE("closest() gives nothing out of reach, off the drivable streets, or for NaN") {
    CityMap map = grid();
    map.graph.nodes.push_back({500.0F, 0.0F});
    map.graph.nodes.push_back({600.0F, 0.0F});
    addStreet(map, 9, 10, {{500.0F, 0.0F}, {600.0F, 0.0F}}, false, false);
    const StreetNet net = netOf(map);
    CHECK(net.closest({30.0F, -11.0F}, 9.5F, std::nullopt).has_value());
    CHECK_FALSE(net.closest({30.0F, -11.0F}, 9.0F, std::nullopt).has_value());
    CHECK_FALSE(net.closest({550.0F, 0.0F}, 20.0F, std::nullopt).has_value());

    CHECK_FALSE(net.closest({kNaN, 0.0F}, 20.0F, std::nullopt).has_value());
    CHECK_FALSE(net.closest({0.0F, kInf}, 20.0F, std::nullopt).has_value());
    CHECK_FALSE(net.closest({30.0F, 0.0F}, kNaN, std::nullopt).has_value());
    CHECK_FALSE(net.closest({30.0F, 0.0F}, 20.0F, kNaN).has_value());
    CHECK_FALSE(netOf(CityMap{}).closest({0.0F, 0.0F}, 20.0F, std::nullopt).has_value());
}

TEST_CASE("the field holds the meters from every node to the goal") {
    const StreetNet net = netOf(grid());
    // 30 m along the street from node 0 to node 1.
    const StreetField field = net.fieldTo(spotAt(net, {30.0F, -5.0F}), kFar);
    const std::vector<float> meters{30.0F,  70.0F,  170.0F, 130.0F, 170.0F,
                                    270.0F, 230.0F, 270.0F, 370.0F};
    REQUIRE(field.toGoal.size() == meters.size());
    for (std::size_t n = 0; n < meters.size(); ++n) {
        CAPTURE(n);
        CHECK(field.toGoal[n] == doctest::Approx(meters[n]));
    }
}

TEST_CASE("the field stops at the limit, and a broken goal or limit gives infinity") {
    const StreetNet net = netOf(grid());
    const StreetSpot goal = spotAt(net, {30.0F, -5.0F});
    const StreetField field = net.fieldTo(goal, 150.0F);
    CHECK(field.toGoal[3] == doctest::Approx(130.0F));
    CHECK(field.toGoal[2] == kInf); // 170 m
    CHECK(field.toGoal[8] == kInf); // 370 m

    const auto allInfinite = [](const StreetField& f) {
        return std::ranges::all_of(f.toGoal, [](float cost) { return cost == kInf; });
    };
    CHECK(allInfinite(net.fieldTo(goal, kNaN)));
    StreetSpot broken = goal;
    broken.station = kNaN;
    CHECK(allInfinite(net.fieldTo(broken, kFar)));
    broken = goal;
    broken.edge = 1000;
    CHECK(allInfinite(net.fieldTo(broken, kFar)));
    CHECK(net.wayAlong(net.fieldTo(broken, kFar), goal, 90.0F).empty());
}

TEST_CASE("the wrong way along a one-way street costs 1.5 times its length") {
    // A triangle: a one-way street from node 0 to node 1, and a way around it
    // through node 2, which is `detour` meters long.
    const auto triangle = [](float detour) {
        CityMap map;
        const float half = detour / 2.0F;
        const Vec2 top{50.0F, std::sqrt((half * half) - 2500.0F)};
        map.graph.nodes = {{0.0F, 0.0F}, {100.0F, 0.0F}, top};
        addStreet(map, 0, 1, true);
        addStreet(map, 1, 2);
        addStreet(map, 2, 0);
        return map;
    };
    // The goal is on the street from node 2, 10 m before node 0.
    const auto costFromNode1 = [&](float detour) {
        const CityMap map = triangle(detour);
        const StreetNet net = netOf(map);
        const Vec2 toTop = unit(map.graph.nodes[2]);
        return net.fieldTo(spotAt(net, scaled(toTop, 10.0F)), kFar).toGoal[1];
    };
    CHECK(costFromNode1(200.0F) == doctest::Approx(160.0F).epsilon(0.02)); // 150 + 10
    CHECK(costFromNode1(140.0F) == doctest::Approx(130.0F).epsilon(0.02)); // around it

    // The goal lies on the one-way street itself, 40 m from its start.
    const StreetNet net = netOf(triangle(400.0F));
    const StreetField field = net.fieldTo(spotAt(net, {40.0F, -5.0F}), kFar);
    CHECK(field.toGoal[0] == doctest::Approx(40.0F));
    CHECK(field.toGoal[1] == doctest::Approx(90.0F)); // 60 m the wrong way
}

TEST_CASE("the two halves of a one-way loop are two different streets") {
    // A closed one-way road with two nodes. Each half is 128.06 m long. The
    // first half runs through the south, and the second one through the north.
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {100.0F, 0.0F}};
    addStreet(map, 0, 1,
              {{0.0F, 0.0F}, {50.0F, -40.0F}, {100.0F, 0.0F}, {50.0F, 40.0F}, {0.0F, 0.0F}}, true);
    const float half = 2.0F * lengthOf(Vec2{50.0F, 40.0F});
    map.graph.edges = {{0, 1, half, 0}, {1, 0, half, 0}};
    const StreetNet net = netOf(map);

    // The goal is on the south half, a quarter of the way along it.
    const StreetSpot goal = spotAt(net, {25.0F, -20.0F});
    REQUIRE(goal.edge == 0);
    const StreetField field = net.fieldTo(goal, kFar);
    CHECK(field.toGoal[0] == doctest::Approx(0.25F * half));
    CHECK(field.toGoal[1] == doctest::Approx(0.75F * half * kWrongWayCost));

    // The car enters the north half. Its way must not end there.
    const StreetSpot car = spotAt(net, {90.0F, 8.0F});
    REQUIRE(car.edge == 1);
    const std::vector<Vec2> way = net.wayAlong(field, car, 500.0F);
    REQUIRE_FALSE(way.empty());
    checkNear(way.back(), goal.point);
}

TEST_CASE("the goal counts from both directions of its street") {
    const StreetNet net = netOf(grid());
    // The goal is on the lane east. The car is on the lane west, 50 m away.
    const StreetSpot goal = spotAt(net, {30.0F, -5.0F}, kEastward);
    const StreetSpot car = spotAt(net, {80.0F, 5.0F}, kWestward);
    REQUIRE(goal.edge != car.edge);
    const std::vector<Vec2> way = net.wayAlong(net.fieldTo(goal, kFar), car, 500.0F);
    REQUIRE(way.size() >= 2);
    CHECK(lengthOfWay(way) == doctest::Approx(50.0F));
    checkNear(way.front(), {80.0F, kHalfLane});
    checkNear(way.back(), {30.0F, kHalfLane}); // in its own lane, beside the goal

    // The same from another street: around the corner at node 1.
    const StreetSpot north = spotAt(net, {105.0F, 60.0F}, -kPi / 2.0F);
    const std::vector<Vec2> around = net.wayAlong(net.fieldTo(goal, kFar), north, 500.0F);
    REQUIRE_FALSE(around.empty());
    checkNear(around.back(), {30.0F, kHalfLane});
    CHECK(lengthOfWay(around) < 135.0F);
}

TEST_CASE("a street that is cut off gives infinity and no way") {
    CityMap map = grid();
    map.graph.nodes.push_back({500.0F, 0.0F});
    map.graph.nodes.push_back({600.0F, 0.0F});
    addStreet(map, 9, 10);
    const StreetNet net = netOf(map);
    const StreetField field = net.fieldTo(spotAt(net, {30.0F, -5.0F}), kFar);
    CHECK(field.toGoal[9] == kInf);
    CHECK(field.toGoal[10] == kInf);
    CHECK(net.wayAlong(field, spotAt(net, {550.0F, 0.0F}), 90.0F).empty());
}

TEST_CASE("wayAlong() has no sharp corner at a crossroads") {
    const StreetNet net = netOf(grid());
    // From the west to node 4 in the middle, then right, straight on or left.
    const StreetSpot car = spotAt(net, {40.0F, 95.0F}, kEastward);
    for (const Vec2 target : {Vec2{100.0F, 40.0F}, Vec2{160.0F, 100.0F}, Vec2{100.0F, 160.0F}}) {
        CAPTURE(target.x);
        CAPTURE(target.y);
        const StreetField field = net.fieldTo(spotAt(net, target), kFar);
        const std::vector<Vec2> way = net.wayAlong(field, car, 500.0F);
        REQUIRE(way.size() >= 2);
        // Each round of rounding halves a right angle: 90, 45, 22.5 degrees.
        CHECK(sharpestTurn(way) < 25.0F);
        // It cuts the corner only near the crossroads. 15 m before, the car is
        // still in its lane.
        for (const Vec2 p : way) {
            if (p.x < 85.0F) {
                CHECK(p.y == doctest::Approx(100.0F - kHalfLane));
            }
        }
        checkNear(way.back(), target, kHalfLane + 0.01F);
    }
}

TEST_CASE("wayAlong() stays on a long street with a sharp bend") {
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {200.0F, 200.0F}};
    addStreet(map, 0, 1, {{0.0F, 0.0F}, {200.0F, 0.0F}, {200.0F, 200.0F}}, true);
    const StreetNet net = netOf(map);
    const StreetField field = net.fieldTo(spotAt(net, {200.0F, 190.0F}), kFar);
    const std::vector<Vec2> way = net.wayAlong(field, spotAt(net, {10.0F, 0.0F}), 500.0F);
    REQUIRE_FALSE(way.empty());
    // 45 degrees after the first round, and less after the second.
    CHECK(sharpestTurn(way) < 40.0F);
    for (const Vec2 p : way) {
        // Off the middle of the street by less than half its width.
        CHECK(std::min(std::abs(p.y), std::abs(p.x - 200.0F)) < kWidth / 2.0F);
    }
}

TEST_CASE("wayAlong() takes the bends of a one-way street in order, also the wrong way") {
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {120.0F, 60.0F}};
    addStreet(map, 0, 1, {{0.0F, 0.0F}, {60.0F, 0.0F}, {60.0F, 60.0F}, {120.0F, 60.0F}}, true);
    const StreetNet net = netOf(map);
    const StreetSpot car = spotAt(net, {110.0F, 60.0F}, kWestward);
    const StreetSpot goal = spotAt(net, {10.0F, 0.0F});
    const std::vector<Vec2> way = net.wayAlong(net.fieldTo(goal, kFar), car, 500.0F);
    REQUIRE_FALSE(way.empty());
    checkNear(way.front(), car.point);
    checkNear(way.back(), goal.point);
    // 50 + 60 + 50 m, and a bit less because the two corners are rounded.
    CHECK(lengthOfWay(way) < 160.0F);
    CHECK(lengthOfWay(way) > 150.0F);
    CHECK(sharpestTurn(way) < 40.0F);
}

TEST_CASE("wayAlong() reaches a goal right behind a node") {
    const StreetNet net = netOf(grid());
    // The goal is 2 m past node 1. That is less than the 5 m that a way
    // leaves out after a node.
    const StreetSpot goal = spotAt(net, {102.0F, -kHalfLane}, kEastward);
    const StreetSpot car = spotAt(net, {40.0F, -kHalfLane}, kEastward);
    REQUIRE(goal.edge != car.edge);
    const std::vector<Vec2> way = net.wayAlong(net.fieldTo(goal, kFar), car, 500.0F);
    REQUIRE_FALSE(way.empty());
    checkNear(way.back(), goal.point);
}

TEST_CASE("wayAlong() stops after its length and after 12 streets") {
    const StreetNet net = netOf(grid());
    const StreetField field = net.fieldTo(spotAt(net, {200.0F, 190.0F}), kFar);
    const StreetSpot car = spotAt(net, {10.0F, -5.0F}, kEastward);
    const std::vector<Vec2> way = net.wayAlong(field, car, 90.0F);
    REQUIRE_FALSE(way.empty());
    checkNear(way.front(), car.point);
    CHECK(lengthOfWay(way) <= 90.01F);
    CHECK(lengthOfWay(way) > 85.0F);
    CHECK(net.wayAlong(field, car, 0.0F).empty());
    CHECK(net.wayAlong(field, car, kNaN).empty());

    // One long road of 20 streets, 10 m each.
    CityMap chain;
    chain.graph.nodes.push_back({0.0F, 0.0F});
    for (std::size_t n = 0; n < 20; ++n) {
        chain.graph.nodes.push_back({10.0F * static_cast<float>(n + 1), 0.0F});
        addStreet(chain, n, n + 1);
    }
    const StreetNet chainNet = netOf(chain);
    const std::vector<Vec2> streets =
        chainNet.wayAlong(chainNet.fieldTo(spotAt(chainNet, {195.0F, -1.0F}), kFar),
                          spotAt(chainNet, {0.0F, -1.0F}, kEastward), 500.0F);
    REQUIRE_FALSE(streets.empty());
    // The 12th street ends at 120 m. A 10 m street is cut by 40% at its end.
    CHECK(streets.back().x == doctest::Approx(116.0F));
}

TEST_CASE("a turn on the spot costs 25 m, for a car that faces the other way") {
    // A ring of 400 m: four one-way streets. The car is in the middle of the
    // first one. Node 0 is behind it, and node 1 ahead.
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {100.0F, 0.0F}, {100.0F, 100.0F}, {0.0F, 100.0F}};
    for (std::size_t n = 0; n < 4; ++n) {
        addStreet(map, n, (n + 1) % 4, true);
    }
    const StreetNet net = netOf(map);
    const auto endOfWay = [&](Vec2 goal, Vec2 car, float heading) {
        const std::vector<Vec2> way =
            net.wayAlong(net.fieldTo(spotAt(net, goal), kFar), spotAt(net, car, heading), 20.0F);
        REQUIRE_FALSE(way.empty());
        return way.back().x;
    };
    // 120 m back is 180 m at 1.5 times. 280 m ahead costs more in any case.
    CHECK(endOfWay({0.0F, 70.0F}, {50.0F, 0.0F}, kEastward) < 40.0F);
    // The goal is 160 m back (240) and 240 m ahead. The 25 m decide it: the
    // car goes on the way it faces.
    CHECK(endOfWay({10.0F, 100.0F}, {50.0F, 0.0F}, kEastward) > 60.0F);
    CHECK(endOfWay({10.0F, 100.0F}, {50.0F, 0.0F}, kWestward) < 40.0F);
}

TEST_CASE("a way turns back at a node only if everything else is longer") {
    const StreetNet net = netOf(grid());
    // The car faces east, 3 m before node 1. The goal is 20 m behind it. The
    // way around the block is 380 m. So the car turns at the node, and drives
    // back in the other lane.
    const StreetSpot car = spotAt(net, {97.0F, -kHalfLane}, kEastward);
    const StreetField field = net.fieldTo(spotAt(net, {77.0F, -kHalfLane}), kFar);
    const std::vector<Vec2> way = net.wayAlong(field, car, 500.0F);
    REQUIRE(way.size() >= 2);
    checkNear(way.back(), {77.0F, kHalfLane});
    CHECK(std::ranges::max(way, {}, &Vec2::x).x <= 97.01F);

    // A dead end: the only way out is back.
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {100.0F, 0.0F}, {200.0F, 0.0F}};
    addStreet(map, 0, 1);
    addStreet(map, 1, 2, true);
    const StreetNet deadEnd = netOf(map);
    const std::vector<Vec2> out =
        deadEnd.wayAlong(deadEnd.fieldTo(spotAt(deadEnd, {150.0F, 0.0F}), kFar),
                         spotAt(deadEnd, {5.0F, kHalfLane}, kWestward), 500.0F);
    REQUIRE_FALSE(out.empty());
    checkNear(out.back(), {150.0F, 0.0F});
}

TEST_CASE("a car drives around a small block instead of turning back at a node") {
    // The block is 20 m by 10 m. The car is 2 m before node 1, and the goal is
    // 13 m behind it. From node 1, that is 15 m back or 45 m around the block.
    // The turn costs 40 m, so the way goes around.
    CityMap map;
    map.graph.nodes = {{0.0F, 0.0F}, {20.0F, 0.0F}, {20.0F, 10.0F}, {0.0F, 10.0F}};
    for (std::size_t n = 0; n < 4; ++n) {
        addStreet(map, n, (n + 1) % 4);
    }
    const StreetNet net = netOf(map);
    const StreetSpot car = spotAt(net, {18.0F, -kHalfLane}, kEastward);
    const StreetSpot goal = spotAt(net, {5.0F, -kHalfLane}, kEastward);
    const std::vector<Vec2> way = net.wayAlong(net.fieldTo(goal, kFar), car, 500.0F);
    REQUIRE_FALSE(way.empty());
    CHECK(std::ranges::max(way, {}, &Vec2::y).y > 8.0F);
    checkNear(way.back(), goal.point);
}

TEST_CASE("a spot at the goal gives one point") {
    const StreetNet net = netOf(grid());
    const StreetSpot goal = spotAt(net, {30.0F, -5.0F});
    CHECK(net.wayAlong(net.fieldTo(goal, kFar), goal, 90.0F).size() == 1);
}

// Follows whole ways through the real city. It is skipped by default, because
// it reads the big map file. Run it with:
//   haganav_tests --no-skip --test-case="*street net of the whole city*"
TEST_CASE("the street net of the whole city leads to every goal" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const StreetNet net = netOf(map);
    Mulberry32 rng(1);
    const auto randomSpot = [&]() -> std::optional<StreetSpot> {
        const Vec2 p{rng.range(map.city.boundsMin.x, map.city.boundsMax.x),
                     rng.range(map.city.boundsMin.y, map.city.boundsMax.y)};
        return net.closest(p, 60.0F, rng.range(-kPi, kPi));
    };
    int trips = 0;
    int arrived = 0;
    while (trips < 300) {
        const std::optional<StreetSpot> goal = randomSpot();
        std::optional<StreetSpot> car = randomSpot();
        if (!goal || !car) {
            continue;
        }
        ++trips;
        const StreetField field = net.fieldTo(*goal, kInf);
        // One way holds at most 12 streets. The next one starts at its end.
        for (int part = 0; part < 200 && car; ++part) {
            const std::vector<Vec2> way = net.wayAlong(field, *car, kInf);
            REQUIRE_FALSE(way.empty());
            if (lengthOf(sub(way.back(), goal->point)) < 15.0F) {
                ++arrived;
                break;
            }
            const Vec2 last = way.size() > 1 ? sub(way.back(), way[way.size() - 2]) : Vec2{};
            car = net.closest(way.back(), 10.0F, std::atan2(last.y, last.x));
        }
    }
    CHECK(arrived == trips);
}
