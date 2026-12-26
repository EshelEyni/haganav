#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/street_details.hpp"
#include "core/math.hpp"
#include "core/player.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/junctions.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// --- Tracks for the rules on their own --------------------------------------------
// The tests of judgeZone() use straight tracks through a junction at (0, 0).

const std::vector<Vec2> kEastbound{{-12.0F, -1.5F}, {12.0F, -1.5F}};
const std::vector<Vec2> kWestbound{{12.0F, 1.5F}, {-12.0F, 1.5F}}; // 3 m from kEastbound
const std::vector<Vec2> kNorthbound{{1.5F, -12.0F}, {1.5F, 12.0F}};

// A car that asks to enter. It stands at its stop line, and as a minor car
// it would have stood there long enough.
ZoneCar askingCar(std::size_t car, std::vector<Vec2> track, std::size_t fromEdge) {
    return {.car = car,
            .fromEdge = fromEdge,
            .track = std::move(track),
            .toLine = 0.5F,
            .speed = 0.0F,
            .asking = true,
            .askedAt = 100,
            .stoodAtLine = kMinorStopSteps};
}

ZoneCar committedCar(std::size_t car, std::vector<Vec2> track, std::size_t fromEdge) {
    ZoneCar zoneCar = askingCar(car, std::move(track), fromEdge);
    zoneCar.toLine = -5.0F;
    zoneCar.speed = 6.0F;
    zoneCar.committed = true;
    return zoneCar;
}

bool mayEnter(const std::vector<ZoneCar>& cars, std::size_t k) {
    return judgeZone(cars)[k].mayEnter;
}

// --- The test city ----------------------------------------------------------------

// Two straight roads cross at (0, 0), inside a square ring road. Each road
// runs kArm meters from the center to the ring. The bounds reach far past
// the roads, so the camera can move far enough away that every car and
// person leaves (see quietWorld()).
// - `mainRoad`: the east-west road is a 12 m primary road with parked cars.
//   The other roads are 6 m residential streets.
// - `southArm`: without it, the center is a T junction with no south arm.
//   Its north arm is then one way, into the T. So a car on the main road
//   can only go straight on at the T.
constexpr float kArm = 80.0F;
constexpr float kCityHalf = 1000.0F;

enum Node : std::size_t { kCenter, kEast, kNorth, kWest, kSouth, kNe, kNw, kSw, kSe };

Road makeRoad(std::vector<Vec2> points, bool primary) {
    Road road;
    road.kind = primary ? "primary" : "residential";
    road.drivable = true;
    road.width = primary ? 12.0F : 6.0F;
    road.points = std::move(points);
    return road;
}

CityMap crossCity(bool mainRoad, bool southArm) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    map.graph.nodes = {{0.0F, 0.0F}, {kArm, 0.0F},  {0.0F, kArm},   {-kArm, 0.0F}, {0.0F, -kArm},
                       {kArm, kArm}, {-kArm, kArm}, {-kArm, -kArm}, {kArm, -kArm}};
    const auto road = [&map](std::vector<std::size_t> nodes, bool primary, bool twoWay = true) {
        std::vector<Vec2> points;
        for (const std::size_t n : nodes) {
            points.push_back(map.graph.nodes[n]);
        }
        const std::size_t index = map.roads.size();
        map.roads.push_back(makeRoad(std::move(points), primary));
        for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
            const Vec2 a = map.graph.nodes[nodes[k]];
            const Vec2 b = map.graph.nodes[nodes[k + 1]];
            const float length = lengthOf(sub(b, a));
            map.graph.edges.push_back({nodes[k], nodes[k + 1], length, index});
            if (twoWay) {
                map.graph.edges.push_back({nodes[k + 1], nodes[k], length, index});
            }
        }
    };
    road({kWest, kCenter, kEast}, mainRoad);
    road({kNorth, kCenter}, false, southArm);
    if (southArm) {
        road({kSouth, kCenter}, false);
    }
    road({kEast, kNe, kNorth, kNw, kWest, kSw, kSouth, kSe, kEast}, false);
    return map;
}

// Two junctions kPairGap meters apart on an east-west street, inside a
// square ring road, like crossCity(). The zones are so close that a car
// from the west asks for both at once: they make a group. One-way streets
// leave each car one way to go:
// - from the west, a car drives east through both junctions,
// - from the south arm, a car turns right (east) at the second junction,
//   onto the lane of the cars from the west.
// All the streets are 6 m residential streets, so no arm is minor.
constexpr float kPairGap = 25.0F;

enum PairNode : std::size_t {
    kFirst,
    kSecond,
    kPairWest,
    kPairEast,
    kPairNorth,
    kPairSouth,
    kPairNe,
    kPairNw,
    kPairSw,
    kPairSe
};

CityMap pairCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    const float east = kPairGap + kArm;
    map.graph.nodes = {{0.0F, 0.0F},   {kPairGap, 0.0F},  {-kArm, 0.0F}, {east, 0.0F},
                       {0.0F, kArm},   {kPairGap, -kArm}, {east, kArm},  {-kArm, kArm},
                       {-kArm, -kArm}, {east, -kArm}};
    const auto road = [&map](std::vector<std::size_t> nodes, bool oneWay) {
        std::vector<Vec2> points;
        for (const std::size_t n : nodes) {
            points.push_back(map.graph.nodes[n]);
        }
        const std::size_t index = map.roads.size();
        map.roads.push_back(makeRoad(std::move(points), false));
        map.roads.back().oneway = oneWay;
        for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
            const float length =
                lengthOf(sub(map.graph.nodes[nodes[k + 1]], map.graph.nodes[nodes[k]]));
            map.graph.edges.push_back({nodes[k], nodes[k + 1], length, index});
            if (!oneWay) {
                map.graph.edges.push_back({nodes[k + 1], nodes[k], length, index});
            }
        }
    };
    road({kPairWest, kFirst}, false);
    road({kFirst, kSecond}, true);
    road({kSecond, kPairEast}, false);
    road({kPairNorth, kFirst}, true);
    road({kPairSouth, kSecond}, true);
    road({kPairEast, kPairNe, kPairNorth, kPairNw, kPairWest, kPairSw, kPairSouth, kPairSe,
          kPairEast},
         false);
    return map;
}

// A street that forks: a street from the west splits into two one-way
// branches at kForkIn. They meet again at kForkOut, `gap` meters farther
// east, and go on as one street. One branch is straight. The other one
// swings out by `side` meters, over the node kForkSide. Both junctions make
// one group.
enum ForkNode : std::size_t {
    kForkIn,
    kForkOut,
    kForkWest,
    kForkEast,
    kForkNe,
    kForkNw,
    kForkSide
};

CityMap forkCity(float gap, float side) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    map.graph.nodes = {{0.0F, 0.0F},       {gap, 0.0F},   {-kArm, 0.0F},     {gap + kArm, 0.0F},
                       {gap + kArm, kArm}, {-kArm, kArm}, {gap * 0.7F, side}};
    const auto road = [&map](std::vector<std::size_t> nodes, bool oneWay) {
        std::vector<Vec2> points;
        for (const std::size_t n : nodes) {
            points.push_back(map.graph.nodes[n]);
        }
        const std::size_t index = map.roads.size();
        map.roads.push_back(makeRoad(std::move(points), false));
        map.roads.back().oneway = oneWay;
        for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
            const float length =
                lengthOf(sub(map.graph.nodes[nodes[k + 1]], map.graph.nodes[nodes[k]]));
            map.graph.edges.push_back({nodes[k], nodes[k + 1], length, index});
            if (!oneWay) {
                map.graph.edges.push_back({nodes[k + 1], nodes[k], length, index});
            }
        }
    };
    road({kForkWest, kForkIn}, false);
    road({kForkIn, kForkOut}, true);
    road({kForkIn, kForkSide, kForkOut}, true);
    road({kForkOut, kForkEast}, false);
    road({kForkEast, kForkNe, kForkNw, kForkWest}, false);
    return map;
}

// Half of a roundabout, inside a square ring road. The roundabout is one way,
// and it curves left. Cars come onto it at three nodes, a quarter of a circle
// apart: from the north at kRoundTop, from the west at kRoundLeft, and from
// the south at kRoundBottom. Past kRoundBottom, it bends on to the north-east
// and runs out as a street. Every street into it is one way. So a car from the
// north drives round the half circle and out to the north-east, and a car from
// the south turns half right onto the same way out. The street from the south
// has a junction of its own at kRoundLower, close to kRoundBottom.
//
// The zones lie so close together that a car from the north asks for three at
// once. A car from the south asks for the zones at kRoundLower and
// kRoundBottom at once. Both cars are far from kRoundBottom then.
constexpr float kRoundRadius = 17.0F;
constexpr float kRoundOuter = 120.0F; // half the side of the square ring road
constexpr Vec2 kRoundMiddle{0.0F, -23.0F};

enum RoundNode : std::size_t {
    kRoundTop,
    kRoundLeft,
    kRoundBottom,
    kRoundLower,
    kRoundNorth,
    kRoundNorthWest,
    kRoundWest,
    kRoundLowerWest,
    kRoundSouth,
    kRoundExit,
    kRoundNe,
    kRoundNw,
    kRoundSw,
    kRoundSe
};

CityMap roundaboutCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    // The point of the circle at `degrees`, counterclockwise from the east.
    const auto onCircle = [](float degrees) {
        const float angle = degrees * std::numbers::pi_v<float> / 180.0F;
        return add(kRoundMiddle, scaled(Vec2{std::cos(angle), std::sin(angle)}, kRoundRadius));
    };
    const Vec2 lower = add(onCircle(270.0F), {0.0F, -28.0F});
    const Vec2 bendEnd = onCircle(315.0F); // here the way out runs north-east
    map.graph.nodes = {onCircle(90.0F),
                       onCircle(180.0F),
                       onCircle(270.0F),
                       lower,
                       {0.0F, kRoundOuter},
                       {-kRoundOuter, 60.0F},
                       {-kRoundOuter, kRoundMiddle.y},
                       {-kRoundOuter, lower.y},
                       {0.0F, -kRoundOuter},
                       {kRoundOuter, bendEnd.y + (kRoundOuter - bendEnd.x)},
                       {kRoundOuter, kRoundOuter},
                       {-kRoundOuter, kRoundOuter},
                       {-kRoundOuter, -kRoundOuter},
                       {kRoundOuter, -kRoundOuter}};
    // One edge each way, or only `from` to `to` on a one-way street. `bend`
    // holds the points of its line between the two nodes.
    const auto street = [&map](std::size_t from, std::size_t to, bool oneWay,
                               const std::vector<Vec2>& bend = {}) {
        std::vector<Vec2> points{map.graph.nodes[from]};
        points.insert(points.end(), bend.begin(), bend.end());
        points.push_back(map.graph.nodes[to]);
        float length = 0.0F;
        for (std::size_t k = 0; k + 1 < points.size(); ++k) {
            length += lengthOf(sub(points[k + 1], points[k]));
        }
        const std::size_t index = map.roads.size();
        map.graph.edges.push_back({from, to, length, index});
        if (!oneWay) {
            map.graph.edges.push_back({to, from, length, index});
        }
        map.roads.push_back(makeRoad(std::move(points), false));
        map.roads.back().oneway = oneWay;
    };
    // The points of the circle every 15 degrees, from past `from` to `to`.
    const auto arc = [&onCircle](float from, float to) {
        std::vector<Vec2> points;
        for (float degrees = from + 15.0F; degrees < to - 1.0F; degrees += 15.0F) {
            points.push_back(onCircle(degrees));
        }
        return points;
    };
    street(kRoundTop, kRoundLeft, true, arc(90.0F, 180.0F));
    street(kRoundLeft, kRoundBottom, true, arc(180.0F, 270.0F));
    street(kRoundBottom, kRoundExit, true, arc(270.0F, 330.0F));
    street(kRoundNorth, kRoundTop, true);
    street(kRoundNorthWest, kRoundTop, true);
    street(kRoundWest, kRoundLeft, true);
    street(kRoundLowerWest, kRoundLower, true);
    street(kRoundSouth, kRoundLower, true);
    street(kRoundLower, kRoundBottom, true);
    const std::array<std::size_t, 11> outer{kRoundExit,      kRoundNe,   kRoundNorth,     kRoundNw,
                                            kRoundNorthWest, kRoundWest, kRoundLowerWest, kRoundSw,
                                            kRoundSouth,     kRoundSe,   kRoundExit};
    for (std::size_t k = 0; k + 1 < outer.size(); ++k) {
        street(outer[k], outer[k + 1], false);
    }
    return map;
}

// A loop of three narrow residential streets between three nodes, each with
// two arms. The streets meet at 90 degree corners at the nodes. The street
// from kLoopC back to kLoopA also bends inside its edge, at each of its
// `corners`, in that order. One corner at (-50, 50) turns 90 degrees too.
// A `width` of 4.5 m leaves
// no room to park. So the lanes lie 2.25 m apart, as on a narrow street of
// Rosh HaAyin with cars parked on one side. The player's spot in quiet()
// lies inside the loop, off the streets.
//
// With `walls`, a small building stands right at the road's edge on the
// inside of the 90 degree corners at kLoopCorner and kLoopC. A car on the
// inner lane cuts the corner and scrapes it. That slows the car and pushes
// it off its line, as on the street in Rosh HaAyin where two cars touched
// (#255).
constexpr float kLoopHalf = 50.0F;
constexpr float kNarrowWidth = 4.5F;
const Vec2 kLoopCorner{-kLoopHalf, kLoopHalf};

enum LoopNode : std::size_t { kLoopA, kLoopB, kLoopC };

// `places` are the spots of kLoopA, kLoopB and kLoopC.
CityMap loopCity(float width, const std::vector<Vec2>& corners = {kLoopCorner}, bool walls = false,
                 const std::array<Vec2, 3>& places = {Vec2{-kLoopHalf, -kLoopHalf},
                                                      {kLoopHalf, -kLoopHalf},
                                                      {kLoopHalf, kLoopHalf}}) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    map.graph.nodes.assign(places.begin(), places.end());
    const auto road = [&map, width](std::size_t from, std::size_t to, std::vector<Vec2> points) {
        float length = 0.0F;
        for (std::size_t k = 0; k + 1 < points.size(); ++k) {
            length += lengthOf(sub(points[k + 1], points[k]));
        }
        const std::size_t index = map.roads.size();
        map.roads.push_back(makeRoad(std::move(points), false));
        map.roads.back().width = width;
        map.graph.edges.push_back({from, to, length, index});
        map.graph.edges.push_back({to, from, length, index});
    };
    const std::vector<Vec2>& nodes = map.graph.nodes;
    road(kLoopA, kLoopB, {nodes[kLoopA], nodes[kLoopB]});
    road(kLoopB, kLoopC, {nodes[kLoopB], nodes[kLoopC]});
    std::vector<Vec2> bending{nodes[kLoopC]};
    bending.insert(bending.end(), corners.begin(), corners.end());
    bending.push_back(nodes[kLoopA]);
    road(kLoopC, kLoopA, std::move(bending));
    if (walls) {
        // A 5 m square in the loop's inner corner at `at`: `inward` points
        // from the corner into the loop, along both axes.
        const auto wall = [&map, width](Vec2 at, Vec2 inward) {
            constexpr float kSide = 5.0F;
            const Vec2 near = add(at, scaled(inward, width / 2.0F));
            const Vec2 far = add(near, scaled(inward, kSide));
            MapBuilding building;
            building.height = 9.0F;
            const Vec2 low{std::min(near.x, far.x), std::min(near.y, far.y)};
            const Vec2 high{std::max(near.x, far.x), std::max(near.y, far.y)};
            building.footprint = {low, {high.x, low.y}, high, {low.x, high.y}};
            map.buildings.push_back(std::move(building));
        };
        wall(kLoopCorner, {1.0F, -1.0F});
        wall(nodes[kLoopC], {-1.0F, -1.0F});
    }
    return map;
}

// The edge from node `from` to node `to`.
std::size_t edgeOf(const CityMap& map, std::size_t from, std::size_t to) {
    for (std::size_t e = 0; e < map.graph.edges.size(); ++e) {
        if (map.graph.edges[e].from == from && map.graph.edges[e].to == to) {
            return e;
        }
    }
    FAIL("no such edge");
    return 0;
}

// The routes the World builds for the map, with the same parked cars.
Routes routesOf(const CityMap& map) {
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, makeCollisionMap(map, {}), kCarHalfSize, kParkedCarSeed);
    return {map, buildLanes(map, parked, kCarHalfSize)};
}

// The unit vector from the center out along the arm to `arm`.
Vec2 armDirection(const CityMap& map, std::size_t arm) {
    const Vec2 out = map.graph.nodes[arm];
    return scaled(out, 1.0F / lengthOf(out));
}

// How far the front bumper of a car on the arm to `arm`, driving in to the
// center, is from the center, along the arm.
float frontFromCenter(const World& world, const CityMap& map, std::size_t car, std::size_t arm) {
    return dot(world.carPosition(car), armDirection(map, arm)) - kCarHalfSize.x;
}

// The station on the lane of `edge` whose stop line is `toLine` meters
// ahead of the front bumper. The lane runs straight in to `node`, the
// center of `zone`.
float stationBeforeLine(const Routes& routes, const JunctionZone& zone, std::size_t edge,
                        float toLine, std::size_t node = kCenter) {
    const std::optional<LaneTrim> trim = routes.trim(edge);
    REQUIRE(trim);
    const float lineToEnd = zone.radius + kStopLineGap - routes.setback(node);
    return trim->end - lineToEnd - toLine - kCarHalfSize.x;
}

// A world on the map with no AI cars and no people, the player off the
// roads, and the camera high over the center. The first step fills the
// pools. The camera then moves far away for one step, so that every car
// and person leaves. Back over the center, new cars and people may only
// appear in the spawn rings, which are farther out than any road.
void quiet(World& world) {
    world.setFreeCamera(true);
    world.placePlayer({kArm / 2.0F, kArm / 2.0F}); // in the north-east block
    world.update(InputState{});
    world.placeCamera({kCityHalf, kCityHalf}, kCameraMaxDistance);
    world.update(InputState{});
    world.placeCamera({0.0F, 0.0F}, kCameraMaxDistance);
    world.update(InputState{});
    REQUIRE(world.activeTrafficCount() == 0);
    REQUIRE(world.activePedestrianCount() == 0);
}

float speedOf(const World& world, std::size_t car) {
    return lengthOf(sub(world.carPosition(car), world.previousCarPosition(car))) /
           static_cast<float>(kSimStepSeconds);
}

TurnedBox carBox(const World& world, std::size_t car) {
    return {world.carPosition(car), kCarHalfSize, world.carHeading(car)};
}

// One step. Every broken rule fails the test.
void stepChecked(World& world) {
    world.update(InputState{});
    const std::vector<std::string> broken = world.checkInvariants();
    CAPTURE(broken);
    REQUIRE(broken.empty());
}

} // namespace

// --- Zones and tracks -----------------------------------------------------------------

TEST_CASE("each node with 3 or more arms gets a zone, and the biggest road ranks top") {
    const CityMap map = crossCity(true, false);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);

    // The T at the center and the three ring nodes where a road ends are
    // junctions. The corners and the south ring node have only 2 arms.
    for (const std::size_t node : {kCenter, kEast, kNorth, kWest}) {
        CAPTURE(node);
        REQUIRE(zones.zoneOf(node));
        const JunctionZone& zone = zones.zones()[*zones.zoneOf(node)];
        CHECK(zone.center.x == map.graph.nodes[node].x);
        CHECK(zone.center.y == map.graph.nodes[node].y);
        CHECK(zone.radius >= routes.setback(node) + kZoneMargin);
    }
    for (const std::size_t node : {kSouth, kNe, kNw, kSw, kSe}) {
        CHECK_FALSE(zones.zoneOf(node));
    }
    CHECK(zones.zones().size() == 4);
    CHECK_FALSE(zones.zoneOf(map.graph.nodes.size()));

    // At the center, the primary road ranks top. The north arm is minor.
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    const int primary = streetStyle(map.roads[0]).rank;
    CHECK(center.topRank == primary);
    CHECK(zones.rankOf(edgeOf(map, kEast, kCenter)) == primary);
    CHECK(zones.rankOf(edgeOf(map, kNorth, kCenter)) < primary);

    // contains() with and without a margin.
    CHECK(zones.contains({0.0F, 0.0F}));
    const Vec2 outside{0.0F, center.radius + 1.0F};
    CHECK_FALSE(zones.contains(outside));
    CHECK(zones.contains(outside, 2.0F));
    CHECK_FALSE(zones.contains({kArm / 2.0F, 0.0F}, 2.0F));

    // zonesAt() names the zones around a point, in index order.
    const std::size_t centerZone = *zones.zoneOf(kCenter);
    CHECK(zones.zonesAt({0.0F, 0.0F}) == std::vector<std::size_t>{centerZone});
    CHECK(zones.zonesAt(outside).empty());
    CHECK(zones.zonesAt(outside, 2.0F) == std::vector<std::size_t>{centerZone});
    // With a margin wider than the city, every zone is around the point.
    CHECK(zones.zonesAt({0.0F, 0.0F}, 4.0F * kCityHalf) == std::vector<std::size_t>{0, 1, 2, 3});
}

TEST_CASE("two roads to the same next node are two arms (#286)") {
    // Adds one more road to a loopCity(), as wide as the others.
    const auto addRoad = [](CityMap& map, std::size_t from, std::size_t to,
                            std::vector<Vec2> points, bool oneWay = false) {
        float length = 0.0F;
        for (std::size_t k = 0; k + 1 < points.size(); ++k) {
            length += lengthOf(sub(points[k + 1], points[k]));
        }
        const std::size_t index = map.roads.size();
        const float width = map.roads.front().width;
        map.roads.push_back(makeRoad(std::move(points), false));
        map.roads.back().width = width;
        map.roads.back().oneway = oneWay;
        map.graph.edges.push_back({from, to, length, index});
        if (!oneWay) {
            map.graph.edges.push_back({to, from, length, index});
        }
    };
    // From A to B, south of the straight street that joins them already.
    const std::vector<Vec2> around{{-kLoopHalf, -kLoopHalf},
                                   {-kLoopHalf, -90.0F},
                                   {kLoopHalf, -90.0F},
                                   {kLoopHalf, -kLoopHalf}};
    // On a street this wide, two cars pass each other at a bend. So only a
    // junction gets a zone.
    constexpr float kWide = 6.0F;
    // A and B are junctions, and C only has its two streets.
    const auto checkJunctions = [](const CityMap& map) {
        const JunctionZones zones(map, routesOf(map));
        CHECK(zones.zones().size() == 2);
        CHECK_FALSE(zones.zoneOf(kLoopC));
        for (const std::size_t node : {kLoopA, kLoopB}) {
            CAPTURE(node);
            REQUIRE(zones.zoneOf(node));
            CHECK_FALSE(zones.zones()[*zones.zoneOf(node)].noPassing());
        }
    };

    SUBCASE("the two directions of one road are one arm, so a loop has no junction") {
        const CityMap map = loopCity(kWide);
        CHECK(JunctionZones(map, routesOf(map)).zones().empty());
    }
    SUBCASE("a second two-way road is a third arm at both ends") {
        CityMap map = loopCity(kWide);
        addRoad(map, kLoopA, kLoopB, around);
        checkJunctions(map);
    }
    SUBCASE("so is a one-way road") {
        CityMap map = loopCity(kWide);
        addRoad(map, kLoopA, kLoopB, around, true);
        checkJunctions(map);
    }
    SUBCASE("a road with no AI cars is no arm") {
        CityMap map = loopCity(kWide);
        addRoad(map, kLoopA, kLoopB, around);
        map.roads.back().kind = "living_street";
        CHECK(JunctionZones(map, routesOf(map)).zones().empty());
    }
    SUBCASE("a node whose two arms both lead to one node can be a narrow bend") {
        // A small block hangs on A. Its far corner is a node of its own.
        CityMap map = loopCity(kNarrowWidth);
        const Vec2 a = map.graph.nodes[kLoopA];
        const Vec2 far{-90.0F, -90.0F};
        const std::size_t corner = map.graph.nodes.size();
        map.graph.nodes.push_back(far);
        addRoad(map, kLoopA, corner, {a, {far.x, a.y}, far});
        addRoad(map, kLoopA, corner, {a, {a.x, far.y}, far});
        const JunctionZones zones(map, routesOf(map));
        REQUIRE(zones.zoneOf(kLoopA));
        CHECK_FALSE(zones.zones()[*zones.zoneOf(kLoopA)].noPassing()); // a junction
        REQUIRE(zones.zoneOf(corner));
        CHECK(zones.zones()[*zones.zoneOf(corner)].bend);
    }
    SUBCASE("no bend zone where cars can turn only one way") {
        // The block's far corner is sharper now. The turn on the inside of
        // the corner is too tight for a car, so no two cars meet there.
        CityMap map = loopCity(kNarrowWidth);
        const Vec2 a = map.graph.nodes[kLoopA];
        const Vec2 far{-80.0F, -90.0F};
        const std::size_t corner = map.graph.nodes.size();
        map.graph.nodes.push_back(far);
        const std::size_t west = map.graph.edges.size(); // A to the corner, then back
        addRoad(map, kLoopA, corner, {a, {far.x, a.y}, far});
        const std::size_t east = map.graph.edges.size();
        addRoad(map, kLoopA, corner, {a, {a.x, -65.0F}, far});
        const Routes routes = routesOf(map);
        REQUIRE_FALSE(routes.waysOn(west).empty()); // out on the west street, back on the east one
        REQUIRE(routes.waysOn(east).empty());       // the other way round
        const JunctionZones zones(map, routes);
        CHECK_FALSE(zones.zoneOf(corner));
        CHECK(zones.zoneOf(kLoopA)); // still a junction
    }
}

TEST_CASE("crossZone finds where a straight path enters and leaves a zone") {
    const JunctionZone zone{.center = {0.0F, 0.0F}, .radius = 10.0F, .topRank = 0};
    std::vector<PathPoint> path;
    for (int x = -30; x <= 30; ++x) {
        path.push_back({.point = {static_cast<float>(x), 0.0F}, .maxSpeed = 10.0F});
    }
    const std::vector<float> stations = pathStations(path);
    const std::optional<ZoneCrossing> crossing = crossZone(zone, path, stations, 0.0F);
    REQUIRE(crossing);
    CHECK(crossing->in == doctest::Approx(20.0F).epsilon(0.01));
    CHECK(crossing->out == doctest::Approx(40.0F).epsilon(0.01));
    // Past the zone there is no stretch left. A path that starts inside it
    // enters at its first point.
    CHECK_FALSE(crossZone(zone, path, stations, 41.0F));
    const std::vector<PathPoint> inside(path.begin() + 25, path.end());
    const std::optional<ZoneCrossing> fromInside =
        crossZone(zone, inside, pathStations(inside), 0.0F);
    REQUIRE(fromInside);
    CHECK(fromInside->in == 0.0F);
    CHECK(fromInside->out == doctest::Approx(15.0F).epsilon(0.01));
}

TEST_CASE("zones closer than kChainRoom make one group") {
    const auto pass = [](std::size_t zone, float in, float out) {
        return ZonePass{.zone = zone, .crossing = {.in = in, .out = out}, .fromEdge = zone};
    };
    CHECK(groupSize({}) == 0);
    const std::vector<ZonePass> apart{pass(0, 10.0F, 30.0F), pass(1, 30.0F + kChainRoom, 60.0F)};
    CHECK(groupSize(apart) == 1);
    const std::vector<ZonePass> close{pass(0, 10.0F, 30.0F),
                                      pass(1, 30.0F + kChainRoom - 0.5F, 60.0F),
                                      pass(2, 65.0F, 80.0F), pass(3, 200.0F, 220.0F)};
    CHECK(groupSize(close) == 3);
}

TEST_CASE("a group surely ends only where the path runs kChainRoom past it") {
    const auto pass = [](std::size_t zone, float in, float out) {
        return ZonePass{.zone = zone, .crossing = {.in = in, .out = out}, .fromEdge = {}};
    };
    const std::vector<ZonePass> passes{pass(0, 10.0F, 25.0F), pass(1, 30.0F, 45.0F)};
    REQUIRE(groupSize(passes) == 2);
    CHECK_FALSE(groupEnds(passes, 45.0F));
    CHECK_FALSE(groupEnds(passes, 45.0F + kChainRoom - 0.1F));
    CHECK(groupEnds(passes, 45.0F + kChainRoom + 0.1F));
    // A next zone that is too far away to join ends the group, too.
    const std::vector<ZonePass> apart{pass(0, 10.0F, 25.0F), pass(1, 40.0F, 55.0F)};
    CHECK(groupEnds(apart, 55.0F));
    CHECK(groupEnds({}, 0.0F));
}

TEST_CASE("tracks that cross conflict, and lanes 3 m apart do not") {
    CHECK(trackGap(kEastbound, kNorthbound) == 0.0F);
    CHECK(trackGap(kEastbound, kWestbound) == doctest::Approx(3.0F));
    CHECK(trackGap(kEastbound, kWestbound) > kConflictGap);
    const std::vector<Vec2> point{{0.0F, 1.0F}};
    CHECK(trackGap(point, kEastbound) == doctest::Approx(2.5F));
    CHECK(trackGap({}, kEastbound) > 1000.0F);
}

// --- The rules on their own -----------------------------------------------------------

TEST_CASE("rule 1: a car waits for a committed car whose track it crosses") {
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    CHECK_FALSE(mayEnter(cars, 1));
    // A car on the other lane of the same road does not wait.
    cars[1] = askingCar(1, kWestbound, 20);
    CHECK(mayEnter(cars, 1));
    // A car that comes in on the same lane follows the committed car.
    cars[1] = askingCar(1, kNorthbound, 10);
    CHECK(mayEnter(cars, 1));
    // A committed car is never stopped by these rules.
    cars[0].wayClear = false;
    CHECK(mayEnter(cars, 0));
}

TEST_CASE("rule 1: a committed car still far from a later zone of its group holds no one there") {
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].near = false;
    cars[0].secondsToZone = 4.0F;
    CHECK(mayEnter(cars, 1));
    // Once it is near, the other car waits for it again.
    cars[0].near = true;
    CHECK_FALSE(mayEnter(cars, 1));

    // A car that asks keeps its place in the line of every zone of its
    // group, near or far. So a car that asked later waits for it, and
    // first come, first served still holds.
    std::vector<ZoneCar> line{askingCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    line[0].near = false;
    line[0].askedAt = 10;
    line[1].askedAt = 20;
    CHECK_FALSE(mayEnter(line, 1));
}

TEST_CASE("rule 1: a far committed car counts unless the asking car gets there first (#276)") {
    // The committed car is still far from this zone. It needs 5 s.
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].near = false;
    cars[0].secondsToZone = 5.0F;
    // The asking car is there 4 s earlier.
    cars[1].secondsToZone = 1.0F;
    CHECK(clearlyFirst(cars[1], cars[0]));
    CHECK(mayEnter(cars, 1));
    // It is far from this zone too. Both could be there at about once.
    cars[1].secondsToZone = 3.0F;
    CHECK_FALSE(clearlyFirst(cars[1], cars[0]));
    CHECK_FALSE(mayEnter(cars, 1));
    // It waits right at this zone. The committed car comes fast, and it is
    // there 2 s later. That is too close.
    cars[0].secondsToZone = 2.0F;
    cars[1].secondsToZone = 0.0F;
    CHECK_FALSE(mayEnter(cars, 1));
    // An unknown time makes the car wait.
    cars[0].secondsToZone = 5.0F;
    CHECK(mayEnter(cars, 1));
    cars[0].secondsToZone = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(mayEnter(cars, 1));
}

namespace {

// Three cars at one zone that could wait for each other in a circle. Car 0
// asks first, from the south. Car 1 asks after it, from the east, on a track
// that crosses car 0's. Car 2 comes from the west. It has committed, and it
// stands behind car 1.
std::vector<ZoneCar> circleOfThree() {
    const std::vector<Vec2> fromEast{{12.0F, 0.0F}, {-12.0F, 0.0F}};
    std::vector<ZoneCar> cars{askingCar(0, kNorthbound, 20), askingCar(1, fromEast, 30),
                              committedCar(2, kEastbound, 10)};
    cars[1].askedAt = 200;
    cars[2].speed = 0.0F;
    cars[2].waitsFor = 1;
    return cars;
}

} // namespace

TEST_CASE("rule 1: a car does not wait for a committed car that waits for it (#310)") {
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    CHECK_FALSE(mayEnter(cars, 1));
    cars[0].waitsFor = 1;
    CHECK(mayEnter(cars, 1));
}

TEST_CASE("rule 1: a car waits for the car that waits for it if it cannot drive past it (#310)") {
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].waitsFor = 1;
    // Car 1 still has to drive north from (1.5, 0). Car 0 stands beside its
    // way, and it faces south.
    cars[1].ahead = {{1.5F, 0.0F}, {1.5F, 12.0F}};
    const auto standAt = [&cars](float x) {
        cars[0].rear = {x, 8.0F};
        cars[0].front = {x, 8.0F - (2.0F * kCarHalfSize.x)};
    };
    standAt(1.5F + kDetourConflictGap + 0.1F);
    CHECK(mayEnter(cars, 1));
    standAt(1.5F + kDetourConflictGap - 0.1F);
    CHECK_FALSE(mayEnter(cars, 1));
    // The same holds if car 0 waits for it at the end of a longer queue.
    cars.push_back(askingCar(2, {{-12.0F, 4.0F}, {12.0F, 4.0F}}, 30));
    cars[2].askedAt = 200;
    cars[0].waitsFor = 2;
    CHECK_FALSE(mayEnter(cars, 1));
    standAt(1.5F + kDetourConflictGap + 0.1F);
    CHECK(mayEnter(cars, 1));
    // A car that stands right behind it is not in its way.
    cars[0].waitsFor = 1;
    cars[0].rear = {1.5F, -6.0F - (2.0F * kCarHalfSize.x)};
    cars[0].front = {1.5F, -6.0F};
    CHECK(mayEnter(cars, 1));
}

TEST_CASE("rule 1: a car waits for the car behind it if that car could overtake it (#310)") {
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].waitsFor = 1;
    const std::vector<ZonePass> later{{.zone = 5, .crossing = {}, .fromEdge = 50}};
    cars[0].later = later;
    CHECK(mayEnter(cars, 1)); // only one of them comes to zone 5
    // Both come to zone 5 on the same lane, so one follows the other there.
    cars[1].later = later;
    CHECK(mayEnter(cars, 1));
    // They come to zone 5 on two lanes. Car 0 may be there first.
    const std::vector<ZonePass> otherLane{{.zone = 5, .crossing = {}, .fromEdge = 51}};
    cars[1].later = otherLane;
    CHECK_FALSE(mayEnter(cars, 1));
}

TEST_CASE("rule 1: three cars do not wait for each other in a circle (#310)") {
    std::vector<ZoneCar> cars = circleOfThree();
    CHECK(mayEnter(cars, 0));
    CHECK_FALSE(mayEnter(cars, 1)); // so car 2 stays behind it
    // The queue may be longer.
    cars.push_back(committedCar(3, kEastbound, 10));
    CHECK_FALSE(mayEnter(cars, 0));
    cars[3].waitsFor = 2;
    CHECK(mayEnter(cars, 0));
    // A car that asks can wait in the queue, too. Car 1 is not in car 0's
    // way now, but it stands behind it.
    cars = circleOfThree();
    cars[1].track = {{-12.0F, 20.0F}, {12.0F, 20.0F}};
    CHECK_FALSE(mayEnter(cars, 0));
    cars[1].waitsFor = 0;
    CHECK(mayEnter(cars, 0));
}

TEST_CASE("rule 1: the front car of a queue never goes together with the asking car (#310)") {
    // Both cars pass by the committed car in this step. So only their order
    // in the line keeps them apart. The order must not depend on which car
    // has the lower index.
    std::vector<ZoneCar> cars = circleOfThree();
    cars[1].askedAt = cars[0].askedAt;
    for (const std::size_t front : {std::size_t{0}, std::size_t{1}}) {
        CAPTURE(front);
        cars[0].car = 1 - front;
        cars[1].car = front;
        cars[2].waitsFor = front;
        const std::vector<ZoneVerdict> verdicts = judgeZone(cars);
        CHECK(verdicts[0].mayEnter == (front == 1));
        CHECK(verdicts[1].mayEnter == (front == 0));
    }
}

TEST_CASE("rule 1: two cars never both go because of the same queue (#310)") {
    // Cars 0 and 3 cross. The queue of car 2 ends at car 1, and car 1 crosses
    // both of them.
    std::vector<ZoneCar> cars = circleOfThree();
    cars.push_back(askingCar(3, {{-12.0F, 3.0F}, {12.0F, 3.0F}}, 40));
    cars[1].track = {{12.0F, -6.0F}, {-12.0F, 6.0F}};
    const std::vector<ZoneVerdict> verdicts = judgeZone(cars);
    CHECK(verdicts[0].mayEnter);
    CHECK_FALSE(verdicts[1].mayEnter);
    CHECK_FALSE(verdicts[3].mayEnter);
}

TEST_CASE("rule 1: a committed car counts if its queue may move at any moment (#310)") {
    std::vector<ZoneCar> cars = circleOfThree();
    REQUIRE(mayEnter(cars, 0));
    const std::vector<Vec2> farAway{{-12.0F, 20.0F}, {12.0F, 20.0F}};
    SUBCASE("it waits for no car") {
        cars[2].waitsFor.reset(); // but for a person, for example
    }
    SUBCASE("it waits for a car that is not at this zone") {
        cars[2].waitsFor = 99; // a parked car, the player's car or a stranded car
    }
    SUBCASE("the front car has committed") {
        cars[1].track = farAway;
        cars[1].committed = true;
    }
    SUBCASE("the front car does not ask") {
        cars[1].asking = false;
    }
    SUBCASE("the asking car is not in the way of the front car") {
        cars[1].track = farAway;
    }
    SUBCASE("the queue is a circle of its own") {
        cars[1].track = farAway;
        cars[1].waitsFor = 2;
    }
    CHECK_FALSE(mayEnter(cars, 0));
}

TEST_CASE("a car is near a later zone once it would ask there, or once it is 3 s away") {
    // At rest it would ask within kAskMargin of the line.
    CHECK(nearZone(kAskMargin - 0.1F, 0.0F));
    CHECK_FALSE(nearZone(kAskMargin + 0.1F, 0.0F));
    // At 10 m/s it would ask 19.3 m out. 3 s is 30 m, which is farther.
    CHECK(nearZone(29.0F, 10.0F));
    CHECK_FALSE(nearZone(31.0F, 10.0F));
    // Past the line it is near. A distance that is not a number counts as
    // near, which only ever makes a car wait.
    CHECK(nearZone(-3.0F, 6.0F));
    CHECK(nearZone(std::numeric_limits<float>::quiet_NaN(), 0.0F));
}

TEST_CASE("a track that starts on another track and runs the same way is ahead on it") {
    // kEastbound runs east along y = -1.5.
    const std::vector<Vec2> ahead{{4.0F, -1.2F}, {12.0F, -1.2F}};
    CHECK(aheadOnTrack(kEastbound, ahead));
    const std::vector<Vec2> backward{{12.0F, -1.2F}, {4.0F, -1.2F}};
    CHECK_FALSE(aheadOnTrack(kEastbound, backward));
    const std::vector<Vec2> across{{4.0F, -1.5F}, {4.0F, 10.0F}};
    CHECK_FALSE(aheadOnTrack(kEastbound, across));
    const std::vector<Vec2> laneOver{{4.0F, 1.5F}, {12.0F, 1.5F}}; // 3 m away
    CHECK_FALSE(aheadOnTrack(kEastbound, laneOver));
    const std::vector<Vec2> onePoint{{4.0F, -1.5F}};
    CHECK_FALSE(aheadOnTrack(kEastbound, onePoint));
}

TEST_CASE("rule 1: a car follows a committed car that is already ahead on its lane") {
    // The asking car comes up from the south and turns right onto the lane
    // of kEastbound.
    const std::vector<Vec2> rightTurn{
        {-1.0F, -12.0F}, {-1.0F, -4.0F}, {2.0F, -1.5F}, {12.0F, -1.5F}};
    // The committed car on that lane is past the turn: its track starts at
    // its rear bumper, on the asking car's way.
    ZoneCar ahead = committedCar(0, {{4.0F, -1.5F}, {12.0F, -1.5F}}, 10);
    ahead.inside = true;
    std::vector<ZoneCar> cars{ahead, askingCar(1, rightTurn, 20)};
    CHECK(mayEnter(cars, 1));
    // A car that still comes up to the turn crosses the asking car's way.
    cars[0].track = kEastbound;
    CHECK_FALSE(mayEnter(cars, 1));
    // So does one whose rear bumper is not in the zone yet: its track starts
    // where it will enter, not where it is.
    cars[0].track = {{4.0F, -1.5F}, {12.0F, -1.5F}};
    cars[0].inside = false;
    CHECK_FALSE(mayEnter(cars, 1));
}

TEST_CASE("rule 1: a car in the zone does not wait for a car behind it on its way (#265)") {
    // A push left the asking car in the zone, past its stop line. Its track
    // starts at its rear bumper, on the lane of kEastbound. Its own lane
    // starts at this junction, so it is not known which lane it came in
    // on.
    ZoneCar pushed = askingCar(1, {{4.0F, -1.5F}, {12.0F, -1.5F}}, 20);
    pushed.fromEdge.reset();
    pushed.toLine = -9.0F;
    pushed.inside = true;
    // A committed car comes up behind it on that lane. Its way runs through
    // the pushed car, but it only follows that car.
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), pushed};
    CHECK(mayEnter(cars, 1));
    // The same for a car behind it that asks, past its own line. It is
    // first in the line, so it is in the zone for the pushed car (rule 4).
    cars[0] = askingCar(0, kEastbound, 10);
    cars[0].toLine = -4.0F;
    cars[0].wayClear = false; // the pushed car fills its way
    CHECK(mayEnter(cars, 1));
    // A car whose track only crosses the pushed car's way still holds it.
    cars[0] = committedCar(0, {{8.0F, -12.0F}, {8.0F, 12.0F}}, 10);
    CHECK_FALSE(mayEnter(cars, 1));
    // So does a car behind it while the pushed car's center is not in the
    // zone yet. The pushed car's track then starts where it will enter, not
    // where it is.
    cars[0] = committedCar(0, kEastbound, 10);
    cars[1].toLine = -2.0F;
    cars[1].inside = false;
    CHECK_FALSE(mayEnter(cars, 1));
}

TEST_CASE("rule 2 looks where a person will be a moment from now") {
    const Vec2 at{1.0F, 2.0F};
    const Vec2 later = personLater(at, {1.4F, 0.0F});
    CHECK(later.x == doctest::Approx(1.0F + (1.4F * kWayPersonSeconds)));
    CHECK(later.y == doctest::Approx(2.0F));
    // A person who stands still stays where they are. So does one whose
    // velocity is not a number.
    const Vec2 standing = personLater(at, {});
    CHECK(standing.x == doctest::Approx(1.0F));
    const Vec2 broken = personLater(at, {std::numeric_limits<float>::quiet_NaN(), 0.0F});
    CHECK(broken.x == doctest::Approx(1.0F));
    CHECK(broken.y == doctest::Approx(2.0F));
}

TEST_CASE("rule 2: a car whose way is full waits, and goes once it has room") {
    std::vector<ZoneCar> cars{askingCar(0, kEastbound, 10)};
    cars[0].wayClear = false;
    CHECK_FALSE(mayEnter(cars, 0));
    cars[0].wayClear = true;
    CHECK(mayEnter(cars, 0));
}

TEST_CASE("rule 3: a minor car stands 1 s at its line, then waits for a main-road car") {
    std::vector<ZoneCar> cars{askingCar(0, kNorthbound, 20)};
    cars[0].minor = true;
    cars[0].stoodAtLine = kMinorStopSteps - 1;
    CHECK_FALSE(mayEnter(cars, 0));
    cars[0].stoodAtLine = kMinorStopSteps;
    CHECK(mayEnter(cars, 0));

    // A main-road car 20 m from its line at 8 m/s is 2.5 s away. It does
    // not ask yet, but the minor car waits for it.
    ZoneCar main = askingCar(1, kEastbound, 10);
    main.asking = false;
    main.toLine = 20.0F;
    main.speed = 8.0F;
    cars.push_back(main);
    CHECK_FALSE(mayEnter(cars, 0));
    // 4 s away is far enough.
    cars[1].toLine = 32.0F;
    CHECK(mayEnter(cars, 0));
    // A main-road car whose track does not cross is no reason to wait.
    cars[1].toLine = 20.0F;
    cars[1].track = kWestbound;
    cars[0].track = kEastbound;
    cars[0].fromEdge = 30;
    CHECK(mayEnter(cars, 0));
}

TEST_CASE("rule 4: first come, first served, and main-road cars come first") {
    std::vector<ZoneCar> cars{askingCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].askedAt = 50;
    cars[1].askedAt = 40;
    CHECK_FALSE(mayEnter(cars, 0));
    CHECK(mayEnter(cars, 1));
    // A tie goes to the lower car index.
    cars[1].askedAt = 50;
    CHECK(mayEnter(cars, 0));
    CHECK_FALSE(mayEnter(cars, 1));
    // A minor car that asked first still lets a main-road car go first.
    cars[0].askedAt = 70;
    cars[1].minor = true;
    CHECK(mayEnter(cars, 0));
    CHECK_FALSE(mayEnter(cars, 1));
}

TEST_CASE("rule 4: a car does not jump the line while the car ahead waits for another") {
    // Car 1 asked first, but it must wait for committed car 0. Car 2 does
    // not cross car 0, but it crosses car 1. It waits for its turn.
    std::vector<ZoneCar> cars{committedCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20),
                              askingCar(2, kWestbound, 30)};
    cars[1].askedAt = 10;
    cars[2].askedAt = 20;
    CHECK_FALSE(mayEnter(cars, 1));
    CHECK_FALSE(mayEnter(cars, 2));
    // Once car 1 has gone through, car 2 may go.
    cars.erase(cars.begin() + 1);
    CHECK(mayEnter(cars, 1));
}

TEST_CASE("two cars that conflict never both go in the same step") {
    for (std::uint64_t first = 0; first < 3; ++first) {
        for (std::uint64_t second = 0; second < 3; ++second) {
            std::vector<ZoneCar> cars{askingCar(4, kEastbound, 10), askingCar(2, kNorthbound, 20)};
            cars[0].askedAt = first;
            cars[1].askedAt = second;
            const std::vector<ZoneVerdict> verdicts = judgeZone(cars);
            CHECK((verdicts[0].mayEnter != verdicts[1].mayEnter));
        }
    }
}

TEST_CASE("a car ahead in the line whose way is full does not hold up the cars behind it") {
    std::vector<ZoneCar> cars{askingCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].askedAt = 10;
    cars[0].wayClear = false;
    cars[1].askedAt = 20;
    CHECK_FALSE(mayEnter(cars, 0));
    CHECK(mayEnter(cars, 1));
    // But once it is past its line, it is in the way, so the other waits.
    cars[0].toLine = -1.0F;
    CHECK_FALSE(mayEnter(cars, 1));
}

TEST_CASE("a car past its stop line goes before a car that asked earlier") {
    std::vector<ZoneCar> cars{askingCar(0, kEastbound, 10), askingCar(1, kNorthbound, 20)};
    cars[0].askedAt = 90;
    cars[0].toLine = -1.0F;
    cars[1].askedAt = 10;
    CHECK(mayEnter(cars, 0));
    CHECK_FALSE(mayEnter(cars, 1));
}

TEST_CASE("a car whose route crosses a zone twice does not wait for itself") {
    std::vector<ZoneCar> cars{askingCar(0, kEastbound, 10), askingCar(0, kNorthbound, 20)};
    const std::vector<ZoneVerdict> verdicts = judgeZone(cars);
    CHECK(verdicts[0].mayEnter);
    CHECK(verdicts[1].mayEnter);
}

TEST_CASE("the watchdog lets a minor car skip rule 3 after 8 s, but never past a full way") {
    // A main-road car is always 2 s away, so rule 3 would hold the minor car
    // forever. The zone is empty.
    ZoneCar minor = askingCar(0, kNorthbound, 20);
    minor.minor = true;
    minor.stoodAtLine = 0; // it was never let stand still at its line
    ZoneCar main = askingCar(1, kEastbound, 10);
    main.asking = false;
    main.toLine = 16.0F;
    main.speed = 8.0F;
    std::vector<ZoneCar> cars{minor, main};

    cars[0].waited = kJunctionWatchdogSteps - 1;
    CHECK_FALSE(mayEnter(cars, 0));
    cars[0].waited = kJunctionWatchdogSteps;
    const std::vector<ZoneVerdict> verdicts = judgeZone(cars);
    CHECK(verdicts[0].mayEnter);
    CHECK(verdicts[0].byWatchdog);

    // It still never goes into a full way, or into a car in the zone.
    cars[0].wayClear = false;
    CHECK_FALSE(mayEnter(cars, 0));
    cars[0].wayClear = true;
    cars.push_back(committedCar(2, kWestbound, 30));
    cars.back().track = kEastbound;
    CHECK_FALSE(mayEnter(cars, 0));

    // A car that is not minor needs no watchdog.
    std::vector<ZoneCar> one{askingCar(0, kNorthbound, 20)};
    one[0].waited = kJunctionWatchdogSteps;
    CHECK_FALSE(judgeZone(one)[0].byWatchdog);
}

TEST_CASE("after the watchdog, a minor car takes its place in the line by when it asked") {
    ZoneCar minor = askingCar(0, kNorthbound, 20);
    minor.minor = true;
    minor.askedAt = 10;
    minor.waited = kJunctionWatchdogSteps;
    ZoneCar main = askingCar(1, kEastbound, 10);
    main.askedAt = 500; // it came after the minor car began to wait
    std::vector<ZoneCar> cars{minor, main};
    CHECK(mayEnter(cars, 0));
    CHECK_FALSE(mayEnter(cars, 1));
    // As a minor car it would have waited for the main-road car. So the
    // watchdog let it in.
    CHECK(judgeZone(cars)[0].byWatchdog);
    // With no main-road car, the strict rules let it in too. The watchdog
    // did nothing, so it does not count.
    cars.pop_back();
    CHECK(mayEnter(cars, 0));
    CHECK_FALSE(judgeZone(cars)[0].byWatchdog);
}

// --- One car's pass ------------------------------------------------------------------

TEST_CASE("a car asks within its braking distance plus 5 m, and stands at its line") {
    const std::vector<ZonePass> group{
        ZonePass{.zone = 3, .crossing = {.in = 30.0F, .out = 50.0F}, .fromEdge = 7}};
    JunctionPass pass;
    const float speed = 10.0F;
    const float asks = comfortStop(speed) + kAskMargin;
    notePass(pass, {.group = group, .toLine = asks + 0.5F, .speed = speed}, 1);
    CHECK(pass.zone == 3U);
    CHECK_FALSE(pass.asking);
    notePass(pass, {.group = group, .toLine = asks - 0.5F, .speed = speed}, 2);
    CHECK(pass.asking);
    CHECK(pass.askedAt == 2);

    // It stands at its line. Moving off resets the count before 1 s, not after.
    for (int k = 0; k < kMinorStopSteps - 1; ++k) {
        notePass(pass, {.group = group, .toLine = 1.0F, .speed = 0.0F}, 3);
    }
    CHECK(pass.stoodAtLine == kMinorStopSteps - 1);
    notePass(pass, {.group = group, .toLine = 0.9F, .speed = 1.0F}, 4);
    CHECK(pass.stoodAtLine == 0);
    for (int k = 0; k < kMinorStopSteps + 5; ++k) {
        notePass(pass, {.group = group, .toLine = 1.0F, .speed = 0.0F}, 5);
    }
    CHECK(pass.stoodAtLine == kMinorStopSteps);
    notePass(pass, {.group = group, .toLine = 0.5F, .speed = 1.0F}, 6);
    CHECK(pass.stoodAtLine == kMinorStopSteps);
    CHECK(pass.askedAt == 2); // it still began to ask at step 2

    // No zone ahead ends the pass.
    notePass(pass, {.group = {}, .toLine = 0.0F, .speed = 1.0F}, 7);
    CHECK_FALSE(pass.zone);
    CHECK_FALSE(pass.asking);
}

TEST_CASE("a car commits to its whole group once it cannot stop, and stays committed") {
    const std::vector<ZonePass> group{
        ZonePass{.zone = 3, .crossing = {.in = 10.0F, .out = 30.0F}, .fromEdge = 7},
        ZonePass{.zone = 4, .crossing = {.in = 33.0F, .out = 50.0F}, .fromEdge = 8}};
    JunctionPass pass;
    const float speed = 6.0F;
    notePass(pass, {.group = group, .toLine = 8.0F, .speed = speed}, 1);
    REQUIRE(pass.asking);
    // It may go, but it could still stop: it does not commit yet.
    CHECK_FALSE(takeVerdict(pass, group, true, false, comfortStop(speed) + 1.0F, speed));
    CHECK_FALSE(isCommitted(pass));
    // It may not go: no commit.
    CHECK_FALSE(takeVerdict(pass, group, false, false, 1.0F, speed));
    CHECK_FALSE(isCommitted(pass));
    // It may go, and it can no longer stop at its line.
    CHECK_FALSE(takeVerdict(pass, group, true, false, comfortStop(speed), speed));
    REQUIRE(isCommitted(pass));
    CHECK(pass.committedTo == std::vector<std::size_t>{3, 4});

    // It leaves zone 3. Zone 4 is first now, and it is still committed.
    const std::vector<ZonePass> rest(group.begin() + 1, group.end());
    notePass(pass, {.group = rest, .toLine = 5.0F, .speed = speed}, 2);
    CHECK(isCommitted(pass));
    // A zone it never committed to starts a new pass.
    const std::vector<ZonePass> next{
        ZonePass{.zone = 9, .crossing = {.in = 40.0F, .out = 60.0F}, .fromEdge = 11}};
    notePass(pass, {.group = next, .toLine = 30.0F, .speed = speed}, 3);
    CHECK_FALSE(isCommitted(pass));
    CHECK(pass.zone == 9U);
}

TEST_CASE("takeVerdict counts a car the watchdog lets in once per pass") {
    const std::vector<ZonePass> group{
        ZonePass{.zone = 3, .crossing = {.in = 10.0F, .out = 30.0F}, .fromEdge = 7}};
    JunctionPass pass;
    notePass(pass, {.group = group, .toLine = 0.5F, .speed = 0.0F}, 1);
    CHECK(takeVerdict(pass, group, true, true, 0.5F, 0.0F));
    CHECK(pass.timedOut);
    CHECK_FALSE(takeVerdict(pass, group, true, true, 0.5F, 0.0F)); // committed already
}

// --- In the world -------------------------------------------------------------------------

TEST_CASE("four cars reach a plus junction at once: all get through in 25 s, none touch") {
    const CityMap map = crossCity(false, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);

    // Each car stands 20 m before its stop line, on its own arm.
    std::vector<std::size_t> cars;
    for (const std::size_t arm : {kEast, kNorth, kWest, kSouth}) {
        const std::size_t edge = edgeOf(map, arm, kCenter);
        const std::optional<std::size_t> car = world.startTrafficCar(
            edge, stationBeforeLine(routes, center, edge, 20.0F), static_cast<std::uint32_t>(arm));
        REQUIRE(car);
        cars.push_back(*car);
    }

    // A car is through once it was in the zone and is then out of it.
    std::vector<bool> entered(cars.size(), false);
    std::vector<bool> through(cars.size(), false);
    for (int step = 0; step < 25 * kSimHz; ++step) {
        stepChecked(world);
        for (std::size_t a = 0; a < cars.size(); ++a) {
            const float distance = lengthOf(world.carPosition(cars[a]));
            entered[a] = entered[a] || distance < center.radius;
            through[a] = through[a] || (entered[a] && distance > center.radius + kCarHalfSize.x);
            for (std::size_t b = a + 1; b < cars.size(); ++b) {
                CHECK_FALSE(boxTouchesBox(carBox(world, cars[a]), carBox(world, cars[b])));
            }
        }
    }
    CHECK(std::ranges::all_of(through, [](bool b) { return b; }));
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car on a minor arm stops at its stop line for 1 s, then goes") {
    const CityMap map = crossCity(true, false);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 15.0F), 1);
    REQUIRE(car);

    // The stop line lies kStopLineGap before the zone.
    const float line = center.radius + kStopLineGap;
    int stood = 0;
    int longestStand = 0;
    float standsAt = 0.0F; // where its front bumper stood
    int step = 0;
    for (; step < 15 * kSimHz && frontFromCenter(world, map, *car, kNorth) > center.radius;
         ++step) {
        stepChecked(world);
        stood = speedOf(world, *car) < kCarStopSpeed ? stood + 1 : 0;
        if (stood > 0) {
            standsAt = frontFromCenter(world, map, *car, kNorth);
        }
        longestStand = std::max(longestStand, stood);
    }
    CHECK(step < 15 * kSimHz); // it went in the end
    CHECK(longestStand >= kMinorStopSteps);
    // It stood with its front bumper at the line, not in the zone.
    CHECK(standsAt > line - kAtLineReach);
    CHECK(standsAt < line + kAtLineReach);
}

TEST_CASE("a car on a minor arm waits for a main-road car about 2 s away") {
    const CityMap map = crossCity(true, false);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::size_t minorEdge = edgeOf(map, kNorth, kCenter);
    const std::size_t mainEdge = edgeOf(map, kEast, kCenter);
    const std::optional<std::size_t> minor =
        world.startTrafficCar(minorEdge, stationBeforeLine(routes, center, minorEdge, 8.0F), 1);
    const std::optional<std::size_t> main =
        world.startTrafficCar(mainEdge, stationBeforeLine(routes, center, mainEdge, 55.0F), 2);
    REQUIRE(minor);
    REQUIRE(main);

    const float line = center.radius + kStopLineGap;
    int stood = 0;
    std::optional<float> mainSecondsAway; // when the minor car had stood 1 s
    std::optional<int> minorIn;
    std::optional<int> mainIn;
    for (int step = 0; step < 20 * kSimHz && !minorIn; ++step) {
        stepChecked(world);
        stood = speedOf(world, *minor) < kCarStopSpeed ? stood + 1 : 0;
        const float mainToLine = frontFromCenter(world, map, *main, kEast) - line;
        if (stood == kMinorStopSteps) {
            mainSecondsAway = mainToLine / std::max(speedOf(world, *main), 0.1F);
        }
        if (!mainIn && frontFromCenter(world, map, *main, kEast) < center.radius) {
            mainIn = step;
        }
        if (frontFromCenter(world, map, *minor, kNorth) < center.radius) {
            minorIn = step;
        }
    }
    // The scene works as planned: when the minor car had stood 1 s, the
    // main-road car was on its way, at most 3 s from the junction.
    REQUIRE(mainSecondsAway);
    CAPTURE(*mainSecondsAway);
    CHECK(*mainSecondsAway > 0.5F);
    CHECK(*mainSecondsAway < kMainRoadSeconds);
    // The minor car let it through first.
    REQUIRE(minorIn);
    REQUIRE(mainIn);
    CHECK(*mainIn < *minorIn);
}

TEST_CASE("a car does not enter the junction while its way out is full") {
    const CityMap map = crossCity(true, false);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);

    // Parked cars fill the two ways out of the T, just past the zone. The car
    // from the north turns into one of them, either way. On each way, two
    // cars stand across the road, side by side, on the lane out. Together
    // they cover 4.45 m on each side of the lane. A way around them would
    // have to go farther out than kMaxDetourOffset. So the car cannot drive
    // around them either (#246): it waits for its way out.
    constexpr std::size_t kPerExit = 2;
    std::vector<std::size_t> parked;
    for (std::size_t i = 0; i < world.carCount() && parked.size() < 2 * kPerExit; ++i) {
        if (!world.carIsTraffic(i) && world.carActive(i)) {
            parked.push_back(i);
        }
    }
    REQUIRE(parked.size() == 2 * kPerExit);
    std::vector<std::pair<Vec2, float>> homes; // where each parked car stood, and its heading
    const float past = center.radius + kCarHalfSize.x + 2.0F;
    const std::array<float, kPerExit> rows{-kCarHalfSize.x - 0.05F, kCarHalfSize.x + 0.05F};
    for (std::size_t k = 0; k < 2; ++k) {
        const bool west = k == 0;
        const std::size_t exit = edgeOf(map, kCenter, west ? kWest : kEast);
        const float laneY = routes.lanes()[exit].points.front().y;
        const float x = west ? -past : past;
        for (std::size_t j = 0; j < kPerExit; ++j) {
            const std::size_t car = parked[(k * kPerExit) + j];
            homes.emplace_back(world.carPosition(car), world.carHeading(car));
            world.placeCar(car, {x, laneY + rows[j]}, std::numbers::pi_v<float> / 2.0F);
        }
    }

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 10.0F), 1);
    REQUIRE(car);
    // It waits at its line for 12 s: longer than the watchdog's 8 s.
    for (int step = 0; step < 12 * kSimHz; ++step) {
        stepChecked(world);
        REQUIRE(frontFromCenter(world, map, *car, kNorth) > center.radius);
    }
    CHECK(world.junctionTimeouts() == 0);

    // The parked cars go home. The way is free, and the car goes.
    for (std::size_t k = 0; k < parked.size(); ++k) {
        world.placeCar(parked[k], homes[k].first, homes[k].second);
    }
    bool entered = false;
    for (int step = 0; step < 10 * kSimHz && !entered; ++step) {
        stepChecked(world);
        entered = frontFromCenter(world, map, *car, kNorth) < center.radius;
    }
    CHECK(entered);
    // It waited only for its way. The rules for a minor car would have let
    // it in, so this was no use of the watchdog.
    CHECK(world.junctionTimeouts() == 0);
}

TEST_CASE("a car at its line goes while a person walks across its way") {
    const CityMap map = crossCity(false, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);

    // The player walks east across the lane in from the north, 2 m inside
    // the zone, at 1.4 m/s. They start just inside the strip that the car
    // will drive over, and they walk out of it on the far side.
    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const float laneX = routes.lanes()[edge].points.front().x;
    const float strip = kGapCorridorHalfWidth + kPlayerRadius;
    world.placePlayer({laneX - strip + 0.1F, center.radius - 2.0F});
    world.setFreeCamera(false); // so the player walks, and the camera stays high
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 0.5F), 1);
    REQUIRE(car);

    InputState walk;
    walk.move = {0.2F, 0.0F};
    std::optional<int> carMoves;
    std::optional<int> playerOff;
    for (int step = 0; step < 5 * kSimHz && !(carMoves && playerOff); ++step) {
        world.update(walk);
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        REQUIRE(broken.empty());
        if (!carMoves && speedOf(world, *car) > kCarStopSpeed) {
            carMoves = step;
        }
        if (!playerOff && world.playerPosition().x > laneX + strip) {
            playerOff = step;
        }
    }
    REQUIRE(carMoves);
    REQUIRE(playerOff);
    // The player will be gone by the time the car gets there, so the car
    // does not wait at its line until they are off its way.
    CAPTURE(*carMoves);
    CAPTURE(*playerOff);
    CHECK(*carMoves < *playerOff);
}

namespace {

Vec2 frontOf(const World& world, std::size_t car) {
    const float heading = world.carHeading(car);
    return add(world.carPosition(car),
               scaled(Vec2{std::cos(heading), std::sin(heading)}, kCarHalfSize.x));
}

Vec2 rearOf(const World& world, std::size_t car) {
    const float heading = world.carHeading(car);
    return add(world.carPosition(car),
               scaled(Vec2{std::cos(heading), std::sin(heading)}, -kCarHalfSize.x));
}

bool inZone(const JunctionZone& zone, Vec2 p) {
    return lengthOf(sub(p, zone.center)) < zone.radius;
}

} // namespace

TEST_CASE("in a group, a car at the next junction goes while the car that went first is far") {
    const CityMap map = pairCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    REQUIRE(zones.zoneOf(kFirst));
    REQUIRE(zones.zoneOf(kSecond));
    const JunctionZone& first = zones.zones()[*zones.zoneOf(kFirst)];
    const JunctionZone& second = zones.zones()[*zones.zoneOf(kSecond)];
    // The zones are close enough to make one group.
    REQUIRE(second.center.x - second.radius - (first.center.x + first.radius) < kChainRoom);
    World world(map);
    quiet(world);

    // Car x stands at the first line, car y at the second. Both ask in the
    // same step, and x has the lower index. So x is first in both lines.
    const std::size_t fromWest = edgeOf(map, kPairWest, kFirst);
    const std::size_t fromSouth = edgeOf(map, kPairSouth, kSecond);
    const std::optional<std::size_t> x = world.startTrafficCar(
        fromWest, stationBeforeLine(routes, first, fromWest, 0.5F, kFirst), 1);
    const std::optional<std::size_t> y = world.startTrafficCar(
        fromSouth, stationBeforeLine(routes, second, fromSouth, 0.5F, kSecond), 2);
    REQUIRE(x);
    REQUIRE(y);
    REQUIRE(*x < *y);

    std::optional<int> xIn;
    std::optional<int> yIn;
    for (int step = 0; step < 15 * kSimHz && !(xIn && yIn); ++step) {
        stepChecked(world);
        CHECK_FALSE(boxTouchesBox(carBox(world, *x), carBox(world, *y)));
        if (!xIn && inZone(second, frontOf(world, *x))) {
            xIn = step;
        }
        if (!yIn && inZone(second, frontOf(world, *y))) {
            yIn = step;
        }
    }
    REQUIRE(xIn);
    REQUIRE(yIn);
    // Once x has gone, y waits for it no more: x is still far from the
    // second junction. So y gets there first, and x follows it.
    CAPTURE(*xIn);
    CAPTURE(*yIn);
    CHECK(*yIn < *xIn);
}

namespace {

// Two cars drive through the roundabout of roundaboutCity().
struct RoundaboutPair {
    std::size_t x = 0; // starts first
    std::size_t y = 0;
};

// Steps the world until both cars are well out on the street to the
// north-east. Every broken rule fails the test, such as two cars that touch.
// It also fails if a car takes too long: neither may wait for good.
void driveOut(World& world, const RoundaboutPair& cars) {
    const auto isOut = [&world](std::size_t car) { return rearOf(world, car).x > kRoundRadius; };
    for (int step = 0; step < 30 * kSimHz && !(isOut(cars.x) && isOut(cars.y)); ++step) {
        stepChecked(world);
    }
    CHECK(isOut(cars.x));
    CHECK(isOut(cars.y));
}

} // namespace

TEST_CASE("two cars far from a junction of their groups do not meet there (#276)") {
    const CityMap map = roundaboutCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& top = zones.zones()[*zones.zoneOf(kRoundTop)];
    const JunctionZone& lower = zones.zones()[*zones.zoneOf(kRoundLower)];
    const std::size_t fromNorth = edgeOf(map, kRoundNorth, kRoundTop);
    const std::size_t fromWest = edgeOf(map, kRoundLowerWest, kRoundLower);

    // Car x drives into the roundabout. Car y starts at its own line a while
    // later. Both are still far from the junction at kRoundBottom then, and
    // both would get there at about the same time. The delays differ a
    // little, because two cars that meet do not always touch.
    for (int delay = 300; delay <= 332; delay += 4) {
        CAPTURE(delay);
        World world(map);
        quiet(world);
        const std::optional<std::size_t> x = world.startTrafficCar(
            fromNorth, stationBeforeLine(routes, top, fromNorth, 0.5F, kRoundTop), 1);
        REQUIRE(x);
        for (int step = 0; step < delay; ++step) {
            stepChecked(world);
        }
        const std::optional<std::size_t> y = world.startTrafficCar(
            fromWest, stationBeforeLine(routes, lower, fromWest, 0.5F, kRoundLower), 2);
        REQUIRE(y);
        driveOut(world, {.x = *x, .y = *y});
    }
}

namespace {

// A car starts at rest on the edge from node `from` to node `to`. Its front
// bumper stands `toLine` meters before its stop line at `to`.
std::size_t startAtLine(World& world, const CityMap& map, std::size_t from, std::size_t to,
                        float toLine, std::uint32_t seed) {
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t edge = edgeOf(map, from, to);
    const JunctionZone& zone = zones.zones()[*zones.zoneOf(to)];
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, zone, edge, toLine, to), seed);
    REQUIRE(car);
    return *car;
}

void steps(World& world, int count) {
    for (int step = 0; step < count; ++step) {
        stepChecked(world);
    }
}

} // namespace

TEST_CASE("a car that would be at a far junction only just before another car waits (#276)") {
    // Both cars come from the west, and both are still far from the junction
    // at kRoundBottom. Car y could be there first, but only by a moment. Real
    // cars never drive exactly as planned. So if y went, they could meet.
    const CityMap map = roundaboutCity();
    for (int delay = 60; delay <= 72; delay += 4) {
        CAPTURE(delay);
        World world(map);
        quiet(world);
        const std::size_t x = startAtLine(world, map, kRoundLowerWest, kRoundLower, 12.0F, 1);
        steps(world, delay);
        const std::size_t y = startAtLine(world, map, kRoundWest, kRoundLeft, 0.5F, 1);
        driveOut(world, {.x = x, .y = y});
    }
}

TEST_CASE("three cars at two junctions do not wait for each other in a circle (#276)") {
    const CityMap map = pairCity();
    for (const float toLine : {0.3F, 1.0F, 2.0F}) {
        CAPTURE(toLine);
        World world(map);
        quiet(world);
        // Car c commits to both junctions, and drives past the first one.
        const std::size_t c = startAtLine(world, map, kPairWest, kFirst, 0.5F, 1);
        steps(world, 80);
        // Then b asks at the second junction. Car a asks there right after
        // it, and it stands on c's way. (In the city, a car can lose its
        // turn while it stands between two junctions, #304.)
        const std::size_t b = startAtLine(world, map, kPairSouth, kSecond, 0.5F, 2);
        const std::size_t a = startAtLine(world, map, kFirst, kSecond, toLine, 1);
        const auto out = [&world](std::size_t car) {
            return rearOf(world, car).x > kPairGap + 15.0F;
        };
        for (int step = 0; step < 20 * kSimHz && !(out(a) && out(b) && out(c)); ++step) {
            stepChecked(world);
        }
        CHECK(out(a));
        CHECK(out(b));
        CHECK(out(c));
    }
}

TEST_CASE("a car follows a car that is past its turn, before that car leaves the zone") {
    const CityMap map = pairCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& first = zones.zones()[*zones.zoneOf(kFirst)];
    const JunctionZone& second = zones.zones()[*zones.zoneOf(kSecond)];
    World world(map);
    quiet(world);

    // Car x drives in from the west, through both junctions.
    const std::size_t fromWest = edgeOf(map, kPairWest, kFirst);
    const std::size_t fromSouth = edgeOf(map, kPairSouth, kSecond);
    const std::optional<std::size_t> x = world.startTrafficCar(
        fromWest, stationBeforeLine(routes, first, fromWest, 0.5F, kFirst), 1);
    REQUIRE(x);

    // Car y appears at its line on the south arm once x is in the second
    // zone. So y must wait for x, whose way it would cut. Once x is past
    // y's turn, on the lane y turns onto, y only follows it.
    std::optional<std::size_t> y;
    bool xWasIn = false;
    std::optional<int> yMoves;
    std::optional<int> xOut;
    for (int step = 0; step < 15 * kSimHz && !(yMoves && xOut); ++step) {
        stepChecked(world);
        if (!y && inZone(second, frontOf(world, *x))) {
            y = world.startTrafficCar(
                fromSouth, stationBeforeLine(routes, second, fromSouth, 0.5F, kSecond), 2);
            REQUIRE(y);
            continue;
        }
        if (!y) {
            continue;
        }
        CHECK_FALSE(boxTouchesBox(carBox(world, *x), carBox(world, *y)));
        xWasIn = xWasIn || inZone(second, rearOf(world, *x));
        if (!xOut && xWasIn && !inZone(second, rearOf(world, *x))) {
            xOut = step;
        }
        if (!yMoves && speedOf(world, *y) > kCarStopSpeed) {
            yMoves = step;
        }
    }
    REQUIRE(yMoves);
    REQUIRE(xOut);
    CAPTURE(*yMoves);
    CAPTURE(*xOut);
    CHECK(*yMoves < *xOut);
}

TEST_CASE("a car shoved past its stop line goes, though a car waits close behind it (#265)") {
    const CityMap map = pairCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& first = zones.zones()[*zones.zoneOf(kFirst)];
    World world(map);
    quiet(world);

    // The lane in from the west runs straight east, so a station on it is
    // an x. It enters the first zone where it crosses the zone's circle.
    const std::size_t fromWest = edgeOf(map, kPairWest, kFirst);
    const Vec2 laneStart = routes.lanes()[fromWest].points.front();
    const float laneY = laneStart.y;
    const float zoneEdge =
        first.center.x - std::sqrt((first.radius * first.radius) - (laneY * laneY));

    std::optional<std::size_t> pushed;
    std::optional<std::size_t> behind;
    SUBCASE("the car behind asks for its own turn") {
        // A push left this car 5 m inside the zone, 9 m past its stop line,
        // as in the Rosh HaAyin run of #265. Its rear bumper is 0.5 m
        // inside. Its lane path ends a little short of that spot. So the
        // car starts 2 m back and then moves there, close enough for its
        // agent to find it.
        const float pushedX = zoneEdge + 5.0F - kCarHalfSize.x;
        pushed = world.startTrafficCar(fromWest, pushedX - laneStart.x - 2.0F, 1);
        REQUIRE(pushed);
        world.placeCar(*pushed, {pushedX, laneY}, 0.0F);
        // This car waits right behind it, so its nose is in the zone too.
        // 1.5 cm is as close as two AI cars stand without a touch (see
        // kTrafficTouchMargin). It asks for its turn, but the pushed car
        // fills its way (rule 2).
        const float behindX = pushedX - ((2.0F * kCarHalfSize.x) + 0.015F);
        behind = world.startTrafficCar(fromWest, behindX - laneStart.x, 2);
        REQUIRE(behind);
        REQUIRE(frontOf(world, *behind).x > zoneEdge);
    }
    SUBCASE("the car behind went in first, and comes up behind it") {
        // This car drives in from the west. The junction is clear, so it
        // goes, and it commits before its stop line.
        behind = world.startTrafficCar(
            fromWest, stationBeforeLine(routes, first, fromWest, 15.0F, kFirst), 2);
        REQUIRE(behind);
        for (int step = 0; step < 10 * kSimHz && frontOf(world, *behind).x < zoneEdge; ++step) {
            stepChecked(world);
        }
        REQUIRE(frontOf(world, *behind).x >= zoneEdge);
        // Once it is in the zone, a pushed car appears in front of it, still
        // in the zone: on the lane on to the east, 0.5 m past that lane's
        // start. The pushed car's own lane starts at this junction, so the
        // junction no longer knows which lane it came in on. It asks for its
        // turn. The committed car comes up behind it, and it is in the zone
        // for rule 1.
        const std::size_t toEast = edgeOf(map, kFirst, kSecond);
        const std::optional<LaneTrim> trim = routes.trim(toEast);
        REQUIRE(trim);
        pushed = world.startTrafficCar(toEast, trim->start + 0.5F, 1);
        REQUIRE(pushed);
    }

    // The junction is clear ahead of the pushed car, so it goes, and the
    // car behind follows it through. Before #265, the pushed car waited for
    // the car behind it. That car waited for the pushed car, for good.
    std::optional<int> pushedThrough;
    std::optional<int> behindThrough;
    const float pastZone = first.center.x + first.radius;
    for (int step = 0; step < 15 * kSimHz && !(pushedThrough && behindThrough); ++step) {
        stepChecked(world);
        if (!pushedThrough && rearOf(world, *pushed).x > pastZone) {
            pushedThrough = step;
        }
        if (!behindThrough && rearOf(world, *behind).x > pastZone) {
            behindThrough = step;
        }
    }
    CHECK(pushedThrough);
    CHECK(behindThrough);
    CHECK(world.junctionTimeouts() == 0);
}

TEST_CASE("AI cars that touch crash, unless the player's car started the pile-up") {
    const CityMap map = crossCity(true, false);
    // Three AI cars stand nose to tail on the north arm, 4 mm apart: as
    // close as two boxes that Box2D lets rest against each other.
    constexpr float kTouching = 0.004F;
    const auto lineUp = [&map](World& world) {
        const std::size_t edge = edgeOf(map, kNorth, kCenter);
        std::vector<std::size_t> cars;
        for (std::uint32_t k = 0; k < 3; ++k) {
            const float station =
                20.0F + (static_cast<float>(k) * ((2.0F * kCarHalfSize.x) + kTouching));
            const std::optional<std::size_t> car = world.startTrafficCar(edge, station, k + 1);
            REQUIRE(car);
            cars.push_back(*car);
        }
        return cars; // from the back to the front
    };
    const auto crashed = [](const std::vector<std::string>& broken, std::size_t a, std::size_t b) {
        const std::string rule = "AI cars " + std::to_string(std::min(a, b)) + " and " +
                                 std::to_string(std::max(a, b)) + " crashed";
        return std::ranges::find(broken, rule) != broken.end();
    };

    SUBCASE("on their own, they crash") {
        World world(map);
        quiet(world);
        const std::vector<std::size_t> cars = lineUp(world);
        world.update(InputState{});
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK(crashed(broken, cars[0], cars[1]));
        CHECK(crashed(broken, cars[1], cars[2]));
        CHECK(world.trafficContactSteps() == 1);
    }

    SUBCASE("1.5 cm apart, they do not touch") {
        World world(map);
        quiet(world);
        const std::size_t edge = edgeOf(map, kNorth, kCenter);
        REQUIRE(world.startTrafficCar(edge, 20.0F, 1));
        REQUIRE(world.startTrafficCar(edge, 20.0F + (2.0F * kCarHalfSize.x) + 0.015F, 2));
        world.update(InputState{});
        CHECK(world.checkInvariants().empty());
        CHECK(world.trafficContactSteps() == 0);
    }

    SUBCASE("the player's car touches the back one: the excuse passes to the front") {
        World world(map);
        quiet(world);
        // The player gets into a parked car.
        std::optional<std::size_t> parked;
        for (std::size_t i = 0; i < world.carCount() && !parked; ++i) {
            if (!world.carIsTraffic(i) && world.carActive(i)) {
                parked = i;
            }
        }
        REQUIRE(parked);
        world.placePlayer(
            add(world.carPosition(*parked), {0.0F, kCarHalfSize.y + kPlayerRadius + 0.3F}));
        // E does nothing in the free camera, so the camera follows the
        // player for this step. It stays high up, so no car or person
        // appears near the center.
        world.setFreeCamera(false);
        InputState enter;
        enter.enterExit = true;
        world.update(enter);
        world.setFreeCamera(true);
        REQUIRE(world.playerCar() == parked);

        const std::vector<std::size_t> cars = lineUp(world);
        // The player's car stands just behind the back car, facing it. It
        // touches only the back car. The front pair is excused only because
        // the excuse passes down the line.
        const Vec2 behind =
            add(world.carPosition(cars[0]), {0.0F, (2.0F * kCarHalfSize.x) + kTouching});
        world.placeCar(*parked, behind, world.carHeading(cars[0]));
        world.update(InputState{});
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK_FALSE(crashed(broken, cars[0], cars[1]));
        CHECK_FALSE(crashed(broken, cars[1], cars[2]));
        CHECK(world.trafficContactSteps() == 1);
    }
}

// --- Narrow bends (#255) --------------------------------------------------------------

TEST_CASE("a sharp bend of a narrow street gets a bend zone, at a node or inside a lane") {
    SUBCASE("lanes 2.25 m apart: each 90 degree corner gets a zone") {
        const CityMap map = loopCity(kNarrowWidth);
        const Routes routes = routesOf(map);
        const JunctionZones zones(map, routes);
        CHECK(zones.zones().size() == 4);

        // Each node is a corner with two arms. Its zone sits on the node.
        // Both arms are residential, so neither is minor.
        for (const std::size_t node : {kLoopA, kLoopB, kLoopC}) {
            CAPTURE(node);
            REQUIRE(zones.zoneOf(node));
            const JunctionZone& zone = zones.zones()[*zones.zoneOf(node)];
            CHECK(zone.center.x == map.graph.nodes[node].x);
            CHECK(zone.center.y == map.graph.nodes[node].y);
            CHECK(zone.radius == kBendZoneRadius);
            CHECK(zone.topRank == zones.rankOf(edgeOf(map, kLoopA, kLoopB)));
        }

        // The corner inside the street from C to A. Both of its lanes list
        // the same zone, which lies halfway between the lanes.
        const std::size_t ahead = edgeOf(map, kLoopC, kLoopA);
        const std::size_t back = edgeOf(map, kLoopA, kLoopC);
        REQUIRE(zones.bendsOf(ahead).size() == 1);
        REQUIRE(zones.bendsOf(back).size() == 1);
        CHECK(zones.bendsOf(ahead)[0] == zones.bendsOf(back)[0]);
        const JunctionZone& bend = zones.zones()[zones.bendsOf(ahead)[0]];
        CHECK(lengthOf(sub(bend.center, kLoopCorner)) < 1.5F);
        CHECK(bend.radius == kBendZoneRadius);

        // The straight streets have no bend inside them.
        CHECK(zones.bendsOf(edgeOf(map, kLoopA, kLoopB)).empty());
        CHECK(zones.bendsOf(edgeOf(map, kLoopC, kLoopB)).empty());
        CHECK(zones.bendsOf(map.graph.edges.size()).empty());
    }

    SUBCASE("lanes 3 m apart have room for two cars, even at a bend") {
        const CityMap map = loopCity(6.0F);
        const JunctionZones zones(map, routesOf(map));
        CHECK(zones.zones().empty());
        CHECK(zones.bendsOf(edgeOf(map, kLoopC, kLoopA)).empty());
    }

    SUBCASE("a corner that turns less than kBendZoneDegrees gets no zone") {
        // This corner turns about 11 degrees. The nodes still turn sharply.
        const CityMap map = loopCity(kNarrowWidth, {Vec2{-5.0F, 5.0F}});
        const Routes routes = routesOf(map);
        const JunctionZones zones(map, routes);
        CHECK(zones.zones().size() == 1);
        CHECK(zones.zoneOf(kLoopB));
        // At A and C the streets now meet at about 40 degrees. The turn on
        // the inside is too tight for a car, so cars go round there one way
        // only. No two cars meet, and these nodes need no zone (#286).
        CHECK(routes.waysOn(edgeOf(map, kLoopB, kLoopA)).empty() !=
              routes.waysOn(edgeOf(map, kLoopC, kLoopA)).empty());
        CHECK(routes.waysOn(edgeOf(map, kLoopB, kLoopC)).empty() !=
              routes.waysOn(edgeOf(map, kLoopA, kLoopC)).empty());
        CHECK_FALSE(zones.zoneOf(kLoopA));
        CHECK_FALSE(zones.zoneOf(kLoopC));
        CHECK(zones.bendsOf(edgeOf(map, kLoopC, kLoopA)).empty());
    }

    SUBCASE("two bends in one lane: each lane lists them in its own driving order") {
        // From C, the street turns 45 degrees at the first corner, then
        // about 29 degrees at the second one, on its way to A.
        const Vec2 first{0.0F, kLoopHalf};
        const Vec2 second{-30.0F, 20.0F};
        const CityMap map = loopCity(kNarrowWidth, {first, second});
        const Routes routes = routesOf(map);
        const JunctionZones zones(map, routes);
        const std::size_t ahead = edgeOf(map, kLoopC, kLoopA);
        const std::size_t back = edgeOf(map, kLoopA, kLoopC);
        REQUIRE(zones.bendsOf(ahead).size() == 2);
        REQUIRE(zones.bendsOf(back).size() == 2);
        const auto centerOf = [&zones](std::size_t zone) { return zones.zones()[zone].center; };
        const auto near = [](Vec2 a, Vec2 b) { return lengthOf(sub(a, b)) < 1.5F; };

        // From C, a car meets the first corner first. From A, the second.
        CHECK(near(centerOf(zones.bendsOf(ahead)[0]), first));
        CHECK(near(centerOf(zones.bendsOf(ahead)[1]), second));
        CHECK(zones.bendsOf(back)[0] == zones.bendsOf(ahead)[1]);
        CHECK(zones.bendsOf(back)[1] == zones.bendsOf(ahead)[0]);

        // zonesAhead() hands them to a car in the same order. Each car
        // starts about 15 m before its first bend, so both bends lie in its
        // window, and the node it came from lies behind it.
        for (const std::size_t edge : {ahead, back}) {
            CAPTURE(edge);
            const std::vector<Vec2>& points = routes.lanes()[edge].points;
            const float firstBend = lengthOf(sub(points[1], points[0]));
            const TrafficAgent agent = startAgent(routes, edge, firstBend - 15.0F, 1);
            const std::vector<float> stations = pathStations(agent.path);
            const std::vector<ZonePass> passes =
                zonesAhead(zones, routes, agent, stations, agent.along - kCarHalfSize.x);
            REQUIRE(passes.size() >= 2);
            CHECK(passes[0].zone == zones.bendsOf(edge)[0]);
            CHECK(passes[1].zone == zones.bendsOf(edge)[1]);
            CHECK(passes[0].crossing.in < passes[1].crossing.in);
        }
    }
}

TEST_CASE("two cars that meet at a sharp bend of a narrow street take turns, and never touch") {
    const CityMap map = loopCity(kNarrowWidth, {kLoopCorner}, true);
    const Routes routes = routesOf(map);

    // Two cars drive at the same 90 degree bend from both sides. Each starts
    // at rest, kStart meters before the bend along its lane, so they would
    // get there at the same moment. The car on the inner lane scrapes the
    // wall there. Without bend zones, the other car then comes round beside
    // it, and they touch.
    constexpr float kStart = 25.0F;
    Vec2 bend;
    std::size_t firstEdge = 0;
    std::size_t secondEdge = 0;
    float firstStation = 0.0F;
    float secondStation = 0.0F;
    // How far a lane runs to its point `k`.
    const auto stationOf = [&routes](std::size_t edge, std::size_t k) {
        const std::vector<Vec2>& points = routes.lanes()[edge].points;
        float station = 0.0F;
        for (std::size_t i = 0; i < k; ++i) {
            station += lengthOf(sub(points[i + 1], points[i]));
        }
        return station;
    };
    SUBCASE("at a corner inside the street") {
        bend = kLoopCorner;
        firstEdge = edgeOf(map, kLoopC, kLoopA);
        secondEdge = edgeOf(map, kLoopA, kLoopC);
        firstStation = stationOf(firstEdge, 1) - kStart;
        secondStation = stationOf(secondEdge, 1) - kStart;
    }
    SUBCASE("at a corner on a node") {
        // One car comes north from B, the other east along the far side of
        // the street from A. Both turn at C.
        bend = map.graph.nodes[kLoopC];
        firstEdge = edgeOf(map, kLoopB, kLoopC);
        secondEdge = edgeOf(map, kLoopA, kLoopC);
        firstStation = stationOf(firstEdge, routes.lanes()[firstEdge].points.size() - 1) - kStart;
        secondStation =
            stationOf(secondEdge, routes.lanes()[secondEdge].points.size() - 1) - kStart;
    }

    World world(map);
    quiet(world);
    const std::optional<std::size_t> first = world.startTrafficCar(firstEdge, firstStation, 1);
    const std::optional<std::size_t> second = world.startTrafficCar(secondEdge, secondStation, 2);
    REQUIRE(first);
    REQUIRE(second);
    const std::vector<std::size_t> cars{*first, *second};

    // A car is through once it was near the bend and is then away from it.
    // The two cars are never near the bend at the same time.
    std::vector<bool> entered(cars.size(), false);
    std::vector<bool> through(cars.size(), false);
    for (int step = 0; step < 20 * kSimHz; ++step) {
        stepChecked(world);
        std::vector<bool> inside(cars.size(), false);
        for (std::size_t a = 0; a < cars.size(); ++a) {
            const float distance = lengthOf(sub(world.carPosition(cars[a]), bend));
            inside[a] = distance < kBendZoneRadius;
            entered[a] = entered[a] || inside[a];
            through[a] = through[a] || (entered[a] && distance > kBendZoneRadius + kCarHalfSize.x);
        }
        CAPTURE(step);
        CHECK_FALSE((inside[0] && inside[1]));
        CHECK_FALSE(boxTouchesBox(carBox(world, cars[0]), carBox(world, cars[1])));
    }
    CHECK(through[0]);
    CHECK(through[1]);
    CHECK(world.trafficContactSteps() == 0);
}

// --- Tight stretches (#275) -----------------------------------------------------------

namespace {

// How far the test building reaches into the street, past the curb.
constexpr float kPoke = 1.0F;

// loopCity() with a building at the south street, from A to B. It covers
// the street from x = `from` to x = `to`, and it reaches kPoke into the lane
// that runs east. That lane's path has to move toward the other lane there.
CityMap tightCity(float from, float to) {
    CityMap map = loopCity(kNarrowWidth);
    const float curb = -kLoopHalf - (kNarrowWidth / 2.0F);
    MapBuilding building;
    building.height = 9.0F;
    building.footprint = {
        {from, curb - 5.0F}, {to, curb - 5.0F}, {to, curb + kPoke}, {from, curb + kPoke}};
    map.buildings.push_back(std::move(building));
    return map;
}

// tightCity() with nodes on its south street, at each x in `splits`, from
// west to east. Each node has two arms, and the street runs straight on
// there. An OSM way often ends in the middle of a street like that.
CityMap splitCity(float from, float to, const std::vector<float>& splits) {
    CityMap map = tightCity(from, to);
    std::vector<RoadEdge>& edges = map.graph.edges;
    edges.erase(edges.begin(), edges.begin() + 2); // the street from A to B, both ways
    std::size_t last = kLoopA;
    const auto join = [&](std::size_t next) {
        const float length = lengthOf(sub(map.graph.nodes[next], map.graph.nodes[last]));
        edges.push_back({last, next, length, 0});
        edges.push_back({next, last, length, 0});
        last = next;
    };
    for (const float x : splits) {
        map.graph.nodes.push_back({x, -kLoopHalf});
        join(map.graph.nodes.size() - 1);
    }
    join(kLoopB);
    return map;
}

// A row of eight junctions on a 6 m street, with a building in the way right
// in the middle: four junctions lie west of it, and four east of it. The
// junctions of one side lie kRowGap apart, but it is `endGap` from the
// outermost junction to the next one. A one-way street comes into each
// junction from the south. So every car on the row can only drive straight
// on. With kRowGap between them, the zones lie so close together that they
// make one group with the tight stretch in the middle. That stretch is more
// than kMinWindowAhead from both ends of the group.
constexpr float kRowGap = 28.0F;
constexpr float kRowMiddle = 74.0F; // between the two junctions in the middle
constexpr std::size_t kRowSide = 4;
constexpr std::size_t kRowCount = 2 * kRowSide;
enum RowNode : std::size_t { kRowWest = kRowCount, kRowEast, kRowSw, kRowSe, kRowSouth };

CityMap rowCity(float endGap) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    std::vector<Vec2>& nodes = map.graph.nodes;
    // The middle of the building is at x = 0. `row` holds each junction's x,
    // from west to east.
    std::vector<float> row;
    for (std::size_t k = 0; k < kRowSide; ++k) {
        const float inner = (kRowMiddle / 2.0F) + (kRowGap * static_cast<float>(k));
        const float x = k + 1 == kRowSide ? inner - kRowGap + endGap : inner;
        row.insert(row.begin(), -x);
        row.push_back(x);
    }
    const float end = row.back() + kArm;
    for (const float x : row) {
        nodes.push_back({x, 0.0F});
    }
    nodes.insert(nodes.end(), {{-end, 0.0F}, {end, 0.0F}, {-end, -kArm}, {end, -kArm}});
    for (const float x : row) {
        nodes.push_back({x, -kArm}); // kRowSouth + k
    }
    const auto road = [&map](std::size_t from, std::size_t to, bool oneWay) {
        const Vec2 a = map.graph.nodes[from];
        const Vec2 b = map.graph.nodes[to];
        const float length = lengthOf(sub(b, a));
        const std::size_t index = map.roads.size();
        map.roads.push_back(makeRoad({a, b}, false));
        map.roads.back().oneway = oneWay;
        map.graph.edges.push_back({from, to, length, index});
        if (!oneWay) {
            map.graph.edges.push_back({to, from, length, index});
        }
    };
    road(kRowWest, 0, false);
    for (std::size_t k = 0; k + 1 < kRowCount; ++k) {
        road(k, k + 1, false);
        road(kRowSouth + k, kRowSouth + k + 1, false);
    }
    road(kRowCount - 1, kRowEast, false);
    for (std::size_t k = 0; k < kRowCount; ++k) {
        road(kRowSouth + k, k, true);
    }
    road(kRowWest, kRowSw, false);
    road(kRowSw, kRowSouth, false);
    road(kRowSouth + kRowCount - 1, kRowSe, false);
    road(kRowSe, kRowEast, false);
    MapBuilding building;
    building.height = 9.0F;
    building.footprint = {{-5.0F, -8.0F}, {5.0F, -8.0F}, {5.0F, -0.9F}, {-5.0F, -0.9F}};
    map.buildings.push_back(std::move(building));
    return map;
}

// The routes the World builds for the map: as routesOf(), but the paths keep
// clear of the solids. The test holds its own copy of the solids, so it
// works for as long as the routes do.
Routes solidRoutesOf(const CityMap& map) {
    const CollisionMap solids = makeCollisionMap(map, {});
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed);
    return {map, buildLanes(map, parked, kCarHalfSize), [solids](const TurnedBox& box) {
                return solids.overlapsBox(box, SolidFilter::CarBlockers);
            }};
}

std::vector<Vec2> pointsOf(const std::vector<PathPoint>& path) {
    std::vector<Vec2> points;
    points.reserve(path.size());
    for (const PathPoint& p : path) {
        points.push_back(p.point);
    }
    return points;
}

// Where a car starts, at rest, and where it has got through.
struct Start {
    std::size_t edge = 0;
    float station = 0.0F; // meters along its lane
    std::uint32_t seed = 0;
    float pastX = 0.0F; // it is through once its center is past this x
};

// A seed that takes a car from lane `from` on into lane `to`. The seed alone
// decides the first turn. So the search may start its agent at any station
// where it sees the turn.
std::uint32_t seedFor(const Routes& routes, std::size_t from, std::size_t to) {
    const std::optional<LaneTrim> trim = routes.trim(from);
    REQUIRE(trim);
    std::uint32_t seed = 1;
    const auto next = [&] {
        const TrafficAgent agent = startAgent(routes, from, trim->end - 1.0F, seed);
        REQUIRE_FALSE(agent.lanesAhead.empty());
        return agent.lanesAhead.front().edge;
    };
    while (next() != to) {
        ++seed;
        REQUIRE(seed < 1000);
    }
    return seed;
}

// Drives two cars at each other, one east and one west. They must never
// touch, and never be in the same tight zone or bend zone at the same time.
// Both must get through within `seconds`.
void checkTakeTurns(const CityMap& map, const Start& east, const Start& west, int seconds = 30) {
    const JunctionZones zones(map, solidRoutesOf(map));
    const auto shareNarrowZone = [&zones](Vec2 a, Vec2 b) {
        const std::vector<std::size_t> atB = zones.zonesAt(b);
        return std::ranges::any_of(zones.zonesAt(a), [&](std::size_t z) {
            return zones.zones()[z].noPassing() && std::ranges::find(atB, z) != atB.end();
        });
    };
    World world(map);
    quiet(world);
    const std::optional<std::size_t> first =
        world.startTrafficCar(east.edge, east.station, east.seed);
    const std::optional<std::size_t> second =
        world.startTrafficCar(west.edge, west.station, west.seed);
    REQUIRE(first);
    REQUIRE(second);
    bool firstPast = false;
    bool secondPast = false;
    for (int step = 0; step < seconds * kSimHz && !(firstPast && secondPast); ++step) {
        CAPTURE(step);
        stepChecked(world);
        REQUIRE_FALSE(boxTouchesBox(carBox(world, *first), carBox(world, *second)));
        REQUIRE_FALSE(shareNarrowZone(world.carPosition(*first), world.carPosition(*second)));
        firstPast = firstPast || world.carPosition(*first).x > east.pastX;
        secondPast = secondPast || world.carPosition(*second).x < west.pastX;
    }
    CHECK(firstPast);
    CHECK(secondPast);
    CHECK(world.trafficContactSteps() == 0);
}

} // namespace

TEST_CASE("a lane that moved too close to the oncoming lane gets one zone along the stretch") {
    const std::size_t aToB = 0; // loopCity()'s first two edges
    const std::size_t bToA = 1;
    const auto tightCount = [](const JunctionZones& zones) {
        return std::ranges::count_if(zones.zones(), &JunctionZone::tight);
    };

    SUBCASE("without the building, the street has no zone") {
        const CityMap map = loopCity(kNarrowWidth);
        const JunctionZones zones(map, solidRoutesOf(map));
        CHECK(zones.bendsOf(aToB).empty());
        CHECK(tightCount(zones) == 0);
    }

    SUBCASE("a long building: one zone that follows the street") {
        const CityMap map = tightCity(-15.0F, 15.0F);
        const Routes routes = solidRoutesOf(map);
        // A car is 1.8 m wide, so two cars cannot pass here.
        REQUIRE(trackGap(pointsOf(lanePath(routes, aToB)), pointsOf(lanePath(routes, bToA))) <
                2.0F * kCarHalfSize.y);
        const JunctionZones zones(map, routes);
        CHECK(tightCount(zones) == 1);
        REQUIRE(zones.bendsOf(aToB).size() == 1);
        REQUIRE(zones.bendsOf(bToA).size() == 1);
        CHECK(zones.bendsOf(aToB)[0] == zones.bendsOf(bToA)[0]);
        const JunctionZone& zone = zones.zones()[zones.bendsOf(aToB)[0]];
        CHECK(zone.tight);
        CHECK(std::abs(zone.center.x) < 1.0F);

        // It covers the street beside the whole building, and the stop line
        // lies well before it. But it does not reach far to the side, as a
        // circle over the whole stretch would.
        for (const float x : {-15.0F, 0.0F, 15.0F}) {
            CHECK(zones.contains({x, -kLoopHalf}));
        }
        CHECK_FALSE(zones.contains({0.0F, -kLoopHalf + kBendZoneRadius + 1.0F}));
        CHECK_FALSE(zones.contains({0.0F, -kLoopHalf - kBendZoneRadius - 1.0F}));
        CHECK_FALSE(zones.contains({38.0F, -kLoopHalf}));
        CHECK_FALSE(zones.contains({-38.0F, -kLoopHalf}));

        // Every spot of the two lanes that is too close lies in the zone.
        const std::vector<Vec2> back = pointsOf(lanePath(routes, bToA));
        for (const Vec2 p : pointsOf(lanePath(routes, aToB))) {
            if (trackGap(std::vector<Vec2>{p}, back) < kTightLaneGap) {
                CHECK(zones.contains(p));
            }
        }
    }

    // Two buildings, and where the lanes lie at their usual gap between them.
    const auto twoBuildings = [](float firstFrom, float firstTo, float secondFrom, float secondTo) {
        CityMap map = tightCity(firstFrom, firstTo);
        map.buildings.push_back(tightCity(secondFrom, secondTo).buildings.back());
        const Routes routes = solidRoutesOf(map);
        const std::vector<Vec2> back = pointsOf(lanePath(routes, bToA));
        const float middle = (firstTo + secondFrom) / 2.0F;
        const std::vector<Vec2> lane = pointsOf(lanePath(routes, aToB));
        const auto between = std::ranges::find_if(lane, [&](Vec2 p) { return p.x >= middle; });
        REQUIRE(between != lane.end());
        // The lanes are not tight here. So there are two tight stretches.
        REQUIRE(trackGap(std::vector<Vec2>{*between}, back) > kTightLaneGap);
        return map;
    };

    SUBCASE("two buildings with no room to wait between them share a zone") {
        const CityMap map = twoBuildings(-25.0F, -15.0F, 10.0F, 20.0F);
        const JunctionZones zones(map, solidRoutesOf(map));
        CHECK(tightCount(zones) == 1);
        CHECK(zones.contains({-2.5F, -kLoopHalf}));
    }

    SUBCASE("two buildings with room to wait between them get a zone each") {
        const CityMap map = twoBuildings(-30.0F, -25.0F, 20.0F, 25.0F);
        const JunctionZones zones(map, solidRoutesOf(map));
        CHECK(tightCount(zones) == 2);
        CHECK_FALSE(zones.contains({-2.5F, -kLoopHalf}));
        // Each lane lists them in its own driving order.
        REQUIRE(zones.bendsOf(aToB).size() == 2);
        REQUIRE(zones.bendsOf(bToA).size() == 2);
        CHECK(zones.zones()[zones.bendsOf(aToB)[0]].center.x < 0.0F);
        CHECK(zones.zones()[zones.bendsOf(bToA)[0]].center.x > 0.0F);
    }

    SUBCASE("the part of a stretch inside a node's zone needs no other zone") {
        // The building stands at the corner at A. The lanes are tight from
        // about 7 m past the node on. But the bend zone at the node reaches
        // 8 m, and the cars take turns there already. So the stretch's zone
        // only starts where the node's zone ends.
        const CityMap map = tightCity(-45.0F, -35.0F);
        const Routes routes = solidRoutesOf(map);
        const JunctionZones zones(map, routes);
        const Vec2 node = map.graph.nodes[kLoopA];
        REQUIRE(zones.zoneOf(kLoopA));
        const float radius = zones.zones()[*zones.zoneOf(kLoopA)].radius;
        const std::vector<Vec2> back = pointsOf(lanePath(routes, bToA));
        const std::vector<Vec2> lane = pointsOf(lanePath(routes, aToB));
        REQUIRE(std::ranges::any_of(lane, [&](Vec2 p) {
            return lengthOf(sub(p, node)) < radius - 0.5F &&
                   trackGap(std::vector<Vec2>{p}, back) < kTightLaneGap;
        }));
        REQUIRE(zones.bendsOf(aToB).size() == 1);
        const std::vector<Vec2>& line = zones.zones()[zones.bendsOf(aToB)[0]].line;
        REQUIRE_FALSE(line.empty());
        CHECK(lengthOf(sub(line.front(), node)) > radius - 0.2F);
    }

    SUBCASE("cars appear, and detours take turns, by the distance to the line") {
        // The zone's line is about 50 m long. A new car keeps kStopLineGap
        // plus half a car away from the zone (Traffic::spawn()). A detour
        // must take its turn once it runs within half a car of it
        // (Traffic::clearDetour()). Both ask with these margins.
        const CityMap map = tightCity(-25.0F, 5.0F);
        const JunctionZones zones(map, solidRoutesOf(map));
        REQUIRE(zones.bendsOf(aToB).size() == 1);
        const std::size_t z = zones.bendsOf(aToB)[0];
        const JunctionZone& zone = zones.zones()[z];
        REQUIRE(zone.line.size() >= 2);
        const Vec2 end = zone.line.back();
        constexpr float kSpawnGap = kStopLineGap + kCarHalfSize.x;
        // Past the end of the line, along the street, and beside its middle.
        for (const auto& [from, way] :
             {std::pair{end, Vec2{1.0F, 0.0F}}, std::pair{zone.center, Vec2{0.0F, 1.0F}}}) {
            const auto at = [&](float past) {
                return add(from, scaled(way, kTightZoneRadius + past));
            };
            CAPTURE(from.x);
            CHECK(zones.contains(at(kSpawnGap - 0.1F), kSpawnGap));
            CHECK_FALSE(zones.contains(at(kSpawnGap + 0.1F), kSpawnGap));
            CHECK(zones.zonesAt(at(kCarHalfSize.x - 0.1F), kCarHalfSize.x) == std::vector{z});
            CHECK(zones.zonesAt(at(kCarHalfSize.x + 0.1F), kCarHalfSize.x).empty());
        }
    }

    SUBCASE("a narrow bend beside the stretch joins its zone") {
        // The street from C runs west to its corner, and then south. This
        // building stands on its north side, and ends 4 m before the corner.
        CityMap map = loopCity(kNarrowWidth);
        const float curb = kLoopHalf + (kNarrowWidth / 2.0F);
        MapBuilding building;
        building.height = 9.0F;
        building.footprint = {{-46.0F, curb - kPoke},
                              {-20.0F, curb - kPoke},
                              {-20.0F, curb + 5.0F},
                              {-46.0F, curb + 5.0F}};
        map.buildings.push_back(std::move(building));
        const JunctionZones zones(map, solidRoutesOf(map));
        const std::size_t cToA = edgeOf(map, kLoopC, kLoopA);
        REQUIRE(zones.bendsOf(cToA).size() == 1);
        const JunctionZone& zone = zones.zones()[zones.bendsOf(cToA)[0]];
        CHECK(zone.tight);
        // The zone still reaches kBendZoneRadius past the corner, more or less.
        CHECK(zones.contains(add(kLoopCorner, {0.0F, 1.5F - kBendZoneRadius})));
        CHECK(zones.contains({-20.0F, kLoopHalf}));
    }
}

TEST_CASE("a tight turn at a node with two arms gives the node a zone") {
    // The building is so small that only the turns past the node run beside it.
    const auto check = [](const CityMap& map, std::size_t firstNode, std::size_t lastNode) {
        const Routes routes = solidRoutesOf(map);
        const JunctionZones zones(map, routes);
        for (std::size_t n = kLoopC + 1; n < map.graph.nodes.size(); ++n) {
            CAPTURE(n);
            const std::optional<std::size_t> zone = zones.zoneOf(n);
            REQUIRE(zone.has_value() == (n >= firstNode && n <= lastNode));
            if (zone) {
                CHECK(zones.zones()[*zone].tight);
                CHECK(zones.zones()[*zone].line.empty()); // a circle
                CHECK(zones.zones()[*zone].radius >= kBendZoneRadius);
                CHECK(zones.zones()[*zone].center.x == map.graph.nodes[n].x);
            }
        }
        // The ends of the two lanes at the building move away from it, too
        // (#289). So the lanes are also tight for the few meters where they
        // slide back. That is one more zone on each side of the building.
        CHECK(std::ranges::count_if(zones.zones(), &JunctionZone::tight) ==
              static_cast<std::ptrdiff_t>(lastNode - firstNode + 1) + 2);
        for (const JunctionZone& zone : zones.zones()) {
            if (zone.tight && !zone.line.empty()) {
                CHECK(std::abs(zone.center.x) < 20.0F);
                CHECK(std::abs(zone.center.y + kLoopHalf) < 1.0F);
            }
        }
    };
    constexpr std::size_t kFirstSplit = kLoopC + 1;

    SUBCASE("from one lane into the next") {
        const CityMap map = splitCity(-0.5F, 0.5F, {0.0F});
        check(map, kFirstSplit, kFirstSplit);
    }
    SUBCASE("without the building, the node gets no zone") {
        CityMap map = splitCity(-0.5F, 0.5F, {0.0F});
        map.buildings.clear();
        const JunctionZones zones(map, solidRoutesOf(map));
        CHECK_FALSE(zones.zoneOf(kFirstSplit));
    }
    SUBCASE("through two one-point lanes") {
        // The lanes between the three nodes are too short for a path of
        // their own. So the turn drives past all three nodes at once. The
        // turn back goes through the same two lanes, last to first.
        const CityMap map = splitCity(-0.5F, 0.5F, {-6.0F, 0.0F, 6.0F});
        const Routes routes = solidRoutesOf(map);
        for (const std::size_t n : {kFirstSplit, kFirstSplit + 1}) {
            const std::optional<LaneTrim> trim = routes.trim(edgeOf(map, n, n + 1));
            REQUIRE(trim);
            REQUIRE(trim->start == trim->end);
        }
        check(map, kFirstSplit, kFirstSplit + 2);
    }
}

// --- A building at a lane's end (#289) ------------------------------------------------

namespace {

// crossCity() with 6 m streets, and a box building from `low` to `high`.
CityMap crossCityWithBuilding(Vec2 low, Vec2 high) {
    CityMap map = crossCity(false, true);
    MapBuilding building;
    building.height = 9.0F;
    building.footprint = {low, {high.x, low.y}, high, {low.x, high.y}};
    map.buildings.push_back(std::move(building));
    return map;
}

// Drives one car from the arm `from` over the center and out along the arm
// `to`. It must get 40 m out along that arm, and it must never stand still
// for 60 s on the way.
void checkDrivesPast(const CityMap& map, std::size_t from, std::size_t to) {
    const Routes routes = solidRoutesOf(map);
    const std::size_t in = edgeOf(map, from, kCenter);
    World world(map);
    quiet(world);
    const std::optional<std::size_t> car =
        world.startTrafficCar(in, kArm / 2.0F, seedFor(routes, in, edgeOf(map, kCenter, to)));
    REQUIRE(car);
    int stood = 0;
    bool past = false;
    for (int step = 0; step < 90 * kSimHz && !past; ++step) {
        CAPTURE(step);
        stepChecked(world);
        stood = speedOf(world, *car) < 0.1F ? stood + 1 : 0;
        REQUIRE(stood < 60 * kSimHz);
        past = dot(world.carPosition(*car), armDirection(map, to)) > 40.0F;
    }
    CHECK(past);
}

} // namespace

TEST_CASE("an AI car drives past a building that stands in its lane at a junction") {
    // The lanes run 1.5 m from the middle of the street, so the side of a car
    // is 2.4 m from it.
    SUBCASE("a corner just before the junction") {
        // It reaches 0.8 m into the car's way, right where the lane path ends
        // and the turns start.
        checkDrivesPast(crossCityWithBuilding({-14.0F, -12.0F}, {-6.5F, -1.6F}), kWest, kEast);
    }
    SUBCASE("a corner just past a left turn") {
        // It leaves a car on the lane 0.35 m of room. But the car's nose is
        // still coming round here, and its front corner swings wide (see
        // kNoseLag). It got caught, though no path touched the building.
        checkDrivesPast(crossCityWithBuilding({-20.0F, 2.75F}, {-9.0F, 12.0F}), kSouth, kWest);
    }
}

TEST_CASE("two cars never commit to a long group of zones from both ends") {
    float endGap = kRowGap;
    std::size_t groupNode = 0; // where the long group starts, for a car from the west
    SUBCASE("the whole row is one group") {
    }
    SUBCASE("a car leaves one group and commits to the long one in the same step") {
        // The outermost junction is a group of its own now. A car that
        // leaves it is so close to the next stop line that it must decide at
        // once.
        endGap = 31.0F;
        groupNode = 1;
    }
    CAPTURE(endGap);
    const CityMap map = rowCity(endGap);
    const Routes routes = solidRoutesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t west = edgeOf(map, kRowWest, 0);
    const std::size_t east = edgeOf(map, kRowEast, kRowCount - 1);
    const std::size_t middle = edgeOf(map, kRowSide - 1, kRowSide);
    REQUIRE(zones.bendsOf(middle).size() == 1);
    REQUIRE(zones.zoneOf(0));
    REQUIRE(zones.zoneOf(groupNode));

    // The tight zone runs from x = -edge to x = edge. A car at the stop line
    // of the long group does not see it: its path window is too short. But
    // the zone is in its group.
    const JunctionZone& stretch = zones.zones()[zones.bendsOf(middle)[0]];
    REQUIRE(stretch.tight);
    const float edge = stretch.line.back().x + stretch.radius;
    const float line = map.graph.nodes[groupNode].x -
                       zones.zones()[*zones.zoneOf(groupNode)].radius - kStopLineGap;
    REQUIRE(-edge - line > kMinWindowAhead);

    // Two cars start from the two ends of the row, each just before its stop
    // line. They would get to the stretch at the same moment. If neither one
    // had asked for it yet when it set off, they would meet in it, nose to
    // nose. The second car starts a little farther back.
    const float first = stationBeforeLine(routes, zones.zones()[*zones.zoneOf(0)], west, 0.2F, 0);
    for (const float later : {0.0F, 5.0F, 10.0F}) {
        CAPTURE(later);
        checkTakeTurns(map, {west, first, 1, edge}, {east, first - later, 2, -edge}, 60);
    }
}

TEST_CASE("two cars that meet where a wall leaves room for one take turns, and never touch") {
    const std::size_t aToB = 0;
    const std::size_t bToA = 1;
    // A lane's stations start at its first point, at x = -50 or x = 50.
    SUBCASE("a short stretch: both cars get there at the same moment") {
        checkTakeTurns(tightCity(-4.0F, 4.0F), {aToB, 20.0F, 1, 25.0F}, {bToA, 20.0F, 2, -25.0F});
    }
    SUBCASE("a long stretch") {
        checkTakeTurns(tightCity(-12.0F, 12.0F), {aToB, 10.0F, 1, 32.0F}, {bToA, 10.0F, 2, -32.0F});
    }
    SUBCASE("a car that comes through a junction first counts before it is near") {
        // Two 6 m streets cross. A building stands in the way on the east
        // arm, 32 m from the junction. The first car comes from the west
        // and drives straight on. The junction and the stretch lie close
        // together, so it asks for both at once, and it goes first. It is
        // then still far from the stretch. The second car stands at the
        // other end, on its way west. In the junction, the two lanes lie
        // 3 m apart, so the two cars do not conflict there. But the second
        // car must not drive in now: they would meet in the stretch.
        CityMap map = crossCity(false, true);
        MapBuilding building;
        building.height = 9.0F;
        building.footprint = {{32.0F, -8.0F}, {42.0F, -8.0F}, {42.0F, -0.9F}, {32.0F, -0.9F}};
        map.buildings.push_back(std::move(building));
        const Routes routes = solidRoutesOf(map);
        const JunctionZones zones(map, routes);
        const std::size_t west = edgeOf(map, kWest, kCenter);
        const std::size_t east = edgeOf(map, kEast, kCenter);
        REQUIRE(zones.bendsOf(east).size() == 1);
        REQUIRE(zones.zoneOf(kCenter));

        // The first car stands just before its stop line. The second one is
        // 1 m from its own line, so it goes a moment later. The lane from
        // the east starts at x = kArm, and the stretch's zone ends at `edge`.
        const float first =
            stationBeforeLine(routes, zones.zones()[*zones.zoneOf(kCenter)], west, 0.2F);
        float edge = 40.0F;
        while (zones.zonesAt({edge, 0.0F}) == std::vector{zones.bendsOf(east)[0]}) {
            edge += 0.1F;
        }
        const float second = kArm - edge - kStopLineGap - kCarHalfSize.x - 1.0F;
        checkTakeTurns(map,
                       {.edge = west,
                        .station = first,
                        .seed = seedFor(routes, west, edgeOf(map, kCenter, kEast)),
                        .pastX = edge},
                       {.edge = east,
                        .station = second,
                        .seed = seedFor(routes, east, edgeOf(map, kCenter, kWest)),
                        .pastX = 0.0F});
    }
}

// Which of the city's lanes come too close to the oncoming lane, and whether
// a zone covers every such spot. It is skipped by default, because it reads
// a big file. Run it with:
//   haganav_tests --no-skip --test-case="*close to the oncoming lane*"
TEST_CASE("list the city's lanes that come too close to the oncoming lane" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed);
    const Routes routes(map, buildLanes(map, parked, kCarHalfSize),
                        [&solids](const TurnedBox& box) {
                            return solids.overlapsBox(box, SolidFilter::CarBlockers);
                        });
    const JunctionZones zones(map, routes);
    std::size_t tight = 0;
    std::size_t bare = 0; // tight outside every zone somewhere
    for (std::size_t e = 0; e < routes.edges().size(); ++e) {
        const std::optional<std::size_t> back = routes.reverseOf(e);
        if (!back || *back < e || !routes.usable(e) || !routes.usable(*back)) {
            continue; // seen already, or no two AI cars meet there
        }
        const std::vector<Vec2> other = pointsOf(lanePath(routes, *back));
        float closest = std::numeric_limits<float>::infinity();
        Vec2 at;
        bool outside = false;
        for (const Vec2 p : pointsOf(lanePath(routes, e))) {
            const float gap = trackGap(std::vector<Vec2>{p}, other);
            outside = outside || (gap < kTightLaneGap && !zones.contains(p));
            if (gap < closest) {
                closest = gap;
                at = p;
            }
        }
        if (closest < kTightLaneGap) {
            ++tight;
            bare += outside ? 1 : 0;
            MESSAGE("lanes " << e << " and " << *back << " come within " << closest << " m at ("
                             << at.x << ", " << at.y << ")" << (outside ? ", with no zone" : ""));
        }
    }
    MESSAGE(tight << " pairs of lanes come too close, " << bare << " of them outside every zone; "
                  << std::ranges::count_if(zones.zones(), &JunctionZone::tight) << " tight zones");
    CHECK(tight > 0);
    CHECK(bare == 0);
}

// --- Bends of many small corners (#274) -------------------------------------------------

namespace {

// One corner of a street, `after` meters past the corner before it. It turns
// by `degrees`: above zero to the left, below zero to the right.
struct SmallCorner {
    float after = 0.0F;
    float degrees = 0.0F;
};

// Half the length of the top street of longCity().
constexpr float kLongHalf = 150.0F;

// A loop like loopCity(), but with a long top street from C, in the east,
// over `corners` to A.
CityMap longCity(const std::vector<Vec2>& corners) {
    return loopCity(
        kNarrowWidth, corners, false,
        {Vec2{-kLongHalf, -kLoopHalf}, {kLongHalf, -kLoopHalf}, {kLongHalf, kLoopHalf}});
}

// Adds a narrow two-way street between two nodes.
void addNarrowStreet(CityMap& map, std::size_t from, std::size_t to, std::vector<Vec2> points) {
    float length = 0.0F;
    for (std::size_t k = 0; k + 1 < points.size(); ++k) {
        length += lengthOf(sub(points[k + 1], points[k]));
    }
    const std::size_t road = map.roads.size();
    map.graph.edges.push_back({from, to, length, road});
    map.graph.edges.push_back({to, from, length, road});
    map.roads.push_back(makeRoad(std::move(points), false));
    map.roads.back().width = kNarrowWidth;
}

// The corners of a street that runs west from `at` to x = `end`. The last one
// is where it ends.
std::vector<Vec2> windingStreet(Vec2 at, const std::vector<SmallCorner>& corners, float end) {
    std::vector<Vec2> points;
    float heading = 180.0F; // degrees, west
    for (const SmallCorner& corner : corners) {
        const float angle = heading * std::numbers::pi_v<float> / 180.0F;
        at = add(at, scaled(Vec2{std::cos(angle), std::sin(angle)}, corner.after));
        heading += corner.degrees;
        points.push_back(at);
    }
    const float rise = std::tan(heading * std::numbers::pi_v<float> / 180.0F);
    points.push_back({end, at.y + (rise * (end - at.x))});
    return points;
}

// loopCity() with small corners in the top street. A car from C drives west
// along it, turns at each small corner, and comes to the sharp corner far in
// the west. The first small corner lies `corners[0].after` meters from C.
CityMap windingCity(const std::vector<SmallCorner>& corners) {
    return loopCity(kNarrowWidth, windingStreet({kLoopHalf, kLoopHalf}, corners, -kLoopHalf));
}

// The first zone inside the top street that a car from C comes to.
const JunctionZone& firstBend(const JunctionZones& zones, const CityMap& map) {
    const std::span<const std::size_t> bends = zones.bendsOf(edgeOf(map, kLoopC, kLoopA));
    REQUIRE_FALSE(bends.empty());
    return zones.zones()[bends.front()];
}

// A street that turns 60 degrees to the right in four small corners, and then
// back to the left. No corner alone passes kBendZoneDegrees. It is like the
// street in the north-east of Rosh HaAyin where two cars crashed.
const std::vector<SmallCorner> kSBend{{35.0F, -15.0F}, {4.0F, -15.0F}, {4.0F, -15.0F},
                                      {4.0F, -15.0F},  {6.0F, 15.0F},  {4.0F, 15.0F},
                                      {4.0F, 15.0F},   {4.0F, 15.0F}};

} // namespace

TEST_CASE("a bend of many small corners gets one bend zone") {
    // The sharp corner in the west always has a zone. So a street with no
    // other bend has one zone.
    const auto zoneCount = [](const std::vector<SmallCorner>& corners) {
        const CityMap map = windingCity(corners);
        const JunctionZones zones(map, routesOf(map));
        return zones.bendsOf(edgeOf(map, kLoopC, kLoopA)).size();
    };

    SUBCASE("small corners close together make a bend") {
        const std::vector<SmallCorner> corners{{40.0F, -12.0F}, {3.0F, -12.0F}, {3.0F, -12.0F}};
        const CityMap map = windingCity(corners);
        const Routes routes = routesOf(map);
        const JunctionZones zones(map, routes);
        CHECK(zoneCount(corners) == 2);
        const JunctionZone& zone = firstBend(zones, map);
        CHECK(zone.radius == kBendZoneRadius);
        CHECK_FALSE(zone.line.empty());
        // The zone covers every corner of the bend, and the lane the other
        // way has the same one.
        const std::vector<Vec2>& points = map.roads.back().points;
        for (std::size_t k = 1; k <= corners.size(); ++k) {
            CHECK(zones.contains(points[k]));
        }
        const std::size_t back = edgeOf(map, kLoopA, kLoopC);
        CHECK(&zones.zones()[zones.bendsOf(back).back()] == &zone);
    }
    SUBCASE("one corner of 17 degrees is a bend, and one of 14 degrees is not") {
        CHECK(zoneCount({{40.0F, -17.0F}}) == 2);
        CHECK(zoneCount({{40.0F, -14.0F}}) == 1);
    }
    SUBCASE("one or two small corners are not enough") {
        CHECK(zoneCount({{40.0F, -12.0F}}) == 1);
        CHECK(zoneCount({{40.0F, -9.0F}, {3.0F, -9.0F}}) == 1);
    }
    SUBCASE("the same corners far apart make a wide curve, and no bend") {
        CHECK(zoneCount({{30.0F, -12.0F}, {10.0F, -12.0F}, {10.0F, -12.0F}}) == 1);
    }
    SUBCASE("a line that wobbles makes no bend") {
        CHECK(zoneCount({{40.0F, -12.0F}, {3.0F, 12.0F}, {3.0F, -12.0F}, {3.0F, 12.0F}}) == 1);
    }
    SUBCASE("the zone leaves out corners before and after the bend") {
        // The first and last corners turn the street back, so that the corner
        // in the west does not get so sharp that the lanes pinch there.
        const CityMap map = windingCity(
            {{15.0F, 14.0F}, {20.0F, -12.0F}, {3.0F, -12.0F}, {3.0F, -12.0F}, {20.0F, 14.0F}});
        const JunctionZones zones(map, routesOf(map));
        CHECK(firstBend(zones, map).line.size() == 3);
    }
    SUBCASE("the zone leaves out a slight corner that turns the same way") {
        const CityMap map = windingCity({{15.0F, 14.0F},
                                         {20.0F, -3.0F},
                                         {5.0F, -12.0F},
                                         {3.0F, -12.0F},
                                         {3.0F, -12.0F},
                                         {20.0F, 14.0F}});
        const JunctionZones zones(map, routesOf(map));
        CHECK(firstBend(zones, map).line.size() == 3);
    }
    SUBCASE("the two halves of an S-bend share a zone") {
        const CityMap map = windingCity(kSBend);
        const JunctionZones zones(map, routesOf(map));
        CHECK(zoneCount(kSBend) == 2);
        const std::vector<Vec2>& points = map.roads.back().points;
        const Vec2 between = scaled(add(points[4], points[5]), 0.5F);
        CHECK(zones.contains(between));
    }
}

TEST_CASE("a long bend between two tight stretches joins both into one zone") {
    // Four corners, 6 m apart. A building reaches into the street 18 m before
    // the first one, and another one 18 m after the last one. They lie too
    // far apart to share a zone (kTightMerge) without the bend.
    CityMap map = longCity(windingStreet(
        {kLongHalf, kLoopHalf}, {{140.0F, -20.0F}, {6.0F, -20.0F}, {6.0F, 20.0F}, {6.0F, 20.0F}},
        -kLongHalf));
    const std::vector<Vec2>& points = map.roads.back().points; // C, then the corners
    const auto wallAt = [&map](Vec2 at, Vec2 along) {
        const Vec2 way = scaled(along, 1.0F / lengthOf(along)); // the way west
        const Vec2 south{-way.y, way.x};
        const auto corner = [&](float ahead, float side) {
            return add(at, add(scaled(way, ahead), scaled(south, side)));
        };
        const float curb = kNarrowWidth / 2.0F;
        MapBuilding building;
        building.height = 9.0F;
        building.footprint = {corner(-0.5F, curb - kPoke), corner(-0.5F, curb + 5.0F),
                              corner(0.5F, curb + 5.0F), corner(0.5F, curb - kPoke)};
        map.buildings.push_back(std::move(building));
    };
    const auto wallNear = [&](std::size_t corner, std::size_t toward) {
        const Vec2 way = sub(points[toward], points[corner]);
        const Vec2 at = add(points[corner], scaled(way, 18.0F / lengthOf(way)));
        wallAt(at, toward > corner ? way : scaled(way, -1.0F));
    };
    wallNear(1, 0);
    wallNear(4, 5);
    const JunctionZones zones(map, solidRoutesOf(map));
    CHECK(zones.bendsOf(edgeOf(map, kLoopC, kLoopA)).size() == 2); // this one, and the west corner
    CHECK(firstBend(zones, map).tight);
}

TEST_CASE("a bend that runs through a node with two arms gets one zone at the node") {
    // The top street comes from C and ends at a new node, in the middle of a
    // bend. The next street goes on from there. No corner alone is sharp.
    CityMap map = windingCity({{40.0F, -12.0F}, {4.0F, -12.0F}, {4.0F, -12.0F}});
    const std::vector<Vec2> points = map.roads.back().points; // C, the corners, the west, A
    std::vector<RoadEdge>& edges = map.graph.edges;
    edges.resize(edges.size() - 2); // the street from C to A, both ways
    map.roads.pop_back();
    const std::size_t middle = map.graph.nodes.size();
    map.graph.nodes.push_back(points[2]); // the second small corner
    addNarrowStreet(map, kLoopC, middle, {points.begin(), points.begin() + 3});
    addNarrowStreet(map, middle, kLoopA, {points.begin() + 2, points.end()});

    SUBCASE("cars have room to pass at the corner of a wide street, so the zone leaves it out") {
        map.roads.back().width = 9.0F;
        const JunctionZones zones(map, routesOf(map));
        REQUIRE(zones.zoneOf(middle));
        CHECK(zones.zones()[*zones.zoneOf(middle)].line.size() == 2);
        return;
    }
    const JunctionZones zones(map, routesOf(map));
    REQUIRE(zones.zoneOf(middle));
    const JunctionZone& zone = zones.zones()[*zones.zoneOf(middle)];
    CHECK(zone.radius == kBendZoneRadius);
    REQUIRE(zone.line.size() == 3);
    // It reaches along both streets. So the corners there need no other zone.
    CHECK(lengthOf(sub(zone.line.front(), points[1])) < 1.5F);
    CHECK(lengthOf(sub(zone.line.back(), points[3])) < 1.5F);
    CHECK(zones.bendsOf(edgeOf(map, kLoopC, middle)).empty());
    CHECK(zones.bendsOf(edgeOf(map, middle, kLoopA)).size() == 1); // the sharp corner
}

TEST_CASE("two cars that meet in an S-bend of small corners take turns, and never touch") {
    const CityMap map = windingCity(kSBend);
    const Routes routes = routesOf(map);
    const std::size_t west = edgeOf(map, kLoopC, kLoopA);
    const std::size_t east = edgeOf(map, kLoopA, kLoopC);
    // How far each lane runs to the middle of the S-bend.
    const std::vector<Vec2>& points = map.roads.back().points;
    const Vec2 middle = scaled(add(points[4], points[5]), 0.5F);
    const auto stationOf = [&](std::size_t edge) {
        const std::vector<PathPoint> path = lanePath(routes, edge);
        const std::optional<PathProjection> spot = closestOnPath(path, middle);
        REQUIRE(spot);
        return spot->distance + routes.trim(edge)->start;
    };
    for (const float later : {-6.0F, -4.0F, -2.0F, 0.0F, 2.0F, 4.0F, 6.0F}) {
        CAPTURE(later);
        checkTakeTurns(map, {east, stationOf(east) - 35.0F, 1, middle.x + 25.0F},
                       {west, stationOf(west) - 35.0F - later, 2, middle.x - 25.0F});
    }
}

TEST_CASE("a car that appears near a narrow bend never touches the oncoming car") {
    // The bend of #269, at (-655,116) in Rosh HaAyin: two corners of less
    // than 20 degrees, 14.8 m apart. A new car appeared right in the bend, about
    // 10 m in front of an oncoming car. That car braked, but too late.
    const CityMap map = windingCity({{35.0F, -18.2F}, {14.8F, 15.9F}});
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t west = edgeOf(map, kLoopC, kLoopA);
    const std::size_t east = edgeOf(map, kLoopA, kLoopC);
    const std::vector<PathPoint> westPath = lanePath(routes, west);
    const std::vector<PathPoint> eastPath = lanePath(routes, east);
    const std::vector<Vec2>& points = map.roads.back().points;
    const Vec2 middle = scaled(add(points[1], points[2]), 0.5F);
    const std::optional<PathProjection> westBend = closestOnPath(westPath, middle);
    const std::optional<PathProjection> eastBend = closestOnPath(eastPath, middle);
    REQUIRE(westBend);
    REQUIRE(eastBend);

    int tried = 0;
    for (float along = -24.0F; along <= 24.0F; along += 2.0F) {
        // The spawner keeps this far from every zone (see Traffic::spawn()).
        const float station = westBend->distance + along;
        const Vec2 spot = pointAlongPath(westPath, station);
        if (zones.contains(spot, kStopLineGap + kCarHalfSize.x)) {
            continue;
        }
        ++tried;
        for (const float apart : {8.0F, 10.0F, 12.0F, 14.0F, 18.0F}) {
            CAPTURE(along);
            CAPTURE(apart);
            World world(map);
            quiet(world);
            // The oncoming car drives up to the spot. Then the new car appears.
            const std::optional<std::size_t> oncoming = world.startTrafficCar(
                east, eastBend->distance - 45.0F + routes.trim(east)->start, 1);
            REQUIRE(oncoming);
            const auto distance = [&] { return lengthOf(sub(world.carPosition(*oncoming), spot)); };
            for (int step = 0; step < 15 * kSimHz && distance() > apart; ++step) {
                stepChecked(world);
            }
            REQUIRE(distance() <= apart);
            const std::optional<std::size_t> newCar =
                world.startTrafficCar(west, station + routes.trim(west)->start, 2);
            REQUIRE(newCar);
            for (int step = 0; step < 10 * kSimHz; ++step) {
                CAPTURE(step);
                stepChecked(world);
                REQUIRE_FALSE(boxTouchesBox(carBox(world, *newCar), carBox(world, *oncoming)));
            }
        }
    }
    CHECK(tried > 0);
}

TEST_CASE("a committed car counts at a bend zone before it is near") {
    // The east arm of the junction starts 6 m wide. After 20 m it gets
    // narrow and bends. The junction and the bend lie close together, so a
    // car from the west asks for both at once. It is then still far from the
    // bend. A second car stands at the other end of the bend. In the junction, the
    // two lanes lie 3 m apart, so the two cars do not conflict there. But the
    // second car must not drive in now: they would meet in the bend.
    CityMap map = crossCity(false, true);
    const std::size_t narrow = map.graph.nodes.size(); // where the street gets narrow
    const Vec2 start{20.0F, 0.0F};
    map.graph.nodes.push_back(start);
    map.roads[0].points = {map.graph.nodes[kWest], map.graph.nodes[kCenter], start};
    for (RoadEdge& edge : map.graph.edges) {
        if (edge.road == 0 && (edge.from == kEast || edge.to == kEast)) {
            (edge.from == kEast ? edge.from : edge.to) = narrow;
            edge.length = start.x;
        }
    }
    const std::vector<Vec2> bend{{26.0F, 0.0F}, {34.0F, 6.0F}};
    const std::size_t road = map.roads.size();
    map.roads.push_back(makeRoad({start, bend[0], bend[1], map.graph.nodes[kEast]}, false));
    map.roads.back().width = kNarrowWidth;
    const float length = lengthOf(sub(bend[0], start)) + lengthOf(sub(bend[1], bend[0])) +
                         lengthOf(sub(map.graph.nodes[kEast], bend[1]));
    map.graph.edges.push_back({narrow, kEast, length, road});
    map.graph.edges.push_back({kEast, narrow, length, road});

    const Routes routes = solidRoutesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t west = edgeOf(map, kWest, kCenter);
    const std::size_t east = edgeOf(map, kEast, narrow);
    REQUIRE(zones.bendsOf(east).size() == 1);
    REQUIRE(zones.zones()[zones.bendsOf(east)[0]].bend);

    // The first car stands just before its stop line. The second one stands
    // a little before its own line, so it goes a moment later.
    const float first =
        stationBeforeLine(routes, zones.zones()[*zones.zoneOf(kCenter)], west, 0.2F);
    const std::optional<PathProjection> corner = closestOnPath(lanePath(routes, east), bend[1]);
    REQUIRE(corner);
    const float line = corner->distance + routes.trim(east)->start - kBendZoneRadius -
                       kStopLineGap - kCarHalfSize.x;
    for (const float later : {1.0F, 3.0F, 5.0F}) {
        CAPTURE(later);
        checkTakeTurns(map,
                       {.edge = west,
                        .station = first,
                        .seed = seedFor(routes, west, edgeOf(map, kCenter, narrow)),
                        .pastX = 50.0F},
                       {.edge = east, .station = line - later, .seed = 1, .pastX = 15.0F});
    }
}

// --- Room to wait between two zones -----------------------------------------------------

namespace {

// What lies on the street after its first bend.
enum class Second : std::uint8_t { Bend, Tight, Junction };

// The city of longCity(). Its top street bends by `degrees` in the middle. `apart` meters farther
// west comes a second narrow spot: a bend back, a wall that reaches into the street, or a junction
// with a side street.
CityMap pairCity(float degrees, float apart, Second second) {
    const float angle = degrees * std::numbers::pi_v<float> / 180.0F;
    const Vec2 onward{-std::cos(angle), std::sin(angle)};
    const Vec2 bend{apart / 2.0F, kLoopHalf};
    const Vec2 spot = add(bend, scaled(onward, apart));
    // The street always turns back west, so that its last corner is no
    // sharper than 90 degrees. After a wall or a junction, that is far away.
    const Vec2 back = second == Second::Bend ? spot : add(bend, scaled(onward, 110.0F));
    const std::vector<Vec2> corners{bend, back, {-kLongHalf, back.y}};
    CityMap map = longCity(corners);
    if (second == Second::Tight) {
        // A building on the south side. It reaches kPoke into the street.
        const Vec2 south{-onward.y, onward.x};
        const auto corner = [&](float along, float side) {
            return add(spot, add(scaled(onward, along), scaled(south, side)));
        };
        const float curb = kNarrowWidth / 2.0F;
        MapBuilding building;
        building.height = 9.0F;
        building.footprint = {corner(-1.0F, curb - kPoke), corner(-1.0F, curb + 5.0F),
                              corner(1.0F, curb + 5.0F), corner(1.0F, curb - kPoke)};
        map.buildings.push_back(std::move(building));
    }
    if (second == Second::Junction) {
        // The top street gets a node at `spot`, and a side street runs from
        // there to B.
        map.roads.pop_back();
        map.graph.edges.resize(map.graph.edges.size() - 2);
        const std::size_t node = map.graph.nodes.size();
        map.graph.nodes.push_back(spot);
        const std::vector<Vec2>& at = map.graph.nodes;
        addNarrowStreet(map, kLoopC, node, {at[kLoopC], bend, spot});
        addNarrowStreet(map, node, kLoopA, {spot, back, corners.back(), at[kLoopA]});
        addNarrowStreet(map, node, kLoopB, {spot, {spot.x, 10.0F}, at[kLoopB]});
    }
    return map;
}

// Sends `count` cars from each side along the top street of pairCity(). The
// cars from the east start `later` meters farther back. All of them must get
// through, and none may ever stand where the oncoming cars cannot pass it.
void checkPairFlows(const CityMap& map, float apart, int count, float later) {
    const Routes routes = solidRoutesOf(map);
    const JunctionZones zones(map, routes);
    const auto lane = [&map](std::size_t from) {
        const auto edge = std::ranges::find_if(map.graph.edges, [from](const RoadEdge& e) {
            return e.from == from && e.to != kLoopB; // not on the way to B
        });
        REQUIRE(edge != map.graph.edges.end());
        return static_cast<std::size_t>(edge - map.graph.edges.begin());
    };
    const std::size_t west = lane(kLoopC);
    const std::size_t east = lane(kLoopA);
    // The station of the lane where it is `x` meters east of the middle.
    const auto stationAt = [&routes](std::size_t edge, float x) {
        const std::vector<PathPoint> path = lanePath(routes, edge);
        const auto closest = std::ranges::min_element(path, {}, [x](const PathPoint& p) {
            return p.point.y < 0.0F ? std::numeric_limits<float>::infinity()
                                    : std::abs(p.point.x - x);
        });
        return pathStations(path)[static_cast<std::size_t>(closest - path.begin())] +
               routes.trim(edge)->start;
    };
    constexpr float kBefore = 28.0F; // from the first car to the first narrow spot
    constexpr float kSpacing = 9.0F;

    World world(map);
    quiet(world);
    struct Driven {
        std::size_t car = 0;
        bool west = false;
        bool past = false;
    };
    std::vector<Driven> cars;
    for (int k = 0; k < count; ++k) {
        const float behind = kSpacing * static_cast<float>(k);
        const auto a = world.startTrafficCar(
            west, stationAt(west, (apart / 2.0F) + kBefore) - later - behind, 1);
        const auto b =
            world.startTrafficCar(east, stationAt(east, -(apart / 2.0F) - kBefore) - behind, 1);
        REQUIRE(a);
        REQUIRE(b);
        cars.push_back({.car = *a, .west = true});
        cars.push_back({.car = *b, .west = false});
    }
    const float reach = (apart / 2.0F) + 20.0F;
    for (int step = 0; step < 90 * kSimHz && !std::ranges::all_of(cars, &Driven::past); ++step) {
        CAPTURE(step);
        stepChecked(world);
        for (Driven& driven : cars) {
            const Vec2 at = world.carPosition(driven.car);
            driven.past = driven.past || (driven.west ? at.x < -reach : at.x > reach) ||
                          at.y < kLoopHalf - 20.0F; // it took the side street
            const bool stands = speedOf(world, driven.car) <= kCarStopSpeed && step > kSimHz;
            CAPTURE(driven.car);
            REQUIRE_FALSE((stands && std::ranges::any_of(zones.zonesAt(at), [&](std::size_t z) {
                               return zones.zones()[z].noPassing();
                           })));
        }
    }
    CHECK(std::ranges::all_of(cars, &Driven::past));
}

} // namespace

TEST_CASE("each car that has to wait needs a queue space more") {
    CHECK(roomToWait(0) == kChainRoom); // with less room, the zones are one group
    CHECK(roomToWait(1) - roomToWait(0) == doctest::Approx(kQueueSpace));
    CHECK(roomToWait(4) - roomToWait(3) == doctest::Approx(kQueueSpace));
    // A car's own length and the gap that it keeps fit in one space.
    CHECK(kQueueSpace > (2.0F * kCarHalfSize.x) + kStandstillGap);
}

TEST_CASE("cars from both sides never lock up between two narrow spots") {
    float degrees = 17.0F;
    Second second = Second::Bend;
    float extra = 0.0F; // a tight zone reaches farther than a bend's
    SUBCASE("two gentle bends") {
    }
    SUBCASE("two sharp bends") {
        degrees = 25.0F;
    }
    SUBCASE("a bend and a tight stretch") {
        second = Second::Tight;
        extra = 8.0F;
    }
    SUBCASE("a bend and a junction") {
        second = Second::Junction;
    }
    struct Queue {
        float apart = 0.0F;
        int count = 0;
    };
    // The first gap has room for one car, the second one for two. The last
    // one has room for more cars than come.
    for (const auto& [apart, count] : {Queue{28.0F, 3}, Queue{36.0F, 3}, Queue{64.0F, 5}}) {
        CAPTURE(apart);
        CAPTURE(count);
        checkPairFlows(pairCity(degrees, apart + extra, second), apart + extra, count, 3.0F);
    }
}

TEST_CASE("a car counts the room up to a zone that its path did not reach yet") {
    // Three bends, 20 m apart, make one long group. The next bend comes 32 m
    // later. A lane ends between them, at a node with two arms, so the path
    // of a car that asks at the first bend can end there.
    const float slope = std::tan(17.0F * std::numbers::pi_v<float> / 180.0F);
    const std::array<Vec2, 4> bends{Vec2{70.0F, 50.0F},
                                    {50.0F, 50.0F + (20.0F * slope)},
                                    {30.0F, 50.0F + (20.0F * slope)},
                                    {-1.0F, 50.0F + (51.0F * slope)}};
    const Vec2 middle{10.0F, 50.0F + (40.0F * slope)}; // the node
    const Vec2 west{-kLongHalf, bends[3].y};
    CityMap map = longCity({});
    map.roads.pop_back();
    map.graph.edges.resize(map.graph.edges.size() - 2);
    const std::size_t node = map.graph.nodes.size();
    map.graph.nodes.push_back(middle);
    const Vec2 c = map.graph.nodes[kLoopC];
    addNarrowStreet(map, kLoopC, node, {c, bends[0], bends[1], bends[2], middle});
    addNarrowStreet(map, node, kLoopA, {middle, bends[3], west, map.graph.nodes[kLoopA]});
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t street = edgeOf(map, kLoopC, node);
    REQUIRE(zones.bendsOf(street).size() == 3);

    // The player stands in the last bend, so every car has to wait there.
    World world(map);
    quiet(world);
    world.placePlayer(bends[3]);
    std::vector<std::size_t> cars;
    for (int k = 0; k < 5; ++k) {
        const auto car = world.startTrafficCar(street, 50.0F - (9.0F * static_cast<float>(k)), 1);
        REQUIRE(car);
        cars.push_back(*car);
    }
    for (int step = 0; step < 40 * kSimHz; ++step) {
        stepChecked(world);
    }
    // The first cars wait in the gap. The others wait before the long group,
    // and no car reaches back into it.
    int inGap = 0;
    for (const std::size_t car : cars) {
        CAPTURE(car);
        const Vec2 at = world.carPosition(car);
        const float heading = world.carHeading(car);
        const Vec2 rear =
            sub(at, scaled(Vec2{std::cos(heading), std::sin(heading)}, kCarHalfSize.x));
        CHECK(speedOf(world, car) <= kCarStopSpeed);
        CHECK(zones.zonesAt(at).empty());
        CHECK(zones.zonesAt(rear).empty());
        inGap += at.x < bends[2].x ? 1 : 0;
    }
    CHECK(inGap >= 1);
    CHECK(inGap < 5);
}

// --- Still cars near a zone (#246) ----------------------------------------------------

namespace {

constexpr float kHeadSouth = -std::numbers::pi_v<float> / 2.0F;

// The first `count` parked cars of the world. A test moves them into the
// lanes, where they stand still for good: nobody drives them.
std::vector<std::size_t> parkedCars(const World& world, std::size_t count) {
    std::vector<std::size_t> found;
    for (std::size_t i = 0; i < world.carCount() && found.size() < count; ++i) {
        if (!world.carIsTraffic(i) && world.carActive(i)) {
            found.push_back(i);
        }
    }
    REQUIRE(found.size() == count);
    return found;
}

// Where a car stands on the lane from the north into the center, facing
// south, with its front bumper `gap` meters before the edge of `zone`
// (below zero: inside it).
Vec2 northOfZone(const Routes& routes, const CityMap& map, const JunctionZone& zone, float gap) {
    const float laneX = routes.lanes()[edgeOf(map, kNorth, kCenter)].points.front().x;
    return {laneX, zone.radius + gap + kCarHalfSize.x};
}

// Where a car stands.
struct Spot {
    std::size_t car = 0;
    Vec2 position;
    float heading = 0.0F;
};

// Puts one of the first three cars of `still` on each way out of the center
// of crossCity(true, true) for a car from the north, just past the zone. It
// gives the spots where they stood before.
std::vector<Spot> fillWaysOut(World& world, const Routes& routes, const CityMap& map,
                              const JunctionZone& center, std::span<const std::size_t> still) {
    const float past = center.radius + kCarHalfSize.x + 2.0F;
    const std::array<Node, 3> exits{kWest, kEast, kSouth};
    REQUIRE(still.size() >= exits.size());
    std::vector<Spot> before;
    for (std::size_t k = 0; k < exits.size(); ++k) {
        const std::size_t car = still[k];
        const Vec2 out = armDirection(map, exits[k]);
        const Vec2 laneStart = routes.lanes()[edgeOf(map, kCenter, exits[k])].points.front();
        // The lane's line, `past` meters out from the center.
        const Vec2 side = sub(laneStart, scaled(out, dot(laneStart, out)));
        before.push_back({car, world.carPosition(car), world.carHeading(car)});
        world.placeCar(car, add(side, scaled(out, past)), std::atan2(out.y, out.x));
    }
    return before;
}

// Puts each car back on its spot.
void putBack(World& world, std::span<const Spot> spots) {
    for (const Spot& spot : spots) {
        world.placeCar(spot.car, spot.position, spot.heading);
    }
}

// How one AI car got on in `seconds`. Every broken rule fails the test.
struct Trip {
    int detours = 0;           // how many it began
    bool onDetour = false;     // it was on one at the end
    float longestStand = 0.0F; // seconds
};

Trip watchTrip(World& world, std::size_t car, float seconds) {
    Trip trip;
    int stood = 0;
    for (int step = 0; step < static_cast<int>(seconds * kSimHz); ++step) {
        stepChecked(world);
        const bool on = world.trafficOnDetour(car);
        trip.detours += on && !trip.onDetour ? 1 : 0;
        trip.onDetour = on;
        stood = speedOf(world, car) <= kCarStopSpeed ? stood + 1 : 0;
        trip.longestStand = std::max(trip.longestStand, static_cast<float>(stood) / kSimHz);
    }
    return trip;
}

// True if a car that came from the north is past the still car at
// `stillAt` on that lane: its rear bumper is a meter beyond the still
// car's front bumper. A car that turned at the center is far south of it.
bool pastNorthCar(const World& world, std::size_t car, Vec2 stillAt) {
    return world.carPosition(car).y + kCarHalfSize.x < stillAt.y - kCarHalfSize.x - 1.0F;
}

// What a test saw while one AI car got past a still car.
struct StillPass {
    std::optional<float> seconds; // when it was past, if it got past
    bool touched = false;         // it touched the still car
    bool detoured = false;        // it was on a detour at some point
};

// Steps until `past()` holds, or `seconds` run out. Every broken rule
// fails the test.
template <typename Past>
StillPass passWithin(World& world, std::size_t car, std::size_t still, float seconds, Past past) {
    StillPass result;
    for (int step = 0; step < static_cast<int>(seconds * kSimHz); ++step) {
        stepChecked(world);
        result.touched = result.touched || boxTouchesBox(carBox(world, car), carBox(world, still));
        result.detoured = result.detoured || world.trafficOnDetour(car);
        if (past()) {
            result.seconds = static_cast<float>(step + 1) / kSimHz;
            return result;
        }
    }
    return result;
}

} // namespace

TEST_CASE("a car parked just before a junction is passed, and no car touches") {
    // A still car stands 5 m before the junction, in the lane from the
    // north. Every way around it ends in the zone. Before #246, no detour
    // could come near a zone, so the car behind it waited for good. Now it
    // takes its turn in the zone for the whole pass.
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::size_t still = parkedCars(world, 1).front();
    const Vec2 stillAt = northOfZone(routes, map, center, 5.0F);
    world.placeCar(still, stillAt, kHeadSouth);

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 30.0F), 1);
    REQUIRE(car);
    const StillPass pass =
        passWithin(world, *car, still, 30.0F, [&] { return pastNorthCar(world, *car, stillAt); });
    REQUIRE(pass.seconds);
    MESSAGE("past the still car after " << *pass.seconds << " s");
    CHECK(pass.detoured);
    CHECK_FALSE(pass.touched);
    CHECK(world.trafficContactSteps() == 0);
    CHECK(lengthOf(sub(world.carPosition(still), stillAt)) < 0.01F);
}

TEST_CASE("a car that the rules hold behind a car parked across its stop line drives around it") {
    // The still car's front is 1.5 m inside the zone. The car behind it
    // asks to enter, and rule 2 holds it: the still car is on its way.
    // Before #246, a held car never looked for a way around. Now it does.
    // Its way around runs into the zone, so it takes its turn there.
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::size_t still = parkedCars(world, 1).front();
    const Vec2 stillAt = northOfZone(routes, map, center, -1.5F);
    world.placeCar(still, stillAt, kHeadSouth);

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 20.0F), 1);
    REQUIRE(car);
    const StillPass pass =
        passWithin(world, *car, still, 30.0F, [&] { return pastNorthCar(world, *car, stillAt); });
    REQUIRE(pass.seconds);
    MESSAGE("past the still car after " << *pass.seconds << " s");
    CHECK(pass.detoured);
    CHECK_FALSE(pass.touched);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car parked just past a junction exit does not hold the queue for good") {
    // A still car stands on each lane out of the T, just past the zone, as
    // a car the player left there. Two AI cars come from the north, one
    // behind the other. Rule 2 holds each at its stop line: a car stands
    // on its way out. Before #246, they waited there for good. Now each
    // drives around the still car, from its stop line through the zone.
    const CityMap map = crossCity(true, false);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::vector<std::size_t> still = parkedCars(world, 2);
    const float past = center.radius + kCarHalfSize.x + 2.0F;
    std::vector<Vec2> stillAt;
    for (std::size_t k = 0; k < 2; ++k) {
        const bool west = k == 0;
        const std::size_t exit = edgeOf(map, kCenter, west ? kWest : kEast);
        stillAt.push_back({west ? -past : past, routes.lanes()[exit].points.front().y});
        world.placeCar(still[k], stillAt.back(), west ? std::numbers::pi_v<float> : 0.0F);
    }

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> first =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 5.0F), 1);
    const std::optional<std::size_t> second =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 17.0F), 2);
    REQUIRE(first);
    REQUIRE(second);
    const std::vector<std::size_t> queue{*first, *second};
    // A car is through once it is on the main road, with its rear bumper
    // beyond the front bumper of the still car on its side.
    const auto through = [&](std::size_t car) {
        const Vec2 at = world.carPosition(car);
        return std::abs(at.y) < kArm / 10.0F && std::abs(at.x) > past + (2.0F * kCarHalfSize.x);
    };
    std::vector<std::optional<float>> seconds(queue.size());
    bool touched = false;
    for (int step = 0; step < 60 * kSimHz; ++step) {
        stepChecked(world);
        for (std::size_t q = 0; q < queue.size(); ++q) {
            for (const std::size_t s : still) {
                touched = touched || boxTouchesBox(carBox(world, queue[q]), carBox(world, s));
            }
            if (!seconds[q] && through(queue[q])) {
                seconds[q] = static_cast<float>(step + 1) / kSimHz;
            }
        }
        if (seconds[0] && seconds[1]) {
            break;
        }
    }
    REQUIRE(seconds[0]);
    REQUIRE(seconds[1]);
    MESSAGE("through after " << *seconds[0] << " s and " << *seconds[1] << " s");
    CHECK_FALSE(touched);
    CHECK(world.trafficContactSteps() == 0);
    for (std::size_t k = 0; k < still.size(); ++k) {
        CHECK(lengthOf(sub(world.carPosition(still[k]), stillAt[k])) < 0.01F);
    }
}

TEST_CASE("a car that waits for its turn to pass gives the pass up when its way out fills") {
    // As in the first test, a still car stands before the junction.
    // The car behind it plans its way around, and waits for its turn in
    // the zone. A car from the north is minor, so it stands 1 s first.
    // In that second, still cars fill every way out of the junction. The
    // car can no longer take its turn, so it gives the detour up, and frees
    // the other lane. Once the way out is free again, it passes.
    //
    // With the still car 12.5 m before the junction, the detour ends just
    // before the zone. The car's front still reaches into the zone there. So
    // the car needs its turn too, and it must give the detour up as well.
    float gap = 0.0F;
    SUBCASE("the detour ends in the zone") {
        gap = 5.0F;
    }
    SUBCASE("the detour ends just before the zone") {
        gap = 12.5F;
    }
    CAPTURE(gap);
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::vector<std::size_t> parked = parkedCars(world, 4);
    const std::size_t still = parked[0];
    const Vec2 stillAt = northOfZone(routes, map, center, gap);
    world.placeCar(still, stillAt, kHeadSouth);

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 32.0F), 1);
    REQUIRE(car);
    bool waiting = false;
    for (int step = 0; step < 15 * kSimHz && !waiting; ++step) {
        stepChecked(world);
        waiting = world.trafficOnDetour(*car);
    }
    REQUIRE(waiting);
    const Vec2 waitedAt = world.carPosition(*car);

    const std::vector<Spot> homes =
        fillWaysOut(world, routes, map, center, std::span(parked).subspan(1));
    // It gives the detour up at once, and does not take a new one while
    // the way out is full. It stays where it waited.
    stepChecked(world);
    CHECK_FALSE(world.trafficOnDetour(*car));
    bool detoured = false;
    for (int step = 0; step < 5 * kSimHz; ++step) {
        stepChecked(world);
        detoured = detoured || world.trafficOnDetour(*car);
    }
    CHECK_FALSE(detoured);
    CHECK(lengthOf(sub(world.carPosition(*car), waitedAt)) < 0.1F);

    // The way out is free again.
    putBack(world, homes);
    const StillPass pass =
        passWithin(world, *car, still, 30.0F, [&] { return pastNorthCar(world, *car, stillAt); });
    CHECK(pass.seconds);
    CHECK_FALSE(pass.touched);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car does not wait for its turn to pass a still car for good") {
    // A car waits for its turn to pass a still car. Another car stands in
    // the zone, across its track, because the player stands in front of it.
    // The turn may never come. A car that waits holds the other lane for its
    // detour, and the other car may need that lane to leave (#242). So the
    // wait ends after kDetourGiveUpSteps.
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::size_t still = parkedCars(world, 1).front();
    const Vec2 stillAt = northOfZone(routes, map, center, 5.0F);
    world.placeCar(still, stillAt, kHeadSouth);

    // The other car comes from the west. It stands a few meters past its stop
    // line, 1.5 m before the player.
    const std::size_t west = edgeOf(map, kWest, kCenter);
    const std::optional<std::size_t> other =
        world.startTrafficCar(west, stationBeforeLine(routes, center, west, -5.0F), 1);
    REQUIRE(other);
    const Vec2 otherAt = world.carPosition(*other);
    world.placePlayer(add(otherAt, {kCarHalfSize.x + 1.5F, 0.0F}));

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 30.0F), 1);
    REQUIRE(car);
    int longest = 0; // the longest wait with a detour in hand, in steps
    int waited = 0;
    for (int step = 0; step < 40 * kSimHz; ++step) {
        stepChecked(world);
        waited = world.trafficOnDetour(*car) ? waited + 1 : 0;
        longest = std::max(longest, waited);
    }
    MESSAGE("waited for its turn for " << static_cast<float>(longest) / kSimHz << " s");
    CHECK(longest > 9 * kSimHz);
    CHECK(longest < 11 * kSimHz);
    CHECK_FALSE(world.trafficStranded(*car)); // it never left its lane

    // The player goes, the other car drives on, and the car passes.
    world.placePlayer({200.0F, 200.0F});
    const StillPass pass =
        passWithin(world, *car, still, 30.0F, [&] { return pastNorthCar(world, *car, stillAt); });
    CHECK(pass.seconds);
    CHECK_FALSE(pass.touched);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car on its way around a still car at a slight bend does not stop halfway") {
    // The still car stands where the street bends by 25 degrees. The path
    // around it turns there too. The gap rule looks straight ahead first, and
    // saw the still car there: a gap of zero. So the car stood beside it for
    // good, with room to drive on (#242).
    for (const float bend : {25.0F, -25.0F}) { // to the right, and to the left
        CAPTURE(bend);
        const float turn = bend * std::numbers::pi_v<float> / 180.0F;
        // The street from C runs west, and bends at x = 0.
        constexpr float kPastBend = 60.0F;
        const CityMap map = loopCity(
            6.5F, {{0.0F, kLoopHalf},
                   {-kPastBend * std::cos(turn), kLoopHalf + (kPastBend * std::sin(turn))}});
        const Routes routes = routesOf(map);
        const std::size_t edge = edgeOf(map, kLoopC, kLoopA);
        World world(map);
        quiet(world);
        // It faces back up the lane, so it is stranded for good.
        const std::optional<std::size_t> still = world.startTrafficCar(edge, 30.0F, 1);
        REQUIRE(still);
        const Vec2 stillAt{0.0F, routes.lanes()[edge].points.front().y};
        world.placeCar(*still, stillAt, -turn / 2.0F);
        const std::optional<std::size_t> car = world.startTrafficCar(edge, 22.0F, 1);
        REQUIRE(car);

        bool detoured = false;
        bool passed = false;
        int stood = 0;
        int longest = 0; // the longest stand on the detour, in steps
        for (int step = 0; step < 20 * kSimHz && !passed; ++step) {
            stepChecked(world);
            const bool on = world.trafficOnDetour(*car);
            detoured = detoured || on;
            stood = on && speedOf(world, *car) <= kCarStopSpeed ? stood + 1 : 0;
            longest = std::max(longest, stood);
            passed = world.carPosition(*car).x < stillAt.x - 15.0F;
        }
        CHECK(passed);
        CHECK(detoured);
        CHECK(longest < kSimHz);
        CHECK(world.trafficContactSteps() == 0);
    }
}

TEST_CASE("a car right at the far edge of a zone does not plan the same detour again and again") {
    // A still car stands just past a zone. The car behind it stands with its
    // rear bumper right at the zone's far edge. Its detour begins in the
    // zone by a hair. On the moved path, the car is already past the zone.
    // It used to drop the detour then, and to plan the same one again half
    // a second later, for good. (Three scenes from a scan in the review of
    // #246.) The car starts on its lane and passes the still car once. Then
    // it drives round the block. It is at the critical spot on lap two.
    struct Scene {
        std::string name;
        CityMap map;
        std::size_t from;
        std::size_t to;
        float station; // of the still car. The other car starts 14 m behind it.
        Vec2 stillAt;
        float stillHeading; // it faces back up the lane, so it is stranded for good
        std::uint32_t seed;
    };
    const std::vector<Scene> scenes{
        {"cross",
         crossCity(false, true),
         kNorth,
         kNe,
         21.8263F,
         {21.8263F, 78.5918F},
         -3.0783F,
         977755151},
        {"loop, A to C",
         loopCity(kNarrowWidth),
         kLoopA,
         kLoopC,
         19.8004F,
         {-48.4983F, -30.1996F},
         -1.9996F,
         81401886},
        {"loop, A to B",
         loopCity(kNarrowWidth),
         kLoopA,
         kLoopB,
         19.6226F,
         {-30.3774F, -50.6285F},
         -2.7565F,
         670319557},
    };
    for (const Scene& scene : scenes) {
        CAPTURE(scene.name);
        World world(scene.map);
        quiet(world);
        const std::size_t edge = edgeOf(scene.map, scene.from, scene.to);
        const std::optional<std::size_t> still = world.startTrafficCar(edge, scene.station, 5);
        REQUIRE(still);
        world.placeCar(*still, scene.stillAt, scene.stillHeading);
        const std::optional<std::size_t> car =
            world.startTrafficCar(edge, scene.station - 14.0F, scene.seed);
        REQUIRE(car);
        const Trip trip = watchTrip(world, *car, 80.0F);
        MESSAGE(scene.name << ": " << trip.detours << " detours, and the longest stand was "
                           << trip.longestStand << " s");
        CHECK(trip.detours == 2);   // one for each lap
        CHECK_FALSE(trip.onDetour); // it finished the second one
        CHECK(trip.longestStand < 5.0F);
        CHECK(world.trafficContactSteps() == 0);
    }
}

TEST_CASE("a car on a small block does not plan the same detour again and again") {
    // As in the test above, but the block is so small that the car's path
    // comes back to the zone it just left. That later visit is no part of
    // the detour, so the car must not wait for a turn there.
    const CityMap map =
        loopCity(kNarrowWidth, {{0.0F, 18.0F}}, false, {Vec2{}, {48.0F, 0.0F}, {48.0F, 18.0F}});
    const std::size_t edge = edgeOf(map, kLoopA, kLoopB);
    for (const float station : {19.5F, 19.6F, 19.7F}) {
        CAPTURE(station);
        World world(map);
        quiet(world);
        const std::optional<std::size_t> still = world.startTrafficCar(edge, station, 5);
        REQUIRE(still);
        // It faces back up the lane, so it is stranded for good.
        world.placeCar(*still, world.carPosition(*still),
                       world.carHeading(*still) + std::numbers::pi_v<float> + 0.15F);
        const std::optional<std::size_t> car = world.startTrafficCar(edge, station - 13.0F, 7);
        REQUIRE(car);
        const Trip trip = watchTrip(world, *car, 60.0F);
        MESSAGE(trip.detours << " detours, and the longest stand was " << trip.longestStand
                             << " s");
        CHECK(trip.detours <= 4);
        CHECK(trip.longestStand < 5.0F);
    }
}

TEST_CASE("a car that backs up for a detour through a zone stops again before it goes") {
    // A still car stands between the stop line of a minor arm and the zone.
    // The car stands close behind it, and has done its stop of a second.
    // But it must back up first, and then its way leads through the zone on
    // another track. So the junction rules judge it anew: it stands for a
    // second again. It used to take the old stop with it, and drove off at
    // once.
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    const std::size_t still = parkedCars(world, 1).front();
    const Vec2 stillAt = northOfZone(routes, map, center, -1.5F);
    world.placeCar(still, stillAt, kHeadSouth);
    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    // The gap between the two cars is 1 m. A detour needs more room.
    const float startY = stillAt.y + (2.0F * kCarHalfSize.x) + 1.0F;
    const float station = routes.lanes()[edge].points.front().y - startY;
    const std::optional<std::size_t> car = world.startTrafficCar(edge, station, 1);
    REQUIRE(car);

    float highest = world.carPosition(*car).y; // as far back as it got
    int stoodThere = 0;                        // steps at rest since then
    bool drove = false;
    for (int step = 0; step < 20 * kSimHz && !drove; ++step) {
        stepChecked(world);
        const float y = world.carPosition(*car).y;
        if (y > highest + 0.001F) {
            highest = y;
            stoodThere = 0;
        }
        const bool backedUp = highest > startY + 0.5F;
        stoodThere += backedUp && speedOf(world, *car) <= kCarStopSpeed ? 1 : 0;
        drove = backedUp && y < highest - 0.5F;
    }
    REQUIRE(drove);
    MESSAGE("backed up " << highest - startY << " m, then stood for "
                         << static_cast<float>(stoodThere) / kSimHz << " s");
    CHECK(world.trafficOnDetour(*car));
    CHECK(stoodThere >= kSimHz * 9 / 10);
    const StillPass pass =
        passWithin(world, *car, still, 15.0F, [&] { return pastNorthCar(world, *car, stillAt); });
    CHECK(pass.seconds);
    CHECK_FALSE(pass.touched);
}

TEST_CASE("a stranded car beside a junction takes its turn to drive back onto its lane") {
    // A knock moves a car 2.5 m to the left of its lane, a few meters
    // before the junction. Its way back onto the lane ends in the zone. So
    // it waits for its turn there first. On a minor arm, that is a second.
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    // The car faces south, so its left is east.
    const Vec2 knocked = add(northOfZone(routes, map, center, 3.0F), {2.5F, 0.0F});

    // Steps the world until the car waits with a detour in hand.
    const auto knock = [&](World& world) {
        quiet(world);
        const std::optional<std::size_t> car =
            world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 15.0F), 1);
        REQUIRE(car);
        stepChecked(world);
        world.placeCar(*car, knocked, kHeadSouth - 0.2F);
        stepChecked(world);
        REQUIRE(world.trafficStranded(*car));
        for (int step = 0; step < 3 * kSimHz && !world.trafficOnDetour(*car); ++step) {
            stepChecked(world);
        }
        REQUIRE(world.trafficOnDetour(*car));
        CHECK_FALSE(world.trafficStranded(*car));
        CHECK(lengthOf(sub(world.carPosition(*car), knocked)) < 0.1F);
        return *car;
    };

    SUBCASE("it takes its turn, and drives on") {
        World world(map);
        const std::size_t car = knock(world);
        int waited = 0;
        while (waited < 5 * kSimHz && lengthOf(sub(world.carPosition(car), knocked)) < 0.1F) {
            stepChecked(world);
            ++waited;
        }
        MESSAGE("waited " << static_cast<float>(waited) / kSimHz << " s for its turn");
        CHECK(waited >= kSimHz * 9 / 10);
        CHECK(waited < 5 * kSimHz);
        // It leaves the junction on one of the ways out.
        bool out = false;
        for (int step = 0; step < 15 * kSimHz && !out; ++step) {
            stepChecked(world);
            const Vec2 at = world.carPosition(car);
            out = !world.trafficOnDetour(car) && at.y < center.radius &&
                  lengthOf(at) > center.radius + kCarHalfSize.x;
        }
        CHECK(out);
        CHECK_FALSE(world.trafficStranded(car));
    }
    SUBCASE("it is stranded again when its way out fills") {
        World world(map);
        const std::vector<std::size_t> parked = parkedCars(world, 3);
        const std::size_t car = knock(world);
        const std::vector<Spot> homes = fillWaysOut(world, routes, map, center, parked);
        stepChecked(world);
        CHECK_FALSE(world.trafficOnDetour(car));
        CHECK(world.trafficStranded(car));
        // It stays there while the way out is full.
        for (int step = 0; step < 5 * kSimHz; ++step) {
            stepChecked(world);
        }
        CHECK(lengthOf(sub(world.carPosition(car), knocked)) < 0.1F);
        // Once the way out is free again, it drives back onto its lane.
        putBack(world, homes);
        bool back = false;
        for (int step = 0; step < 15 * kSimHz && !back; ++step) {
            stepChecked(world);
            back = !world.trafficStranded(car) && !world.trafficOnDetour(car) &&
                   world.carPosition(car).y < knocked.y - 5.0F;
        }
        CHECK(back);
    }
}

TEST_CASE("a main-road car drives through while a car waits for its turn to pass a still car") {
    // The pass of the car from the north runs through the junction. While it
    // waits for its turn, the part of its way inside the zone is not held
    // for it. A car on the main road may still drive through: the junction
    // rules keep the two apart. If that part were held, the main-road car
    // would stop short of it in the junction, and the two would wait for
    // each other.
    const CityMap map = crossCity(true, true);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& center = zones.zones()[*zones.zoneOf(kCenter)];
    World world(map);
    quiet(world);
    // The still car stands 2 m before the zone, so the way around it runs
    // deep into the junction, across the main road's lane from the east.
    const std::size_t still = parkedCars(world, 1).front();
    const Vec2 stillAt = northOfZone(routes, map, center, 2.0F);
    world.placeCar(still, stillAt, kHeadSouth);

    const std::size_t edge = edgeOf(map, kNorth, kCenter);
    const std::optional<std::size_t> car =
        world.startTrafficCar(edge, stationBeforeLine(routes, center, edge, 30.0F), 1);
    REQUIRE(car);
    bool waiting = false;
    for (int step = 0; step < 15 * kSimHz && !waiting; ++step) {
        stepChecked(world);
        waiting = world.trafficOnDetour(*car);
    }
    REQUIRE(waiting);

    // A car on the main road from the east, 25 m before its stop line, at
    // 10 m/s. With this seed it drives straight on, west through the
    // junction. (A car that turns north would wait: the other car's way
    // around the still car holds that lane.)
    const std::size_t mainEdge = edgeOf(map, kEast, kCenter);
    const std::optional<std::size_t> main =
        world.startTrafficCar(mainEdge, stationBeforeLine(routes, center, mainEdge, 25.0F), 7);
    REQUIRE(main);
    world.placeCar(*main, world.carPosition(*main), world.carHeading(*main), {-10.0F, 0.0F});
    float slowest = std::numeric_limits<float>::max();
    bool touched = false;
    for (int step = 0; step < 6 * kSimHz; ++step) {
        stepChecked(world);
        // While it is on its way into and through the junction.
        if (lengthOf(world.carPosition(*main)) < center.radius + 10.0F) {
            slowest = std::min(slowest, speedOf(world, *main));
        }
        touched = touched || boxTouchesBox(carBox(world, *main), carBox(world, *car));
    }
    MESSAGE("the main-road car's lowest speed in the junction: " << slowest);
    CHECK(slowest > 3.0F);
    CHECK_FALSE(touched);
    // The car from the north passes after it.
    const StillPass pass =
        passWithin(world, *car, still, 30.0F, [&] { return pastNorthCar(world, *car, stillAt); });
    CHECK(pass.seconds);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car that waits to pass a still car knows how far it is from the zone (#276)") {
    // A car with a planned detour asks the rules where it stands, so its
    // `toLine` is not its way to the line. Here car y stands behind a still
    // car, about 14 m before the second junction. Car x is far from there
    // too, but it has committed. So y is not clearly first, and it waits.
    // If it took its `toLine` for the distance, it would go at once.
    const CityMap map = pairCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& first = zones.zones()[*zones.zoneOf(kFirst)];
    const JunctionZone& second = zones.zones()[*zones.zoneOf(kSecond)];
    const std::size_t fromWest = edgeOf(map, kPairWest, kFirst);
    const std::size_t fromSouth = edgeOf(map, kPairSouth, kSecond);
    World world(map);
    quiet(world);
    const std::size_t still = parkedCars(world, 1).front();
    const float laneX = routes.lanes()[fromSouth].points.front().x;
    world.placeCar(still, {laneX, second.center.y - second.radius - 5.0F - kCarHalfSize.x},
                   -kHeadSouth);
    const std::optional<std::size_t> y = world.startTrafficCar(
        fromSouth, stationBeforeLine(routes, second, fromSouth, 19.0F, kSecond), 2);
    REQUIRE(y);
    // It stops behind the still car. It plans its way around about 4.3 s
    // after it started. Just before that, x sets off.
    for (int step = 0; step < 247; ++step) {
        stepChecked(world);
    }
    REQUIRE_FALSE(world.trafficOnDetour(*y));
    const std::optional<std::size_t> x = world.startTrafficCar(
        fromWest, stationBeforeLine(routes, first, fromWest, 0.5F, kFirst), 1);
    REQUIRE(x);
    bool planned = false;
    bool drove = false;
    for (int step = 0; step < 20 * kSimHz && !drove; ++step) {
        stepChecked(world);
        planned = planned || world.trafficOnDetour(*y);
        drove = planned && speedOf(world, *y) > 1.0F;
    }
    CHECK(drove);
    CHECK(rearOf(world, *x).x > second.center.x); // x went first
}

TEST_CASE("a car parked just before a sharp bend of a narrow street is passed") {
    // A still car stands 3 m before the bend zone at the loop's corner. The
    // way around it ends in the bend. The car behind it takes its turn in
    // the bend zone for the whole pass, as at a junction.
    const CityMap map = loopCity(kNarrowWidth);
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t edge = edgeOf(map, kLoopC, kLoopA);
    REQUIRE(zones.bendsOf(edge).size() == 1);
    const JunctionZone& bend = zones.zones()[zones.bendsOf(edge).front()];
    // The lane runs west along the top of the loop, to the corner.
    const std::vector<Vec2>& lane = routes.lanes()[edge].points;
    const float laneY = lane.front().y;
    const float rise = laneY - bend.center.y;
    const float zoneEdgeX = bend.center.x + std::sqrt((bend.radius * bend.radius) - (rise * rise));
    const Vec2 stillAt{zoneEdgeX + 3.0F + kCarHalfSize.x, laneY};

    World world(map);
    quiet(world);
    // No street is wide enough to park on. So the still car is an AI car
    // that a crash turned around: it is stranded for good.
    const float stillStation = lane.front().x - stillAt.x;
    const std::optional<std::size_t> still = world.startTrafficCar(edge, stillStation, 5);
    REQUIRE(still);
    world.placeCar(*still, stillAt, 0.0F); // facing east, back up the lane
    const std::optional<std::size_t> car = world.startTrafficCar(edge, stillStation - 30.0F, 1);
    REQUIRE(car);
    stepChecked(world);
    REQUIRE(world.trafficStranded(*still));

    const StillPass pass = passWithin(world, *car, *still, 30.0F, [&] {
        return world.carPosition(*car).x + kCarHalfSize.x < stillAt.x - kCarHalfSize.x - 1.0F;
    });
    REQUIRE(pass.seconds);
    MESSAGE("past the still car after " << *pass.seconds << " s");
    CHECK(pass.detoured);
    CHECK_FALSE(pass.touched);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car on a detour waits for an oncoming car that two cars on lanes could pass") {
    // The tracks lie 2.6 m apart. That is enough room for two cars on their
    // lanes, but not when one of them drives a detour (#246).
    REQUIRE(kConflictGap < 2.6F);
    REQUIRE(kDetourConflictGap > 2.6F);
    ZoneCar oncoming = committedCar(0, {{12.0F, 1.3F}, {-12.0F, 1.3F}}, 10);
    ZoneCar asking = askingCar(1, {{-12.0F, -1.3F}, {12.0F, -1.3F}}, 20);
    CHECK(mayEnter({oncoming, asking}, 1));
    asking.detour = true;
    CHECK_FALSE(mayEnter({oncoming, asking}, 1));
    // The same when the car that is already in the zone drives the detour.
    asking.detour = false;
    oncoming.detour = true;
    CHECK_FALSE(mayEnter({oncoming, asking}, 1));
    // The two lanes of a street lie 3 m apart. There is room for both.
    oncoming.track = {{12.0F, 1.7F}, {-12.0F, 1.7F}};
    CHECK(mayEnter({oncoming, asking}, 1));
}

TEST_CASE("a car does not start a way around a still car that it cannot finish at a bend") {
    // A still car stands right at the bend of a narrow street. The way
    // around it starts at the stop line, about 12 m before the bend, and
    // turns tightly next to the still car. The moved path itself keeps clear.
    // But the car cannot turn that tightly, so its corner would hit. Before
    // the check of the whole way (kDetourStartSweep), it drove off, stopped at
    // the bend for good, and kept its turn there.
    const CityMap map = loopCity(kNarrowWidth);
    const Routes routes = routesOf(map);
    const std::size_t edge = edgeOf(map, kLoopC, kLoopA); // west, then south round the corner
    for (const Vec2 stillAt : {Vec2{-49.0F, 51.6F}, Vec2{-49.0F, 51.1F}, Vec2{-52.6F, 50.2F}}) {
        CAPTURE(stillAt.x);
        CAPTURE(stillAt.y);
        World world(map);
        quiet(world);
        // An AI car that a crash turned around: it is stranded for good.
        const std::optional<std::size_t> still = world.startTrafficCar(edge, 20.0F, 5);
        REQUIRE(still);
        world.placeCar(*still, stillAt,
                       stillAt.x < -50.0F ? std::numbers::pi_v<float> / 2.0F : 0.0F);
        const std::optional<std::size_t> car = world.startTrafficCar(edge, 30.0F, 1);
        REQUIRE(car);
        int stand = 0; // steps in a row that it stands on a detour
        int longest = 0;
        for (int step = 0; step < 40 * kSimHz && world.carActive(*car); ++step) {
            stepChecked(world);
            const bool stands = world.trafficOnDetour(*car) && speedOf(world, *car) < 0.1F;
            stand = stands ? stand + 1 : 0;
            longest = std::max(longest, stand);
        }
        CHECK(longest < 5 * kSimHz);
        CHECK(world.trafficContactSteps() == 0);
    }
}

TEST_CASE("a way around a still car does not carry a car wide at the bend after it") {
    // The still car stands 14 m before the bend of a narrow street. The way
    // around it comes back to the lane right at the bend. There the car
    // cannot turn as tightly as its path. Before kMaxDetourSwing, it drifted
    // more than kMaxLaneError off its lane. stepChecked() reports that.
    const CityMap map = loopCity(kNarrowWidth);
    const Routes routes = routesOf(map);
    const std::size_t edge = edgeOf(map, kLoopC, kLoopA); // west, then south round the corner
    // Small changes in the still car's place lead to other ways around it. So
    // try a few places next to the lane.
    const Vec2 onLane{-36.0F, routes.lanes()[edge].points.front().y};
    for (const float side : {-0.5F, 0.0F, 0.5F, 1.0F}) {
        for (const float station : {56.0F, 78.0F, 80.0F}) {
            CAPTURE(side);
            CAPTURE(station);
            World world(map);
            quiet(world);
            // An AI car that a crash turned around: it is stranded for good.
            const std::optional<std::size_t> still = world.startTrafficCar(edge, 20.0F, 5);
            REQUIRE(still);
            world.placeCar(*still, {onLane.x, onLane.y + side}, 0.0F);
            const std::optional<std::size_t> car = world.startTrafficCar(edge, station, 1);
            REQUIRE(car);
            for (int step = 0; step < 30 * kSimHz && world.carActive(*car); ++step) {
                stepChecked(world);
            }
            CHECK(world.trafficContactSteps() == 0);
        }
    }
}

// --- Queues (#310) --------------------------------------------------------------------

namespace {

// A junction with a narrow street that bends close to it. The street leaves
// the junction (kBendCross) to the east. After 26 m it turns to the south, to
// kBendSouth. The bend gets a bend zone of its own.
enum BendNode : std::size_t { kBendCross, kBendWest, kBendNorth, kBendSouth };

CityMap crossAndBendCity() {
    constexpr float kBendAt = 26.0F;
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    map.graph.nodes = {{0.0F, 0.0F}, {-kArm, 0.0F}, {0.0F, kArm}, {kBendAt, -kArm}};
    const std::array<std::vector<Vec2>, 3> streets{
        {{{-kArm, 0.0F}, {0.0F, 0.0F}},
         {{0.0F, kArm}, {0.0F, 0.0F}},
         {{kBendAt, -kArm}, {kBendAt, 0.0F}, {0.0F, 0.0F}}}};
    const std::array<std::size_t, 3> from{kBendWest, kBendNorth, kBendSouth};
    for (std::size_t k = 0; k < streets.size(); ++k) {
        const std::size_t index = map.roads.size();
        float length = 0.0F;
        for (std::size_t p = 0; p + 1 < streets[k].size(); ++p) {
            length += lengthOf(sub(streets[k][p + 1], streets[k][p]));
        }
        map.roads.push_back(makeRoad(streets[k], false));
        map.graph.edges.push_back({from[k], kBendCross, length, index});
        map.graph.edges.push_back({kBendCross, from[k], length, index});
    }
    map.roads.back().width = kNarrowWidth;
    return map;
}

// Three narrow streets meet at kSlantCross: from the west, from the east, and
// from the north at a slant. Behind them, a street joins their other ends, so
// no street is a dead end.
enum SlantNode : std::size_t {
    kSlantCross,
    kSlantWest,
    kSlantEast,
    kSlantNorth,
    kSlantNw,
    kSlantTop,
    kSlantNe
};

CityMap slantCity() {
    constexpr float kTop = kArm + 30.0F;
    constexpr float kSlant = 20.0F; // how far east the north street ends
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    map.graph.nodes = {{0.0F, 0.0F},  {-kArm, 0.0F},  {kArm, 0.0F}, {kSlant, kArm},
                       {-kArm, kTop}, {kSlant, kTop}, {kArm, kTop}};
    const auto street = [&map](std::size_t from, std::size_t to) {
        const Vec2 a = map.graph.nodes[from];
        const Vec2 b = map.graph.nodes[to];
        const std::size_t index = map.roads.size();
        map.roads.push_back(makeRoad({a, b}, false));
        map.roads.back().width = kNarrowWidth;
        map.graph.edges.push_back({from, to, lengthOf(sub(b, a)), index});
        map.graph.edges.push_back({to, from, lengthOf(sub(b, a)), index});
    };
    street(kSlantWest, kSlantCross);
    street(kSlantEast, kSlantCross);
    street(kSlantNorth, kSlantCross);
    street(kSlantWest, kSlantNw);
    street(kSlantNw, kSlantTop);
    street(kSlantTop, kSlantNe);
    street(kSlantNe, kSlantEast);
    street(kSlantNorth, kSlantTop);
    return map;
}

// Car c comes from the west on the map of forkCity(), and commits to both
// junctions. It takes one branch. Car a then starts on the other branch,
// `station` meters past its start, so it has no turn. Its body is on c's way.
struct ForkPair {
    std::size_t c = 0;
    std::size_t a = 0;
};

ForkPair startForkPair(World& world, const CityMap& map, bool aGoesStraight, float station) {
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const std::size_t west = edgeOf(map, kForkWest, kForkIn);
    const std::size_t straight = edgeOf(map, kForkIn, kForkOut);
    const std::size_t round = edgeOf(map, kForkIn, kForkSide);
    const std::size_t cEdge = aGoesStraight ? round : straight;
    const std::size_t aEdge = aGoesStraight ? straight : round;
    const std::optional<std::size_t> c = world.startTrafficCar(
        west, stationBeforeLine(routes, zones.zones()[*zones.zoneOf(kForkIn)], west, 0.5F, kForkIn),
        seedFor(routes, west, cEdge));
    REQUIRE(c);
    for (int step = 0; step < 45; ++step) {
        stepChecked(world);
    }
    const std::optional<LaneTrim> trim = routes.trim(aEdge);
    REQUIRE(trim);
    const std::optional<std::size_t> a = world.startTrafficCar(aEdge, trim->start + station, 1);
    REQUIRE(a);
    return {.c = *c, .a = *a};
}

} // namespace

TEST_CASE("a car and the committed car that waits behind it do not wait for each other (#310)") {
    // Car a stands just before the junction where the branches meet. Car c
    // comes up beside it and cannot pass. So c waits for a. If a waited for
    // c, too, both would stand for good.
    constexpr float kGap = 24.0F;
    const CityMap map = forkCity(kGap, 4.0F);
    for (const float station : {12.2F, 14.2F, 16.2F}) {
        CAPTURE(station);
        World world(map);
        quiet(world);
        const ForkPair cars = startForkPair(world, map, true, station);
        const auto isOut = [&world](std::size_t car) {
            return rearOf(world, car).x > kGap + 15.0F;
        };
        for (int step = 0; step < 20 * kSimHz && !(isOut(cars.a) && isOut(cars.c)); ++step) {
            stepChecked(world);
        }
        CHECK(isOut(cars.a));
        CHECK(isOut(cars.c));
    }
}

TEST_CASE("a car is not overtaken by the car behind it, and hit where their ways meet (#310)") {
    // Car a stands at the start of the longer branch, on the way of car c.
    // If a drove off, c would overtake it on the shorter branch, and they
    // would meet at the next junction. Both have committed there by then.
    // So a waits for c, and c for a. They stand for good. That is a lock-up,
    // but it is better than a crash.
    const CityMap map = forkCity(28.0F, 5.0F);
    World world(map);
    quiet(world);
    startForkPair(world, map, false, 3.2F);
    for (int step = 0; step < 20 * kSimHz; ++step) {
        stepChecked(world); // no two cars touch
    }
}

TEST_CASE("a car does not drive off into the car that waits in front of it (#310)") {
    // Car c turns right, into the street from the north. Car a stands there,
    // past its stop line and without a turn. So c stops in front of a, at a
    // slant, and waits for it. The way of a to the west leads clear of c. Its
    // way to the east leads close past the corner of c.
    const CityMap map = slantCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);
    const JunctionZone& zone = zones.zones()[*zones.zoneOf(kSlantCross)];
    const std::size_t fromEast = edgeOf(map, kSlantEast, kSlantCross);
    const std::size_t fromNorth = edgeOf(map, kSlantNorth, kSlantCross);
    const std::uint32_t right = seedFor(routes, fromEast, edgeOf(map, kSlantCross, kSlantNorth));
    for (const bool west : {true, false}) {
        const std::uint32_t seed =
            seedFor(routes, fromNorth, edgeOf(map, kSlantCross, west ? kSlantWest : kSlantEast));
        for (const float pastLine : {2.0F, 3.0F, 4.0F}) {
            CAPTURE(west);
            CAPTURE(pastLine);
            World world(map);
            quiet(world);
            const std::optional<std::size_t> c = world.startTrafficCar(
                fromEast, stationBeforeLine(routes, zone, fromEast, 0.5F, kSlantCross), right);
            REQUIRE(c);
            steps(world, 60);
            const std::optional<std::size_t> a = world.startTrafficCar(
                fromNorth, stationBeforeLine(routes, zone, fromNorth, -pastLine, kSlantCross),
                seed);
            REQUIRE(a);
            steps(world, 20 * kSimHz); // no two cars touch
            const auto isOut = [&world](std::size_t car) {
                return !world.carActive(car) || lengthOf(world.carPosition(car)) > 30.0F;
            };
            // On the way to the east, they stand for good. That is better than
            // a crash.
            CHECK(isOut(*a) == west);
            CHECK(isOut(*c) == west);
        }
    }
}

TEST_CASE("a car does not swing into the car that waits in front of it at a bend (#310)") {
    // Car a stands in the bend without a turn. Car c comes round the bend the
    // other way, and stops close in front of it. If a drove off, it would
    // swing into c. So a waits, although c waits for a, too.
    // Car c is already on its way through the bend when a appears, so a did not
    // hold it back at its stop line.
    const CityMap map = crossAndBendCity();
    const std::size_t in = edgeOf(map, kBendSouth, kBendCross);
    const std::size_t out = edgeOf(map, kBendCross, kBendSouth);
    for (const float station : {22.8F, 25.2F}) {
        CAPTURE(station);
        World world(map);
        quiet(world);
        const std::optional<std::size_t> c = world.startTrafficCar(in, kArm - 15.7F, 1);
        REQUIRE(c);
        for (int step = 0; step < 30; ++step) {
            stepChecked(world);
        }
        REQUIRE(world.startTrafficCar(out, station, 1));
        for (int step = 0; step < 20 * kSimHz; ++step) {
            stepChecked(world); // no two cars touch
        }
    }
}
