#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/headless.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walker.hpp"
#include "core/player.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"
#include "core/traffic/traffic.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// The test city: a grid of streets every kBlock meters, kLines each way,
// with one building in each block. It is the grid of test_pedestrians.cpp.
// - The east-west street at y = 0 is a 12 m primary road, with parked cars
//   on both sides.
// - Every other street is a 6 m residential road, too narrow for parked cars.
// - The block from (100, 100) to (200, 200) has no building.
constexpr float kBlock = 100.0F;
constexpr int kLines = 9;
constexpr float kGridHalf = kBlock * (kLines - 1) / 2.0F;
constexpr float kSetback = 12.0F; // from a street's center line to a building

// The middle of the empty block: 50 m from every street, so no AI car
// comes near a player who stands here.
constexpr Vec2 kInEmptyBlock{150.0F, 150.0F};

constexpr float kNorth = std::numbers::pi_v<float> / 2.0F; // a heading

float lineAt(int k) {
    return -kGridHalf + (static_cast<float>(k) * kBlock);
}

// The street line closest to `v`, on one axis.
float nearestLine(float v) {
    return std::round(v / kBlock) * kBlock;
}

Road makeRoad(std::vector<Vec2> points, bool primary) {
    Road road;
    road.kind = primary ? "primary" : "residential";
    road.drivable = true;
    road.width = primary ? 12.0F : 6.0F;
    road.points = std::move(points);
    return road;
}

CityMap gridCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kGridHalf - 50.0F, -kGridHalf - 50.0F};
    map.city.boundsMax = {kGridHalf + 50.0F, kGridHalf + 50.0F};
    // Node (i, j) stands where street x = lineAt(i) meets street y = lineAt(j).
    const auto node = [](int i, int j) { return static_cast<std::size_t>((i * kLines) + j); };
    for (int i = 0; i < kLines; ++i) {
        for (int j = 0; j < kLines; ++j) {
            map.graph.nodes.push_back({lineAt(i), lineAt(j)});
        }
    }
    const auto addTwoWay = [&map](std::size_t a, std::size_t b, std::size_t road) {
        map.graph.edges.push_back({a, b, kBlock, road});
        map.graph.edges.push_back({b, a, kBlock, road});
    };
    // Roads 0 to 8 run east-west. Roads 9 to 17 run north-south.
    for (int j = 0; j < kLines; ++j) {
        std::vector<Vec2> points;
        for (int i = 0; i < kLines; ++i) {
            points.push_back({lineAt(i), lineAt(j)});
        }
        map.roads.push_back(makeRoad(std::move(points), lineAt(j) == 0.0F));
        for (int i = 0; i + 1 < kLines; ++i) {
            addTwoWay(node(i, j), node(i + 1, j), static_cast<std::size_t>(j));
        }
    }
    for (int i = 0; i < kLines; ++i) {
        std::vector<Vec2> points;
        for (int j = 0; j < kLines; ++j) {
            points.push_back({lineAt(i), lineAt(j)});
        }
        map.roads.push_back(makeRoad(std::move(points), false));
        for (int j = 0; j + 1 < kLines; ++j) {
            addTwoWay(node(i, j), node(i, j + 1), static_cast<std::size_t>(kLines + i));
        }
    }
    for (int i = 0; i + 1 < kLines; ++i) {
        for (int j = 0; j + 1 < kLines; ++j) {
            if (lineAt(i) == kInEmptyBlock.x - (kBlock / 2.0F) &&
                lineAt(j) == kInEmptyBlock.y - (kBlock / 2.0F)) {
                continue; // the empty block
            }
            MapBuilding b;
            b.height = 9.0F;
            const Vec2 low{lineAt(i) + kSetback, lineAt(j) + kSetback};
            const Vec2 high{lineAt(i + 1) - kSetback, lineAt(j + 1) - kSetback};
            b.footprint = {low, {high.x, low.y}, high, {low.x, high.y}};
            map.buildings.push_back(std::move(b));
        }
    }
    return map;
}

// The routes the World builds for the grid city, with the same parked cars.
Routes gridRoutes(const CityMap& map) {
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, makeCollisionMap(map, {}), kCarHalfSize, kParkedCarSeed);
    return {map, buildLanes(map, parked, kCarHalfSize)};
}

// A ring road around (0, 0): a hexagon with corners kHexRadius from the
// middle. Two 6 m streets make the ring. They meet at two graph nodes, in the
// middle of the top side and of the bottom side. So each street bends at
// three corners of the hexagon, and each of its lanes turns 60 degrees at
// each one. A lane path rounds those corners off (see kLaneCornerCut). The
// ring has no buildings, and no parked cars: its streets are too narrow.
constexpr float kHexRadius = 40.0F;

CityMap hexagonCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kHexRadius - 50.0F, -kHexRadius - 50.0F};
    map.city.boundsMax = {kHexRadius + 50.0F, kHexRadius + 50.0F};
    // Corner k of the hexagon, k * 60 degrees around from the east.
    const auto corner = [](int k) {
        const float angle = static_cast<float>(k) * std::numbers::pi_v<float> / 3.0F;
        return Vec2{kHexRadius * std::cos(angle), kHexRadius * std::sin(angle)};
    };
    const float side = kHexRadius * std::sqrt(3.0F) / 2.0F; // from the middle to a side
    const Vec2 bottom{0.0F, -side};
    const Vec2 top{0.0F, side};
    map.graph.nodes = {bottom, top};
    // Each street is half the ring: the side's half, two whole sides, and
    // the next side's half.
    const float length = (2.0F * kHexRadius) + kHexRadius;
    map.roads.push_back(makeRoad({bottom, corner(5), corner(0), corner(1), top}, false));
    map.roads.push_back(makeRoad({top, corner(2), corner(3), corner(4), bottom}, false));
    map.graph.edges.push_back({0, 1, length, 0});
    map.graph.edges.push_back({1, 0, length, 0});
    map.graph.edges.push_back({1, 0, length, 1});
    map.graph.edges.push_back({0, 1, length, 1});
    return map;
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

Vec2 facingOf(float heading) {
    return {std::cos(heading), std::sin(heading)};
}

// The closest point of any lane to `p`, and the lane's direction there.
struct LaneSpot {
    float distance = std::numeric_limits<float>::max();
    Vec2 direction;
};

LaneSpot nearestLane(const Routes& routes, Vec2 p) {
    LaneSpot best;
    for (const Lane& lane : routes.lanes()) {
        for (std::size_t k = 0; k + 1 < lane.points.size(); ++k) {
            const Vec2 a = lane.points[k];
            const Vec2 b = lane.points[k + 1];
            const Vec2 ab{b.x - a.x, b.y - a.y};
            const float length = std::hypot(ab.x, ab.y);
            if (!(length > 0.0F)) {
                continue;
            }
            const Vec2 along{ab.x / length, ab.y / length};
            const float t =
                std::clamp(((p.x - a.x) * along.x) + ((p.y - a.y) * along.y), 0.0F, length);
            const float distance = distanceBetween(p, {a.x + (along.x * t), a.y + (along.y * t)});
            if (distance < best.distance) {
                best = {distance, along};
            }
        }
    }
    return best;
}

// How far right of its street's center line a car at `p` stands, seen in
// the way it faces. Every street of the grid runs east-west or north-south.
float rightOfCenter(Vec2 p, Vec2 facing) {
    const Vec2 right{facing.y, -facing.x};
    const Vec2 off = std::abs(facing.x) > std::abs(facing.y) ? Vec2{0.0F, p.y - nearestLine(p.y)}
                                                             : Vec2{p.x - nearestLine(p.x), 0.0F};
    return (off.x * right.x) + (off.y * right.y);
}

// True if `p` is inside a junction: within `reach` of where two streets cross.
bool inJunction(Vec2 p, float reach) {
    return std::abs(p.x - nearestLine(p.x)) < reach && std::abs(p.y - nearestLine(p.y)) < reach;
}

// The index of every active AI car.
std::vector<std::size_t> activeTraffic(const World& world) {
    std::vector<std::size_t> active;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsTraffic(i) && world.carActive(i)) {
            active.push_back(i);
        }
    }
    return active;
}

// The same, with the police patrols. A test that wants an empty street turns
// all of them off.
std::vector<std::size_t> activeAiCars(const World& world) {
    std::vector<std::size_t> active;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (!world.carIsParked(i) && world.carActive(i)) {
            active.push_back(i);
        }
    }
    return active;
}

TurnedBox carBox(const World& world, std::size_t i) {
    return {world.carPosition(i), kCarHalfSize, world.carHeading(i)};
}

// True if some message in `broken` is `rule`.
bool reports(const std::vector<std::string>& broken, const std::string& rule) {
    return std::ranges::find(broken, rule) != broken.end();
}

// Runs `steps` steps with the same input. Returns the first broken rules,
// or an empty list if every step was clean.
std::vector<std::string> runChecked(World& world, const InputState& input, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(input);
        std::vector<std::string> broken = world.checkInvariants();
        if (!broken.empty()) {
            return broken;
        }
    }
    return {};
}

} // namespace

TEST_CASE("spawnEdges keeps the grid, but not a one-way street that never comes back") {
    // A one-way street runs 30 m east into the grid's south-west corner.
    // A car on it can drive on forever, so it is usable. But no car in the
    // grid can ever get back onto it.
    CityMap map = gridCity();
    const std::size_t start = map.graph.nodes.size();
    const Vec2 from{-kGridHalf - 30.0F, -kGridHalf};
    map.graph.nodes.push_back(from);
    Road street = makeRoad({from, {-kGridHalf, -kGridHalf}}, false);
    street.oneway = true;
    map.roads.push_back(std::move(street));
    const std::size_t oneWay = map.graph.edges.size();
    map.graph.edges.push_back({start, 0, 30.0F, map.roads.size() - 1}); // node 0 is the corner
    const Routes routes = gridRoutes(map);
    REQUIRE(routes.usable(oneWay));

    const std::vector<std::size_t> edges = spawnEdges(routes);
    // Every two-way street of the grid, both ways: 9 lines of 8 blocks, in
    // two directions, east-west and north-south.
    CHECK(edges.size() == 2 * 2 * kLines * (kLines - 1));
    CHECK(std::ranges::find(edges, oneWay) == edges.end());
    CHECK(std::ranges::is_sorted(edges));
    for (const std::size_t e : edges) {
        CHECK(routes.usable(e));
    }
}

TEST_CASE("after the first step the AI cars stand on right-hand lanes, clear of all else") {
    const CityMap map = gridCity();
    const Routes routes = gridRoutes(map);
    World world(map);
    REQUIRE(world.hasTrafficLanes());
    world.placePlayer(kInEmptyBlock);
    CHECK(world.activeTrafficCount() == 0); // nobody before the first step
    world.update(InputState{});
    // The first step fills the whole pool at once.
    const std::vector<std::size_t> cars = activeTraffic(world);
    CHECK(cars.size() == kMaxTrafficCars);
    const SpawnRing ring = trafficRing(world.cameraDistance());
    for (const std::size_t i : cars) {
        CAPTURE(i);
        const Vec2 at = world.carPosition(i);
        const Vec2 facing = facingOf(world.carHeading(i));
        // On a lane, and facing along it. The car started at rest, so one
        // step moved it a few millimeters at most.
        const LaneSpot lane = nearestLane(routes, at);
        CHECK(lane.distance < 0.05F);
        CHECK((facing.x * lane.direction.x) + (facing.y * lane.direction.y) > 0.999F);
        // The lane is on the right half of the street. A 6 m street has its
        // lanes 1.5 m off the center line, and the primary a little more.
        CHECK(rightOfCenter(at, facing) > 1.0F);
        CHECK(rightOfCenter(at, facing) < 3.0F);
        // In the first fill's ring, and never at a junction.
        const float distance = distanceBetween(at, kInEmptyBlock);
        CHECK(distance > kTrafficSpawnPlayerGap);
        CHECK(distance <= ring.outer + 0.1F);
        CHECK_FALSE(inJunction(at, kTrafficNodeClearance - 0.1F));
        // It touches no other car, parked or not.
        for (std::size_t j = 0; j < world.carCount(); ++j) {
            if (j != i && world.carActive(j)) {
                CAPTURE(j);
                CHECK_FALSE(boxTouchesBox(carBox(world, i), carBox(world, j)));
            }
        }
    }
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("a new AI car stands on its lane path, even at a rounded corner, and keeps to it") {
    // #251: a car appeared on its lane's line, near a sharp corner. The
    // lane path cuts inside that corner, so the car stood beside its path
    // and faced off it. It started at rest in a tight curve, and swung out
    // of its lane.
    const CityMap map = hexagonCity();
    const Routes routes = gridRoutes(map);
    std::vector<std::vector<PathPoint>> paths;
    for (std::size_t e = 0; e < routes.edges().size(); ++e) {
        if (routes.usable(e)) {
            paths.push_back(lanePath(routes, e));
        }
    }
    REQUIRE_FALSE(paths.empty());
    World world(map);
    REQUIRE(world.hasTrafficLanes());
    world.placePlayer({0.0F, 0.0F});
    world.update(InputState{});
    const std::vector<std::size_t> cars = activeTraffic(world);
    MESSAGE(cars.size() << " AI cars on the ring");
    REQUIRE(cars.size() >= 8);

    // Each car stands on a lane path and faces along it. It started at
    // rest, so one step moved it a few millimeters at most.
    constexpr float kMaxTurn = 2.0F * std::numbers::pi_v<float> / 180.0F; // 2 degrees
    int onCorners = 0; // the cars that stand where a path cuts a corner
    for (const std::size_t i : cars) {
        CAPTURE(i);
        const Vec2 at = world.carPosition(i);
        float best = std::numeric_limits<float>::max();
        float turn = 0.0F;
        for (const std::vector<PathPoint>& path : paths) {
            // Only between the path's ends. Past an end, a path goes on
            // straight, and that line runs on into the corner after it.
            const std::optional<PathProjection> here =
                closestOnPath(path, at, {.from = 0.0F, .to = pathLength(path)});
            REQUIRE(here.has_value());
            const float gap = distanceBetween(at, here->point);
            if (gap < best) {
                best = gap;
                turn = headingError(path, here->distance, world.carHeading(i));
            }
        }
        CHECK(best < 0.02F);
        CHECK(turn < kMaxTurn);
        // On a straight part, a lane path lies on its lane's line. A car on
        // a path but off every line stands where the path cuts a corner.
        if (nearestLane(routes, at).distance > 0.02F) {
            ++onCorners;
        }
    }
    // The ring tests the corners: some cars stand where a path cuts one.
    MESSAGE(onCorners << " of them stand where a path cuts a corner");
    CHECK(onCorners > 0);

    // And they keep to their lanes as they drive off: for 10 s round the
    // ring, past a corner or two each, with no broken rule.
    const std::vector<std::string> broken = runChecked(world, InputState{}, 10 * kSimHz);
    CAPTURE(broken);
    CHECK(broken.empty());
}

TEST_CASE("for 60 s around a player who stands still, the AI cars drive through junctions") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    // For each car: was it in a junction one step ago?
    std::vector<bool> wasInJunction(world.carCount(), false);
    int junctionsEntered = 0;
    float driven = 0.0F; // meters, all the AI cars together
    std::vector<std::string> broken;
    for (int step = 0; step < 60 * kSimHz && broken.empty(); ++step) {
        world.update(InputState{});
        broken = world.checkInvariants();
        for (const std::size_t i : activeTraffic(world)) {
            const Vec2 at = world.carPosition(i);
            // A car that just appeared jumped from its rest spot. A real
            // step is shorter than 1 m (60 m/s).
            const float moved = distanceBetween(world.previousCarPosition(i), at);
            if (moved < 1.0F) {
                driven += moved;
            }
            const bool now = inJunction(at, 3.0F);
            if (now && !wasInJunction[i]) {
                ++junctionsEntered;
            }
            wasInJunction[i] = now;
        }
    }
    CHECK(broken.empty());
    CAPTURE(broken);
    MESSAGE("junctions entered: " << junctionsEntered << ", meters driven: " << driven);
    // 40 cars for 60 s, at about 8 m/s (the residential speed limit),
    // would drive 19 km and cross a junction every 100 m.
    CHECK(junctionsEntered > 50);
    CHECK(driven > 5000.0F);
    // Cars that leave the ring are replaced, so the pool stays about full.
    CHECK(world.activeTrafficCount() > kMaxTrafficCars / 2);
}

TEST_CASE("the player moves 400 m: the far AI cars go, and new ones appear in the new ring") {
    World world(gridCity());
    // On the verge north of the street at y = 100, then 400 m west on it.
    const Vec2 here{150.0F, 107.0F};
    const Vec2 there{here.x - 400.0F, here.y};
    world.placePlayer(here);
    world.update(InputState{});
    REQUIRE(world.activeTrafficCount() == kMaxTrafficCars);

    world.placePlayer(there);
    world.update(InputState{});
    // Every car was near the old spot, so all of them are gone. Then at
    // most one car appeared.
    CHECK(world.activeTrafficCount() <= 1);
    const SpawnRing ring = trafficRing(world.cameraDistance());
    std::vector<bool> wasActive(world.carCount(), false);
    for (const std::size_t i : activeTraffic(world)) {
        wasActive[i] = true;
    }
    std::size_t before = world.activeTrafficCount();
    for (int step = 0; step < 2 * kSimHz; ++step) {
        world.update(InputState{});
        REQUIRE(world.checkInvariants().empty());
        const std::size_t now = world.activeTrafficCount();
        REQUIRE(now <= before + 1); // at most one new car a step
        before = now;
        for (const std::size_t i : activeTraffic(world)) {
            if (!wasActive[i]) {
                // A new car: in the ring, out of the view. It started at
                // rest, so it moved a few millimeters at most.
                CAPTURE(i);
                const float distance = distanceBetween(world.carPosition(i), there);
                CHECK(distance >= ring.inner - 0.1F);
                CHECK(distance <= ring.outer + 0.1F);
                wasActive[i] = true;
            }
        }
    }
    // The pool filled up again, all around the new spot.
    CHECK(world.activeTrafficCount() == kMaxTrafficCars);
    for (const std::size_t i : activeTraffic(world)) {
        CHECK(distanceBetween(world.carPosition(i), there) <= ring.despawn);
    }
}

TEST_CASE("a stranded AI car out of view is removed, and one in view stays") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    world.update(InputState{});
    const std::vector<std::size_t> cars = activeTraffic(world);
    REQUIRE(cars.size() >= 2);
    const std::size_t inView = cars[0];
    const std::size_t outOfView = cars[1];
    // In view: on the open ground of the empty block, 25 m from the player.
    const Vec2 near{kInEmptyBlock.x, kInEmptyBlock.y - 25.0F};
    // Out of view, but well inside the despawn distance: across the street
    // at x = 200, 121 m away.
    const Vec2 far{200.0F, 40.0F};
    const float view = viewRadius(world.cameraDistance());
    REQUIRE(distanceBetween(near, kInEmptyBlock) < view);
    REQUIRE(distanceBetween(far, kInEmptyBlock) > view + kStrandedViewMargin);
    REQUIRE(distanceBetween(far, kInEmptyBlock) < trafficRing(world.cameraDistance()).despawn);
    // Both are far off their lanes now, so their drivers give up in the next
    // step: they are stranded.
    world.placeCar(inView, near, 0.0F);
    world.placeCar(outOfView, far, 0.0F);
    world.update(InputState{});
    CHECK(world.trafficStranded(inView));
    CHECK(world.trafficStranded(outOfView));

    // The next step removes the one out of view. Its slot is free, so a new
    // car may take it in the same step, somewhere else.
    world.update(InputState{});
    CHECK(
        (!world.carActive(outOfView) || distanceBetween(world.carPosition(outOfView), far) > 1.0F));
    CHECK_FALSE(world.trafficStranded(outOfView));
    // The one in view stays where it is, with both pedals held.
    CHECK(runChecked(world, InputState{}, 2 * kSimHz).empty());
    CHECK(world.carActive(inView));
    CHECK(world.trafficStranded(inView));
    CHECK(distanceBetween(world.carPosition(inView), near) < 0.1F);
}

TEST_CASE("an AI car 1.8 m off its lane, with nothing touching it, is reported") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    world.update(InputState{});
    const std::size_t car = activeTraffic(world).front();
    // 1.8 m to its left: past kMaxLaneError, but short of kStrandedOffset,
    // where its driver would give up. No other car stands within 10 m.
    const float heading = world.carHeading(car);
    const Vec2 at = world.carPosition(car);
    const Vec2 moved{at.x - (1.8F * std::sin(heading)), at.y + (1.8F * std::cos(heading))};
    world.placeCar(car, moved, heading);
    world.update(InputState{});
    CHECK(world.carActive(car));
    CHECK_FALSE(world.trafficStranded(car));
    CHECK(reports(world.checkInvariants(), "AI car " + std::to_string(car) + " left its lane"));
}

TEST_CASE("an AI car past the despawn ring is reported, and the next step removes it") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    world.update(InputState{});
    const std::size_t car = activeTraffic(world).front();
    // On the street at x = -300, more than 600 m from the player.
    const Vec2 far{-300.0F, -350.0F};
    REQUIRE(distanceBetween(far, kInEmptyBlock) >
            trafficRing(world.cameraDistance()).despawn + kTrafficDespawnSlack);
    world.placeCar(car, far, kNorth);
    CHECK(reports(world.checkInvariants(),
                  "AI car " + std::to_string(car) + " is past the despawn ring"));
    world.update(InputState{});
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("two worlds with the same inputs move their AI cars the same way") {
    const CityMap map = gridCity();
    World a(map);
    World b(map);
    for (int i = 0; i < 5 * kSimHz; ++i) {
        a.update(InputState{});
        b.update(InputState{});
    }
    REQUIRE(a.activeTrafficCount() > 0);
    for (std::size_t i = 0; i < a.carCount(); ++i) {
        CAPTURE(i);
        // Exact float equality on purpose: the same inputs give the same bits.
        CHECK(a.carActive(i) == b.carActive(i));
        CHECK(a.carPosition(i).x == b.carPosition(i).x);
        CHECK(a.carPosition(i).y == b.carPosition(i).y);
        CHECK(a.carHeading(i) == b.carHeading(i));
        CHECK(a.carLook(i) == b.carLook(i));
    }
}

TEST_CASE("among AI cars, the headless seek still steals a parked car") {
    // The default start is on a sidewalk near the city center, by the
    // primary road and its parked cars. Only the seek part of the script
    // runs here. The headless city run in CI runs the whole cycle.
    World world(gridCity());
    std::optional<std::size_t> stolen;
    for (std::uint64_t frame = kScriptOnFootFrames;
         frame < kScriptOnFootFrames + kScriptSeekFrames && !stolen; ++frame) {
        world.update(scriptedInput(frame, world));
        REQUIRE(world.checkInvariants().empty());
        stolen = world.playerCar();
    }
    CHECK(world.activeTrafficCount() == kMaxTrafficCars);
    REQUIRE(stolen);
    CHECK(world.carIsParked(*stolen));
}

// --- Gap keeping (#197) -----------------------------------------------------------

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// The strip city: one long two-way street along y = 0, closed into a loop
// by three more streets. The corners are bends, not junctions, so there is
// no zebra crossing, and the pedestrians stay on the sidewalks. Every
// street is kStripWidth wide: just wide enough for parked cars on both
// sides. Its lanes then run 1.15 m from the parked cars' sides, close to
// the 1.125 m least that #184 allows.
constexpr float kStripHalf = 600.0F;  // the south street runs from x = -600 to 600
constexpr float kStripDepth = 200.0F; // the north street runs along y = 200
constexpr float kStripWidth = 8.6F;
// The lane's line is kLaneRight right of the street's middle line: in the
// middle of the open half, beside the parked cars. A parked car's center
// stands kParkedRight right of the lane's line. The other lane runs
// kOtherLaneLeft left of it.
constexpr float kLaneRight =
    ((kStripWidth / 2.0F) - (2.0F * kCarHalfSize.y) - kParkedCarCurbGap) / 2.0F;
constexpr float kParkedRight =
    (kStripWidth / 2.0F) - kParkedCarCurbGap - kCarHalfSize.y - kLaneRight;
constexpr float kOtherLaneLeft = 2.0F * kLaneRight;
constexpr float kStripLimit = kSpeedLimitStreet; // a residential street

CityMap stripCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kStripHalf - 50.0F, -50.0F};
    map.city.boundsMax = {kStripHalf + 50.0F, kStripDepth + 50.0F};
    map.graph.nodes = {{-kStripHalf, 0.0F},
                       {kStripHalf, 0.0F},
                       {kStripHalf, kStripDepth},
                       {-kStripHalf, kStripDepth}};
    for (std::size_t a = 0; a < map.graph.nodes.size(); ++a) {
        const std::size_t b = (a + 1) % map.graph.nodes.size();
        Road road = makeRoad({map.graph.nodes[a], map.graph.nodes[b]}, false);
        road.width = kStripWidth;
        const float length = distanceBetween(road.points[0], road.points[1]);
        map.graph.edges.push_back({a, b, length, map.roads.size()});
        map.graph.edges.push_back({b, a, length, map.roads.size()});
        map.roads.push_back(std::move(road));
    }
    return map;
}

// The one AI car of a gap test, on the south street.
struct LoneCar {
    std::size_t car = 0;
    Vec2 start;   // where it stood after the first step, on its lane's line
    Vec2 forward; // the way it drives: east or west
    Vec2 right;   // to its right
    float cameraDistance = 0.0F;
};

// The point `along` meters ahead of the car's start on its lane's line,
// and `right` meters to the right of that.
Vec2 onLane(const LoneCar& lone, float along, float right = 0.0F) {
    return {lone.start.x + (lone.forward.x * along) + (lone.right.x * right),
            lone.start.y + (lone.forward.y * along) + (lone.right.y * right)};
}

// How far along the lane from the start `p` lies, and how far right of
// the lane's line.
float alongLane(const LoneCar& lone, Vec2 p) {
    return ((p.x - lone.start.x) * lone.forward.x) + ((p.y - lone.start.y) * lone.forward.y);
}
float rightOfLane(const LoneCar& lone, Vec2 p) {
    return ((p.x - lone.start.x) * lone.right.x) + ((p.y - lone.start.y) * lone.right.y);
}

float headingOf(Vec2 v) {
    return std::atan2(v.y, v.x);
}

// Turns every AI car off but `keep` (and `alsoKeep`, if a test has a
// second AI car). A gap test does this after each step, so only its own
// cars drive.
void keepOnly(World& world, std::size_t keep, std::optional<std::size_t> alsoKeep = std::nullopt) {
    for (const std::size_t i : activeAiCars(world)) {
        if (i != keep && i != alsoKeep) {
            world.deactivateCar(i);
        }
    }
}

// The first step fills the pool. The car that stays is the one on the south
// street closest to x = 0. The street runs on for 480 m or more from there,
// so the car has a long way to drive before its first bend.
LoneCar startLoneCar(World& world) {
    world.placePlayer({0.0F, kStripDepth / 2.0F}); // in the open middle of the loop
    world.update(InputState{});
    std::optional<std::size_t> best;
    for (const std::size_t i : activeTraffic(world)) {
        const Vec2 at = world.carPosition(i);
        if (std::abs(at.y) < 3.0F &&
            (!best || std::abs(at.x) < std::abs(world.carPosition(*best).x))) {
            best = i;
        }
    }
    REQUIRE(best);
    keepOnly(world, *best);
    // The camera stays over the car (see stepLone()), so the car never
    // leaves the spawn ring.
    world.setFreeCamera(true);
    const Vec2 forward = facingOf(world.carHeading(*best));
    return {.car = *best,
            .start = world.carPosition(*best),
            .forward = forward,
            .right = {forward.y, -forward.x},
            .cameraDistance = world.cameraDistance()};
}

// One step with the camera over the car. Every broken rule fails the test.
void stepLone(World& world, const LoneCar& lone,
              std::optional<std::size_t> alsoKeep = std::nullopt) {
    world.placeCamera(world.carPosition(lone.car), lone.cameraDistance);
    world.update(InputState{});
    keepOnly(world, lone.car, alsoKeep);
    const std::vector<std::string> broken = world.checkInvariants();
    CAPTURE(broken);
    REQUIRE(broken.empty());
}

float speedOf(const World& world, std::size_t car) {
    return distanceBetween(world.previousCarPosition(car), world.carPosition(car)) /
           static_cast<float>(kSimStepSeconds);
}

// From the lone car's front bumper to the rear bumper of car `other`, in
// the same lane.
float bumperGap(const World& world, const LoneCar& lone, std::size_t other) {
    return alongLane(lone, world.carPosition(other)) -
           alongLane(lone, world.carPosition(lone.car)) - (2.0F * kCarHalfSize.x);
}

// A parked car that a test may move: the one farthest from the lone car,
// so it was not in the way before.
std::size_t spareParkedCar(const World& world, const LoneCar& lone) {
    std::optional<std::size_t> spare;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsParked(i) &&
            (!spare || distanceBetween(world.carPosition(i), lone.start) >
                           distanceBetween(world.carPosition(*spare), lone.start))) {
            spare = i;
        }
    }
    REQUIRE(spare);
    return *spare;
}

// One step with E pressed: the player gets into a car next to them, or out
// of their car. E does nothing in the free camera, so it is off for the
// step.
void pressE(World& world, const LoneCar& lone) {
    InputState input;
    input.enterExit = true;
    world.setFreeCamera(false);
    world.update(input);
    world.setFreeCamera(true);
    keepOnly(world, lone.car);
}

// Puts the player into car `car`: they stand beside it and press E. Then
// the car is the player's car. The player may drive it on at any moment,
// so no AI car takes it for a car that stands still for good.
void sitPlayerIn(World& world, const LoneCar& lone, std::size_t car) {
    const float heading = world.carHeading(car);
    const Vec2 at = world.carPosition(car);
    const float out = kCarHalfSize.y + 0.5F; // from the car's center to its left
    world.placePlayer({at.x - (out * std::sin(heading)), at.y + (out * std::cos(heading))});
    pressE(world, lone);
    REQUIRE(world.playerCar() == car);
}

// Steps until the lone car drives at its speed limit, then `seconds` more.
// It calls `beforeStep` with the step count before each step. Returns the
// car's lowest speed after it reached the limit.
float lowestCruiseSpeed(World& world, const LoneCar& lone, float seconds,
                        const std::function<void(int)>& beforeStep = {}) {
    int step = 0;
    const auto once = [&] {
        if (beforeStep) {
            beforeStep(step);
        }
        stepLone(world, lone);
        ++step;
    };
    while (speedOf(world, lone.car) < 0.95F * kStripLimit) {
        REQUIRE(step < 10 * kSimHz); // it takes a few seconds
        once();
    }
    float lowest = speedOf(world, lone.car);
    for (int k = 0; k < static_cast<int>(seconds * kSimHz); ++k) {
        once();
        lowest = std::min(lowest, speedOf(world, lone.car));
    }
    return lowest;
}

} // namespace

TEST_CASE("an AI car follows a car at 5 m/s and never comes closer than 2 m") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // The lead drives along the lane at 5 m/s. It starts 20 m ahead.
    const std::size_t lead = spareParkedCar(world, lone);
    constexpr float kLeadSpeed = 5.0F;
    float closest = std::numeric_limits<float>::max();
    for (int step = 0; step < 25 * kSimHz; ++step) {
        const float along =
            20.0F + (kLeadSpeed * static_cast<float>(step) * static_cast<float>(kSimStepSeconds));
        world.placeCar(lead, onLane(lone, along), headingOf(lone.forward),
                       {lone.forward.x * kLeadSpeed, lone.forward.y * kLeadSpeed});
        stepLone(world, lone);
        closest = std::min(closest, bumperGap(world, lone, lead));
    }
    MESSAGE("closest bumper gap: " << closest << " m, at the end: " << bumperGap(world, lone, lead)
                                   << " m at " << speedOf(world, lone.car) << " m/s");
    CHECK(closest >= 2.0F);
    // It settled in behind, at the lead's speed. At 5 m/s it needs 25 / 7 =
    // 3.6 m to stop, so it follows about 7 m back.
    CHECK(speedOf(world, lone.car) == doctest::Approx(kLeadSpeed).epsilon(0.05));
    CHECK(bumperGap(world, lone, lead) > 5.0F);
    CHECK(bumperGap(world, lone, lead) < 9.0F);
}

TEST_CASE("an AI car stops 2 to 3.5 m behind a car in its lane, and drives on when it leaves") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t blocker = spareParkedCar(world, lone);
    const Vec2 parkedAt = world.carPosition(blocker);
    const float parkedHeading = world.carHeading(blocker);
    world.placeCar(blocker, onLane(lone, 40.0F), headingOf(lone.forward));
    // The player sits in it, so it may drive on at any moment. The AI car
    // waits behind it. (It drives around a car that stands still for good,
    // see the detour tests below.)
    sitPlayerIn(world, lone, blocker);
    for (int step = 0; step < 12 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    MESSAGE("bumper gap at rest: " << bumperGap(world, lone, blocker));
    CHECK(speedOf(world, lone.car) < 0.1F);
    CHECK(bumperGap(world, lone, blocker) >= 2.0F);
    CHECK(bumperGap(world, lone, blocker) <= 3.5F);

    // The car leaves, back to its spot at the curb.
    world.placeCar(blocker, parkedAt, parkedHeading);
    const Vec2 stoppedAt = world.carPosition(lone.car);
    for (int step = 0; step < 5 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    CHECK(distanceBetween(stoppedAt, world.carPosition(lone.car)) > 20.0F);
    CHECK(speedOf(world, lone.car) > 0.9F * kStripLimit);
}

TEST_CASE("an AI car passes the cars parked at the curb at its speed limit") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // To be sure of one, a parked car 100 m ahead, where the street's own
    // parked cars stand.
    world.placeCar(spareParkedCar(world, lone), onLane(lone, 100.0F, kParkedRight),
                   headingOf(lone.forward));
    const float lowest = lowestCruiseSpeed(world, lone, 25.0F);
    MESSAGE("lowest speed: " << lowest);
    CHECK(lowest >= 0.9F * kStripLimit);
    // It passed that car, and the street's own parked cars on its side.
    const float driven = alongLane(lone, world.carPosition(lone.car));
    int passed = 0;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        const Vec2 at = world.carPosition(i);
        if (world.carIsParked(i) && std::abs(rightOfLane(lone, at) - kParkedRight) < 0.1F &&
            alongLane(lone, at) > 0.0F && alongLane(lone, at) < driven) {
            ++passed;
        }
    }
    MESSAGE("parked cars passed: " << passed << " in " << driven << " m");
    CHECK(passed >= 3);
}

TEST_CASE("an AI car does not slow for a car that comes the other way in the other lane") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = spareParkedCar(world, lone);
    const auto placeOncoming = [&](int step) {
        const float along =
            200.0F - (kStripLimit * static_cast<float>(step) * static_cast<float>(kSimStepSeconds));
        world.placeCar(oncoming, onLane(lone, along, -kOtherLaneLeft),
                       headingOf(lone.forward) + kPi,
                       {-lone.forward.x * kStripLimit, -lone.forward.y * kStripLimit});
    };
    const float lowest = lowestCruiseSpeed(world, lone, 12.0F, placeOncoming);
    MESSAGE("lowest speed: " << lowest);
    CHECK(lowest >= 0.9F * kStripLimit);
    // They met and passed each other.
    CHECK(alongLane(lone, world.carPosition(oncoming)) + 20.0F <
          alongLane(lone, world.carPosition(lone.car)));
}

TEST_CASE("an AI car stops before the player standing in its lane, with no contact") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    world.placePlayer(onLane(lone, 35.0F));
    float closest = std::numeric_limits<float>::max(); // bumper to person
    for (int step = 0; step < 10 * kSimHz; ++step) {
        stepLone(world, lone);
        closest = std::min(closest, distanceToBox(world.playerPosition(), carBox(world, lone.car)) -
                                        kPlayerRadius);
    }
    MESSAGE("closest: " << closest);
    CHECK(speedOf(world, lone.car) < 0.1F);
    CHECK(closest >= 2.0F);
    CHECK(closest <= 3.5F);
}

TEST_CASE("an AI car stops before a pedestrian who stands on the road, with no contact") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    std::optional<std::size_t> person;
    for (std::size_t i = 0; i < world.pedestrianCount() && !person; ++i) {
        if (world.pedestrianActive(i)) {
            person = i;
        }
    }
    REQUIRE(person);
    // The test holds the person in the lane, as on a crossing. Then they
    // step off the road, and the car drives on.
    float closest = std::numeric_limits<float>::max(); // bumper to person
    for (int step = 0; step < 10 * kSimHz; ++step) {
        world.placePedestrian(*person, onLane(lone, 35.0F));
        stepLone(world, lone);
        closest = std::min(
            closest, distanceToBox(world.pedestrianPosition(*person), carBox(world, lone.car)) -
                         kPedestrianRadius);
    }
    MESSAGE("closest: " << closest);
    CHECK(speedOf(world, lone.car) < 0.1F);
    CHECK(closest >= 2.0F);
    CHECK(closest <= 3.5F);

    const Vec2 stoppedAt = world.carPosition(lone.car);
    for (int step = 0; step < 5 * kSimHz; ++step) {
        world.placePedestrian(*person, onLane(lone, 35.0F, -kStripWidth));
        stepLone(world, lone);
    }
    CHECK(distanceBetween(stoppedAt, world.carPosition(lone.car)) > 10.0F);
}

TEST_CASE("a car that sticks 0.5 m into the lane stops an AI car, which is blocked after 15 s") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // A parked car's side is 1.15 m from the lane's line here. This one
    // stands 0.5 m closer: 0.65 m from the line. The player sits in it, so
    // the AI car waits for it to drive on, and does not drive around it.
    const std::size_t blocker = spareParkedCar(world, lone);
    world.placeCar(blocker, onLane(lone, 40.0F, kParkedRight - 0.5F), headingOf(lone.forward));
    sitPlayerIn(world, lone, blocker);
    int standing = 0; // steps that the car stood still
    for (int step = 0; step < 20 * kSimHz && standing < 14 * kSimHz; ++step) {
        stepLone(world, lone);
        REQUIRE_FALSE(boxTouchesBox(carBox(world, lone.car), carBox(world, blocker)));
        if (speedOf(world, lone.car) < kCarStopSpeed) {
            ++standing;
        }
    }
    REQUIRE(standing == 14 * kSimHz);
    MESSAGE("bumper gap at rest: " << bumperGap(world, lone, blocker));
    CHECK(bumperGap(world, lone, blocker) >= 2.0F);
    CHECK(bumperGap(world, lone, blocker) <= 3.5F);

    // Out of view after 14 s: it is not blocked yet, so it stays.
    const Vec2 stoppedAt = world.carPosition(lone.car);
    const Vec2 away = onLane(lone, alongLane(lone, stoppedAt) - 100.0F);
    REQUIRE(distanceBetween(away, stoppedAt) >
            viewRadius(lone.cameraDistance) + kStrandedViewMargin);
    world.placeCamera(away, lone.cameraDistance);
    world.update(InputState{});
    keepOnly(world, lone.car);
    REQUIRE(world.carActive(lone.car));

    // In view again, until it has stood for 16 s. Then out of view, it goes.
    for (int step = 0; step < 2 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    CHECK(distanceBetween(stoppedAt, world.carPosition(lone.car)) < 0.1F);
    world.placeCamera(away, lone.cameraDistance);
    world.update(InputState{});
    // Its slot is free, so a new car may take it at once, somewhere else.
    CHECK((!world.carActive(lone.car) ||
           distanceBetween(world.carPosition(lone.car), stoppedAt) > 1.0F));
}

TEST_CASE("an AI car pushed while it waits is still excused when it drives off") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    world.placePlayer(onLane(lone, 35.0F));
    for (int step = 0; step < 10 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    REQUIRE(speedOf(world, lone.car) < 0.1F);

    // A crash while it waits: the car ends up 1.1 m to the left of its
    // lane, turned 0.5 rad (29 degrees) to the left. The spare car touches
    // its left side for a few steps, then goes back to the curb.
    const Vec2 waitedAt = world.carPosition(lone.car);
    const float heading = headingOf(lone.forward) + 0.5F;
    const Vec2 shoved = onLane(lone, alongLane(lone, waitedAt), -1.1F);
    world.placeCar(lone.car, shoved, heading);
    const std::size_t spare = spareParkedCar(world, lone);
    const Vec2 parkedAt = world.carPosition(spare);
    const float parkedHeading = world.carHeading(spare);
    const Vec2 left{-std::sin(heading), std::cos(heading)};
    const float apart = (2.0F * kCarHalfSize.y) - 0.02F; // 2 cm into each other
    // It moves toward the car at 0.5 m/s. A body that moves is awake, so
    // Box2D sees the touch.
    world.placeCar(spare, {shoved.x + (left.x * apart), shoved.y + (left.y * apart)}, heading,
                   {-left.x * 0.5F, -left.y * 0.5F});
    for (int step = 0; step < 5; ++step) {
        stepLone(world, lone);
    }
    world.placeCar(spare, parkedAt, parkedHeading);

    // It waits 3 s more: longer than the touch memory of a moving car.
    for (int step = 0; step < 3 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    REQUIRE(speedOf(world, lone.car) < 0.1F);

    // The player steps away. The car drives off and steers back to its
    // lane. On the way it goes past kMaxLaneError, which the touch excuses
    // (stepLone() fails on any broken rule).
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    float farthest = 0.0F; // the most it was off its lane's line
    for (int step = 0; step < 10 * kSimHz; ++step) {
        stepLone(world, lone);
        farthest = std::max(farthest, std::abs(rightOfLane(lone, world.carPosition(lone.car))));
    }
    MESSAGE("farthest off the lane's line: " << farthest);
    CHECK(farthest > kMaxLaneError);
    CHECK_FALSE(world.trafficStranded(lone.car));
    CHECK(std::abs(rightOfLane(lone, world.carPosition(lone.car))) < 0.3F);
    CHECK(speedOf(world, lone.car) > 0.9F * kStripLimit);
}

TEST_CASE("a pedestrian who walks into the front of a standing AI car turns back") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // The AI car will stand on a sidewalk, nose to a person who walks
    // toward it, with its front bumper 3 m ahead of them. As in #227, where
    // the player's car had shoved an AI car onto the sidewalk. The car is
    // far from its lane there, so its agent holds it still.
    const auto carSpot = [&world](std::size_t i) {
        const Vec2 way = facingOf(world.pedestrianFacing(i));
        return TurnedBox{add(world.pedestrianPosition(i),
                             scaled(way, 3.0F + kPedestrianRadius + kCarHalfSize.x)),
                         kCarHalfSize, headingOf({-way.x, -way.y})};
    };
    // The person walks east or west along a sidewalk of the south street,
    // far from its bends. Nobody else stands near the car's spot.
    const auto nobodyNear = [&world](std::size_t person, const TurnedBox& spot) {
        for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
            if (i != person && world.pedestrianActive(i) &&
                distanceToBox(world.pedestrianPosition(i), spot) < 2.0F) {
                return false;
            }
        }
        return true;
    };
    std::optional<std::size_t> person;
    for (std::size_t i = 0; i < world.pedestrianCount() && !person; ++i) {
        const Vec2 at = world.pedestrianPosition(i);
        if (world.pedestrianActive(i) && world.pedestrianState(i) == WalkerState::Walk &&
            std::abs(at.y) < kStripWidth && std::abs(at.x) < kStripHalf - 100.0F &&
            std::abs(std::cos(world.pedestrianFacing(i))) > 0.99F && nobodyNear(i, carSpot(i))) {
            person = i;
        }
    }
    REQUIRE(person);
    const Vec2 way = facingOf(world.pedestrianFacing(*person));
    const TurnedBox spot = carSpot(*person);
    world.placeCar(lone.car, spot.center, spot.heading);
    const auto gap = [&] {
        return distanceToBox(world.pedestrianPosition(*person), carBox(world, lone.car)) -
               kPedestrianRadius;
    };

    // They walk into the car's nose, and it stops them.
    int step = 0;
    for (; step < 5 * kSimHz && gap() > 0.05F; ++step) {
        stepLone(world, lone);
    }
    REQUIRE(gap() <= 0.05F);
    const int touchedAt = step;
    // Within the stuck time and 2 s more, they walk away the way they came.
    for (; step < touchedAt + static_cast<int>((kStuckSeconds + 2.0F) * kSimHz); ++step) {
        stepLone(world, lone);
    }
    CHECK(gap() > 2.0F);
    CHECK(dot(facingOf(world.pedestrianFacing(*person)), way) < -0.9F);
    // The car never moved. In this run another person walks into the back
    // of the one at the car. The two of them once pushed the car 0.45 m
    // along (#237).
    CHECK(speedOf(world, lone.car) < 0.1F);
    CHECK(distanceBetween(spot.center, world.carPosition(lone.car)) < 0.01F);
}

// --- Which touch excuses a crash (#245) -------------------------------------------

namespace {

// The player gets into a parked car in the open middle of the strip city's
// loop, 100 m from the nearest street. The car faces east. Returns its index.
std::size_t getInCarOffStreet(World& world) {
    std::optional<std::size_t> parked;
    for (std::size_t i = 0; i < world.carCount() && !parked; ++i) {
        if (world.carIsParked(i)) {
            parked = i;
        }
    }
    REQUIRE(parked);
    const Vec2 middle{0.0F, kStripDepth / 2.0F};
    world.placePlayer(middle);
    world.placeCar(*parked, {middle.x, middle.y + 2.0F}, 0.0F);
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar() == parked);
    return *parked;
}

// The first `count` active pedestrians.
std::vector<std::size_t> somePeople(const World& world, std::size_t count) {
    std::vector<std::size_t> people;
    for (std::size_t i = 0; i < world.pedestrianCount() && people.size() < count; ++i) {
        if (world.pedestrianActive(i)) {
            people.push_back(i);
        }
    }
    REQUIRE(people.size() == count);
    return people;
}

// True if person `i` touches car `car`, as the crash check counts a touch.
bool personTouchesCar(const World& world, std::size_t i, std::size_t car) {
    return distanceToBox(world.pedestrianPosition(i), carBox(world, car)) <=
           kPedestrianRadius + (kTrafficTouchMargin / 2.0F);
}

// True if two cars touch, as the crash check counts a touch.
bool carsTouch(const World& world, std::size_t a, std::size_t b) {
    constexpr float kHalfMargin = kTrafficTouchMargin / 2.0F;
    const Vec2 grown{kCarHalfSize.x + kHalfMargin, kCarHalfSize.y + kHalfMargin};
    return boxTouchesBox({world.carPosition(a), grown, world.carHeading(a)},
                         {world.carPosition(b), grown, world.carHeading(b)});
}

// The message for a crash of AI cars `a` and `b`.
std::string crashOf(std::size_t a, std::size_t b) {
    return "AI cars " + std::to_string(std::min(a, b)) + " and " + std::to_string(std::max(a, b)) +
           " crashed";
}

// Turns every AI car off. Then `count` AI cars stand nose to tail on the
// south street, going east, 4 mm apart: as close as two boxes that Box2D
// lets rest against each other. Returns them from the back to the front.
std::vector<std::size_t> touchingQueue(World& world, std::uint32_t count) {
    for (const std::size_t i : activeAiCars(world)) {
        world.deactivateCar(i);
    }
    constexpr float kTouching = 0.004F;
    std::vector<std::size_t> cars;
    for (std::uint32_t k = 0; k < count; ++k) {
        const float station =
            kStripHalf + (static_cast<float>(k) * ((2.0F * kCarHalfSize.x) + kTouching));
        const std::optional<std::size_t> car = world.startTrafficCar(0, station, k + 1);
        REQUIRE(car);
        cars.push_back(*car);
    }
    return cars;
}

// One step in which only the AI cars in `ours` drive. The pool may fill
// again in a step, so every other AI car is turned off after it. Returns
// the broken rules.
std::vector<std::string> stepOnly(World& world, std::span<const std::size_t> ours) {
    world.update(InputState{});
    for (const std::size_t i : activeAiCars(world)) {
        if (std::ranges::find(ours, i) == ours.end()) {
            world.deactivateCar(i);
        }
    }
    return world.checkInvariants();
}

// True if car `car` moved faster than kCarStopSpeed in the last step. The
// crash check measures it this way, from the distance the car moved.
bool movedInStep(const World& world, std::size_t car) {
    return distanceBetween(world.previousCarPosition(car), world.carPosition(car)) >
           kCarStopSpeed * static_cast<float>(kSimStepSeconds);
}

// Counts the moves of two AI cars that touch, as the crash check counts
// them for their touch (see kCrashExcuseSteps). Each move runs the touch's
// excuse down by one step. A move is a step in which a car moved faster
// than kCarStopSpeed, or got more than kCarStopSpeed times one step away
// from where it stood at the last move. The second kind catches a slow push.
struct TouchMoves {
    std::size_t first = 0;
    std::size_t second = 0;
    Vec2 firstAt;
    Vec2 secondAt;
    int count = 0;

    // Starts to count from where the two cars stand now.
    void start(const World& world) {
        firstAt = world.carPosition(first);
        secondAt = world.carPosition(second);
        count = 0;
    }
    // Call it after each step.
    void step(const World& world) {
        const float stopStep = kCarStopSpeed * static_cast<float>(kSimStepSeconds);
        if (movedInStep(world, first) || movedInStep(world, second) ||
            distanceBetween(firstAt, world.carPosition(first)) > stopStep ||
            distanceBetween(secondAt, world.carPosition(second)) > stopStep) {
            ++count;
            firstAt = world.carPosition(first);
            secondAt = world.carPosition(second);
        }
    }
};

} // namespace

TEST_CASE("AI cars that touch crash, unless a person the player's car hit touches one") {
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    // Two people: the player's car hits one of them, and never touches the
    // other.
    const std::vector<std::size_t> people = somePeople(world, 2);
    const std::size_t thrown = people[0];
    const std::size_t plain = people[1];
    // The player's car rolls into `thrown` at 1 m/s for one step, far from
    // every street. Then it stops. For kPlayerHitExcuseSteps steps after
    // that, the person counts as the player (see kCrashExcuseSteps).
    const Vec2 spot = world.carPosition(mine);
    world.placePedestrian(thrown, {spot.x + kCarHalfSize.x + kPedestrianRadius + 0.01F, spot.y});
    world.placeCar(mine, spot, 0.0F, {1.0F, 0.0F});
    world.update(InputState{});
    world.placeCar(mine, spot, 0.0F);
    for (const std::size_t i : activeAiCars(world)) {
        world.deactivateCar(i);
    }
    // Three AI cars stand nose to tail on the south street, going east, 4 mm
    // apart: as close as two boxes that Box2D lets rest against each other.
    constexpr float kTouching = 0.004F;
    std::vector<std::size_t> cars; // from the back to the front
    for (std::uint32_t k = 0; k < 3; ++k) {
        const float station =
            kStripHalf + (static_cast<float>(k) * ((2.0F * kCarHalfSize.x) + kTouching));
        const std::optional<std::size_t> car = world.startTrafficCar(0, station, k + 1);
        REQUIRE(car);
        cars.push_back(*car);
    }
    // A spot `gap` meters behind the back car's rear bumper.
    const auto behindBack = [&](float gap) {
        const Vec2 forward = facingOf(world.carHeading(cars[0]));
        return sub(world.carPosition(cars[0]),
                   scaled(forward, kCarHalfSize.x + kPedestrianRadius + gap));
    };
    const auto crashed = [&cars](const std::vector<std::string>& broken, std::size_t k) {
        return reports(broken, crashOf(cars[k], cars[k + 1]));
    };
    const std::uint64_t contactsBefore = world.trafficContactSteps();

    SUBCASE("on their own, they crash") {
        world.update(InputState{});
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK(crashed(broken, 0));
        CHECK(crashed(broken, 1));
    }
    SUBCASE("a person the player's car hit, 10 cm behind the back one, excuses nobody") {
        world.placePedestrian(thrown, behindBack(0.1F));
        world.update(InputState{});
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK(crashed(broken, 0));
        CHECK(crashed(broken, 1));
    }
    SUBCASE("a person the player's car hit touches the back one: the excuse passes to the front") {
        // The player's car can squeeze a person into an AI car and shove it
        // into the next one. That is not the AI's fault. One person at the
        // back bumper stands for that. They walk off to the side, along the
        // bumper, so they still touch it after the step.
        world.placePedestrian(thrown, behindBack(0.002F));
        world.update(InputState{});
        REQUIRE(personTouchesCar(world, thrown, cars[0]));
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK_FALSE(crashed(broken, 0));
        CHECK_FALSE(crashed(broken, 1));
        CHECK(world.trafficContactSteps() == contactsBefore + 1);
    }
    SUBCASE("the same person dies in that step: the excuse holds for its whole 3 s") {
        // The dead leave the street at the end of the step, after the traffic
        // has seen them (see World::removeDead()).
        world.placePedestrian(thrown, behindBack(0.002F));
        world.setPedestrianHealth(thrown, Health{.points = 0.0F});
        world.update(InputState{});
        REQUIRE_FALSE(world.pedestrianActive(thrown));
        CHECK(world.trafficContactSteps() == contactsBefore + 1);
        for (int step = 0; step < kCrashExcuseSteps; ++step) {
            const std::vector<std::string> broken = world.checkInvariants();
            CAPTURE(step);
            CAPTURE(broken);
            REQUIRE(broken.empty());
            world.update(InputState{});
        }
    }
    SUBCASE("a person the player's car never touched excuses nobody") {
        // A person on foot cannot move a car (#237, #239). So their touch
        // does not show that anyone but the AI started the crash.
        world.placePedestrian(plain, behindBack(0.002F));
        world.update(InputState{});
        REQUIRE(personTouchesCar(world, plain, cars[0]));
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK(crashed(broken, 0));
        CHECK(crashed(broken, 1));
    }
    SUBCASE("a person the player's car hit, who touches the back one only before the step, "
            "excuses nobody") {
        // The check reads where everyone is after the step. The person
        // stands just behind the back car's rear right corner, 3 cm to the
        // right of it, and just touches it. In the step they walk off to
        // the right, to their sidewalk, and no longer touch it.
        const Vec2 forward = facingOf(world.carHeading(cars[0]));
        const Vec2 right{forward.y, -forward.x};
        const Vec2 corner = add(sub(world.carPosition(cars[0]), scaled(forward, kCarHalfSize.x)),
                                scaled(right, kCarHalfSize.y));
        world.placePedestrian(thrown, add(sub(corner, scaled(forward, kPedestrianRadius + 0.002F)),
                                          scaled(right, 0.03F)));
        REQUIRE(personTouchesCar(world, thrown, cars[0]));
        world.update(InputState{});
        REQUIRE_FALSE(personTouchesCar(world, thrown, cars[0]));
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        CHECK(crashed(broken, 0));
        CHECK(crashed(broken, 1));
    }
}

TEST_CASE("after one push, two AI cars that stand pressed together stay excused while they stand") {
    // An excused AI car passes on only the excuse it has left (see
    // kCrashExcuseSteps). Before #253 it passed on a full one. Then two
    // excused cars that kept touching renewed each other's excuse in every
    // step, and it never ran out. After #253 it ran out 3 s after the push,
    // though neither car moved. Since #256 their touch keeps the excuse it
    // has while both cars stand still. It runs down only in a step in which
    // one of them moves.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    const std::vector<std::size_t> ours = touchingQueue(world, 2);
    const std::size_t back = ours[0];
    const std::size_t front = ours[1];
    const float heading = world.carHeading(front);
    const Vec2 forward = facingOf(heading);
    // `gap` meters ahead of the front car's front bumper, in its lane: the
    // center of a car whose rear bumper is there.
    const float carLength = 2.0F * kCarHalfSize.x;
    const auto ahead = [&](float gap) {
        return add(world.carPosition(front), scaled(forward, carLength + gap));
    };
    constexpr float kTouching = 0.004F;
    // The moves of the two AI cars after the push. Only those run their
    // touch's excuse down.
    TouchMoves moves{.first = back, .second = front};

    // The push: for one step, the player's car touches the front car's
    // front bumper. That excuses the front car, and it passes the excuse to
    // the back one. Then the two AI cars stand still for `standSteps`.
    int standSteps = 0;
    SUBCASE("the player's car stands against the front car, and they stand for 3.5 s") {
        world.placeCar(mine, ahead(kTouching), heading);
        // Before #256 their excuse ran out after 3 s.
        standSteps = kCrashExcuseSteps + (kSimHz / 2);
    }
    SUBCASE("the player's car rolls back into the front car, which backs up at once") {
        // A moving player's car marks a car that nobody drives (see
        // kPlayerPushExcuseSteps), but never an AI car (#258). If it marked
        // the front car, the back car would take a fresh excuse from it for
        // 0.5 s, and the crash below would come 0.5 s late.
        world.placeCar(mine, ahead(kTouching), heading, scaled(forward, -2.0F));
    }
    REQUIRE(stepOnly(world, ours).empty());
    REQUIRE(carsTouch(world, mine, front));
    REQUIRE(carsTouch(world, back, front));
    moves.start(world);
    // Then the player's car waits 1.5 m ahead. That is closer than an AI
    // car waits behind a car, so both AI cars stand still and keep touching.
    // A car with the player in it may drive on at any moment, so the AI
    // cars do not drive around it.
    world.placeCar(mine, ahead(1.5F), heading);
    // While they stand pressed together, nothing is reported.
    for (int i = 1; i < standSteps; ++i) {
        CAPTURE(i);
        const std::vector<std::string> broken = stepOnly(world, ours);
        CAPTURE(broken);
        REQUIRE(broken.empty());
        REQUIRE(carsTouch(world, back, front));
        moves.step(world);
    }
    MESSAGE("moves after the push: " << moves.count);
    // They came to rest soon after the push.
    REQUIRE(moves.count < kSimHz / 2);

    // Then the front car backs into the back one at 1.5 m/s, as if its
    // agent had a bug, and keeps pressing. It pushes the back car along.
    // Each move runs the touch's excuse down. When it runs out, it is the
    // AI's crash.
    bool reported = false;
    for (int i = 0; i < 2 * kCrashExcuseSteps && !reported; ++i) {
        CAPTURE(i);
        world.placeCar(front, world.carPosition(front), world.carHeading(front),
                       scaled(forward, -1.5F));
        const std::vector<std::string> broken = stepOnly(world, ours);
        CAPTURE(broken);
        REQUIRE(carsTouch(world, back, front));
        moves.step(world);
        CAPTURE(moves.count);
        reported = reports(broken, crashOf(back, front));
        CHECK(reported == (moves.count >= kCrashExcuseSteps));
        if (!reported) {
            REQUIRE(broken.empty());
        }
    }
    CHECK(reported);

    // A new push excuses them again, at once. The two AI cars stop first,
    // where they are, so that they still touch.
    world.placeCar(back, world.carPosition(back), world.carHeading(back));
    world.placeCar(front, world.carPosition(front), world.carHeading(front));
    world.placeCar(mine, ahead(kTouching), world.carHeading(front));
    const std::vector<std::string> pushedAgain = stepOnly(world, ours);
    CAPTURE(pushedAgain);
    REQUIRE(carsTouch(world, mine, front));
    CHECK(pushedAgain.empty());
}

TEST_CASE("two AI cars that stand pressed together keep their excuse to themselves") {
    // Their touch keeps its excuse while they stand still (see
    // kCrashExcuseSteps). The excuse belongs to the touch, not to the cars,
    // so no car passes it on. If the cars kept it, the back car would pass
    // it to a third car that drives into it, and that crash would be
    // excused too.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    std::vector<std::size_t> ours = touchingQueue(world, 2);
    const std::size_t back = ours[0];
    const std::size_t front = ours[1];
    const float heading = world.carHeading(front);
    const Vec2 forward = facingOf(heading);
    const float carLength = 2.0F * kCarHalfSize.x;
    // The push: for one step, the player's car touches the front car's
    // front bumper. Then it waits 1.5 m ahead, so both AI cars stand still.
    world.placeCar(mine, add(world.carPosition(front), scaled(forward, carLength + 0.004F)),
                   heading);
    REQUIRE(stepOnly(world, ours).empty());
    REQUIRE(carsTouch(world, mine, front));
    world.placeCar(mine, add(world.carPosition(front), scaled(forward, carLength + 1.5F)), heading);
    // They stand pressed together for 3.5 s. The excuse of the cars
    // themselves runs out after 3 s.
    for (int i = 1; i < kCrashExcuseSteps + (kSimHz / 2); ++i) {
        CAPTURE(i);
        REQUIRE(stepOnly(world, ours).empty());
        REQUIRE(carsTouch(world, back, front));
    }

    // A third AI car stands 0.3 m behind the back one. Then it drives into
    // it at 2 m/s, as if its agent had a bug. It crashes at once, and the
    // two pressed cars still do not.
    const std::optional<std::size_t> third = world.startTrafficCar(0, kStripHalf - 10.0F, 3);
    REQUIRE(third);
    ours.push_back(*third);
    world.placeCar(*third, sub(world.carPosition(back), scaled(forward, carLength + 0.3F)),
                   world.carHeading(back));
    REQUIRE(stepOnly(world, ours).empty());
    bool reported = false;
    for (int i = 0; i < kSimHz / 2 && !reported; ++i) {
        CAPTURE(i);
        world.placeCar(*third, world.carPosition(*third), world.carHeading(*third),
                       scaled(forward, 2.0F));
        const std::vector<std::string> broken = stepOnly(world, ours);
        CAPTURE(broken);
        reported = reports(broken, crashOf(*third, back));
        CHECK_FALSE(reports(broken, crashOf(back, front)));
    }
    CHECK(reported);
}

TEST_CASE("two AI cars that stand pressed together crash when one keeps pushing slowly") {
    // A car that pushes a car which holds still is slowed down by it. An AI
    // car's engine is weaker than the brake of a car that holds still. So a
    // faulty AI car can push another one for meters, and move less than
    // kCarStopSpeed in every step. Such a slow push runs the touch's excuse
    // down too: one step for each kCarStopSpeed times one step (8.3 mm) that
    // it moves a car (see kCrashExcuseSteps). Before, only a step faster than
    // kCarStopSpeed counted, and a slow push was never reported.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    const std::vector<std::size_t> ours = touchingQueue(world, 2);
    const std::size_t back = ours[0];
    const std::size_t front = ours[1];
    const float heading = world.carHeading(front);
    const Vec2 forward = facingOf(heading);
    const float carLength = 2.0F * kCarHalfSize.x;
    // The push: for one step, the player's car touches the front car's
    // front bumper. Then it waits 1.5 m ahead, and both AI cars stand still
    // for 3.5 s.
    world.placeCar(mine, add(world.carPosition(front), scaled(forward, carLength + 0.004F)),
                   heading);
    REQUIRE(stepOnly(world, ours).empty());
    REQUIRE(carsTouch(world, mine, front));
    TouchMoves moves{.first = back, .second = front};
    moves.start(world);
    world.placeCar(mine, add(world.carPosition(front), scaled(forward, carLength + 1.5F)), heading);
    for (int i = 1; i < kCrashExcuseSteps + (kSimHz / 2); ++i) {
        CAPTURE(i);
        REQUIRE(stepOnly(world, ours).empty());
        REQUIRE(carsTouch(world, back, front));
        moves.step(world);
    }
    REQUIRE(moves.count == 0);

    // Then the front car backs into the back one at 0.6 m/s, as if its
    // agent had a bug, and keeps pressing. The back car holds still with its
    // brake, so both move less than kCarStopSpeed in every step.
    const Vec2 pushedFrom = world.carPosition(back);
    bool reported = false;
    int steps = 0;
    for (; steps < 20 * kSimHz && !reported; ++steps) {
        CAPTURE(steps);
        world.placeCar(front, world.carPosition(front), world.carHeading(front),
                       scaled(forward, -0.6F));
        const std::vector<std::string> broken = stepOnly(world, ours);
        CAPTURE(broken);
        REQUIRE(carsTouch(world, back, front));
        REQUIRE_FALSE(movedInStep(world, back));
        REQUIRE_FALSE(movedInStep(world, front));
        moves.step(world);
        CAPTURE(moves.count);
        reported = reports(broken, crashOf(back, front));
        CHECK(reported == (moves.count >= kCrashExcuseSteps));
        if (!reported) {
            REQUIRE(broken.empty());
        }
    }
    MESSAGE("the front car pushed the back car "
            << distanceBetween(pushedFrom, world.carPosition(back)) << " m in " << steps
            << " steps");
    CHECK(reported);
}

TEST_CASE("the player's car hits a person into a waiting AI car, into the next: no crash") {
    // The case behind the rule for people in kCrashExcuseSteps. The player's
    // car hits a person at a waiting AI car's rear bumper. It never touches
    // that car itself, but it shoves it into the car ahead. Only the
    // person's touch shows that the player started it. A shoved AI car keeps
    // its brake fully down once it is closer than kStandstillGap to the car
    // ahead (#261). So a hit slower than kCarKillSpeed shoves it less than
    // 2 m, and the two AI cars stand only 1 m apart here. That is closer than
    // they would wait, but they do not back up.
    // A hit faster than kCarKillSpeed kills the person in that same step
    // (#347). Then the player's car drives on into the AI car itself. That
    // must fail no rule either, up to top speed.
    for (const float hit : {8.0F, 9.0F, 14.0F, kCarTopSpeed}) {
        CAPTURE(hit);
        const bool kills = hit > kCarKillSpeed;
        const float apart = kills ? kStandstillGap : 1.0F;
        World world(stripCity());
        world.placePlayer({0.0F, kStripDepth / 2.0F});
        world.update(InputState{});
        const std::size_t mine = getInCarOffStreet(world);
        for (const std::size_t i : activeAiCars(world)) {
            world.deactivateCar(i);
        }
        // Two AI cars stand on the south street, going east: `back`, and
        // `front` that is `apart` ahead of it. A parked car stands in the
        // lane kStandstillGap ahead of `front`, so both wait.
        const float carLength = 2.0F * kCarHalfSize.x;
        const std::optional<std::size_t> back = world.startTrafficCar(0, kStripHalf, 1);
        const std::optional<std::size_t> front =
            world.startTrafficCar(0, kStripHalf + carLength + apart, 2);
        REQUIRE(back);
        REQUIRE(front);
        const Vec2 forward = facingOf(world.carHeading(*back));
        std::optional<std::size_t> wall;
        for (std::size_t i = 0; i < world.carCount() && !wall; ++i) {
            if (world.carIsParked(i) && i != mine) {
                wall = i;
            }
        }
        REQUIRE(wall);
        world.placeCar(*wall,
                       add(world.carPosition(*front), scaled(forward, carLength + kStandstillGap)),
                       world.carHeading(*front));
        // One step. Only our two AI cars drive. The pool may fill again in a
        // step, so every other AI car is turned off after it.
        const auto step = [&](const InputState& input) {
            world.update(input);
            for (const std::size_t i : activeAiCars(world)) {
                if (i != *back && i != *front) {
                    world.deactivateCar(i);
                }
            }
            return world.checkInvariants();
        };
        for (int i = 0; i < kSimHz; ++i) {
            REQUIRE(step(InputState{}).empty());
        }
        REQUIRE(speedOf(world, *back) < 0.1F);
        REQUIRE(speedOf(world, *front) < 0.1F);

        // A person stands at the back car's rear bumper. The player's car
        // comes from behind at `hit`, 0.3 m from them, with the gas held
        // down for 5 s.
        const std::size_t person = somePeople(world, 1).front();
        const Vec2 at = sub(world.carPosition(*back),
                            scaled(forward, kCarHalfSize.x + kPedestrianRadius + 0.002F));
        world.placePedestrian(person, at);
        world.placeCar(mine, sub(at, scaled(forward, kPedestrianRadius + 0.3F + kCarHalfSize.x)),
                       world.carHeading(*back), scaled(forward, hit));
        const Vec2 waitedAt = world.carPosition(*back);
        const std::uint64_t contactsBefore = world.trafficContactSteps();
        bool touchedBack = false;
        bool reported = false;
        std::vector<std::string> allBroken;
        InputState gas;
        gas.drive.throttle = 1.0F;
        for (int i = 0; i < 5 * kSimHz; ++i) {
            const std::vector<std::string> broken = step(gas);
            reported = reported || reports(broken, crashOf(*back, *front));
            touchedBack = touchedBack || carsTouch(world, mine, *back);
            for (const std::string& b : broken) {
                if (!reports(allBroken, b)) {
                    allBroken.push_back(b);
                }
            }
        }
        const float shoved = dot(sub(world.carPosition(*back), waitedAt), forward);
        MESSAGE("hit " << hit << " m/s: the back car moved " << shoved << " m, contacts "
                       << (world.trafficContactSteps() - contactsBefore) << ", player touched it "
                       << touchedBack);
        CAPTURE(allBroken);
        CHECK(world.kills() == (kills ? 1 : 0));
        CHECK(world.killsByAiCars() == 0);
        // The person stayed between the player's car and the back car, or
        // died and left the way free. In both cases the back car hit the
        // front one.
        REQUIRE(touchedBack == kills);
        REQUIRE(world.trafficContactSteps() > contactsBefore);
        CHECK_FALSE(reported);
        CHECK(allBroken.empty());
    }
}

TEST_CASE("an AI car that a plain person touched, and that then runs into another, crashes") {
    // A person on foot cannot move a car (#237, #239). So a touch from a
    // person whom the player's car did not hit excuses nothing (see
    // kCrashExcuseSteps). Before #245 it excused the car for 0.5 s, and that
    // hid this crash.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    for (const std::size_t i : activeAiCars(world)) {
        world.deactivateCar(i);
    }
    // Car A stands on the south street, going east. The player stands on its
    // lane 4 m ahead of its nose, so A waits there.
    const std::optional<std::size_t> front = world.startTrafficCar(0, kStripHalf, 1);
    REQUIRE(front);
    const Vec2 startedAt = world.carPosition(*front);
    const Vec2 forward = facingOf(world.carHeading(*front));
    world.placePlayer(add(startedAt, scaled(forward, kCarHalfSize.x + 4.0F + kPlayerRadius)));
    // One step. Only our AI cars drive. The pool may fill again in a step,
    // so every other AI car is turned off after it.
    std::vector<std::size_t> ours{*front};
    const auto step = [&] {
        world.update(InputState{});
        for (const std::size_t i : activeAiCars(world)) {
            if (std::ranges::find(ours, i) == ours.end()) {
                world.deactivateCar(i);
            }
        }
        return world.checkInvariants();
    };
    for (int i = 0; i < 3 * kSimHz; ++i) {
        REQUIRE(step().empty());
    }
    REQUIRE(speedOf(world, *front) < 0.1F);
    // Car B stands 30 cm behind A. That is closer than it would wait, but
    // it does not back up.
    const float moved = dot(sub(world.carPosition(*front), startedAt), forward);
    const std::optional<std::size_t> back =
        world.startTrafficCar(0, kStripHalf + moved - (2.0F * kCarHalfSize.x) - 0.3F, 2);
    REQUIRE(back);
    ours.push_back(*back);
    REQUIRE(step().empty());
    REQUIRE(speedOf(world, *back) < 0.1F);

    // A person touches B's rear bumper in one step. Then they go back to
    // where they were.
    const std::size_t person = somePeople(world, 1).front();
    const Vec2 home = world.pedestrianPosition(person);
    world.placePedestrian(person,
                          sub(world.carPosition(*back),
                              scaled(forward, kCarHalfSize.x + kPedestrianRadius + 0.002F)));
    REQUIRE(step().empty());
    REQUIRE(personTouchesCar(world, person, *back));
    world.placePedestrian(person, home);

    // At once, B drives off at 3 m/s, as if its agent had a bug. Its gap
    // keeping brakes, but too late: it runs into A within 0.5 s.
    world.placeCar(*back, world.carPosition(*back), world.carHeading(*back), scaled(forward, 3.0F));
    bool reported = false;
    for (int i = 0; i < kSimHz / 2 && !reported; ++i) {
        reported = reports(step(), crashOf(*front, *back));
    }
    CHECK(reported);
}

// --- A car that the player's car pushes (#258) ------------------------------------

namespace {

// The first car that is not a traffic car and not in `skip`.
std::size_t parkedCarBut(const World& world, std::initializer_list<std::size_t> skip) {
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsParked(i) && std::ranges::find(skip, i) == skip.end()) {
            return i;
        }
    }
    FAIL("no parked car left");
    return 0;
}

} // namespace

TEST_CASE(
    "AI cars that touch crash, unless a car the moving player's car just pushed touches one") {
    // A car that nobody drives counts as the player's car for
    // kPlayerPushExcuseSteps after the moving player's car touched it (see
    // kCrashExcuseSteps). Each subcase leaves a parked car with or without
    // that mark, off the street. Then the car stands at the back bumper of
    // three AI cars that touch.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    const std::size_t pushed = parkedCarBut(world, {mine});
    // In the open middle of the loop, 100 m from every street: the player's
    // car stands at `spot`, facing east. `ahead` is the place of a car 4 mm
    // in front of it. The parked car waits at `aside`, 20 m north, until the
    // end.
    const float carLength = 2.0F * kCarHalfSize.x;
    const Vec2 spot = world.carPosition(mine);
    const Vec2 ahead{spot.x + carLength + 0.004F, spot.y};
    const Vec2 aside{spot.x, spot.y + 20.0F};
    // One step in which the player's car rolls east at `speed` into the
    // parked car. Then the player's car stands still at `spot` again.
    const auto rollInto = [&](float speed) {
        world.placeCar(pushed, ahead, 0.0F);
        world.placeCar(mine, spot, 0.0F, {speed, 0.0F});
        world.update(InputState{});
        REQUIRE(carsTouch(world, mine, pushed));
        world.placeCar(mine, spot, 0.0F);
        world.placeCar(pushed, aside, 0.0F);
    };
    const auto wait = [&world](int steps) {
        for (int i = 0; i < steps; ++i) {
            world.update(InputState{});
        }
    };
    bool excused = false;

    SUBCASE("nobody pushed it: they crash") {
        world.placeCar(pushed, aside, 0.0F);
        wait(1);
    }
    SUBCASE("the player's car pushed it in the last step: it counts as the player's car") {
        rollInto(1.0F);
        excused = true;
    }
    SUBCASE("the mark covers the push and kPlayerPushExcuseSteps - 1 steps after it") {
        rollInto(1.0F);
        wait(kPlayerPushExcuseSteps - 2); // the step below is the last one
        excused = true;
    }
    SUBCASE("one step later the mark has run out: they crash") {
        rollInto(1.0F);
        wait(kPlayerPushExcuseSteps - 1);
    }
    SUBCASE("it rolled into the player's car, which stood still: they crash") {
        // A player's car that stood still pushed nobody. Something else
        // pushed the car, so it gets no mark.
        world.placeCar(pushed, ahead, 0.0F, {-0.3F, 0.0F});
        world.update(InputState{});
        REQUIRE(carsTouch(world, mine, pushed));
        world.placeCar(pushed, aside, 0.0F);
    }

    // The parked car stands 2 mm behind the back car, and one step runs.
    const std::vector<std::size_t> queue = touchingQueue(world, 3);
    const float heading = world.carHeading(queue[0]);
    world.placeCar(pushed,
                   sub(world.carPosition(queue[0]), scaled(facingOf(heading), carLength + 0.002F)),
                   heading);
    const std::uint64_t contactsBefore = world.trafficContactSteps();
    world.update(InputState{});
    REQUIRE(carsTouch(world, pushed, queue[0]));
    REQUIRE(world.trafficContactSteps() == contactsBefore + 1);
    const std::vector<std::string> broken = world.checkInvariants();
    CAPTURE(broken);
    CAPTURE(excused);
    // An excused back car passes its excuse on to the front.
    CHECK(reports(broken, crashOf(queue[0], queue[1])) == !excused);
    CHECK(reports(broken, crashOf(queue[1], queue[2])) == !excused);
}

TEST_CASE("the player's car shoves a parked car into a waiting AI car, into the next: no crash") {
    // The case behind the rule for cars in kCrashExcuseSteps (#258). The
    // player's car, with the gas held down, pushes a parked car into a
    // waiting AI car. It never touches that AI car itself, but it shoves it
    // into the car ahead. Only the parked car's touch shows that the player
    // started it. The parked car's brake takes some of the push. The shoved
    // AI car keeps its brake fully down once it is closer than
    // kStandstillGap to the car ahead (#261). So the player's car must hit
    // at 13 m/s or more. At 11 m/s the back car moved only 1.9 m, and
    // stopped short of the front one.
    for (const float hit : {15.0F, 20.0F, 25.0F}) {
        CAPTURE(hit);
        World world(stripCity());
        world.placePlayer({0.0F, kStripDepth / 2.0F});
        world.update(InputState{});
        const std::size_t mine = getInCarOffStreet(world);
        for (const std::size_t i : activeAiCars(world)) {
            world.deactivateCar(i);
        }
        // Two AI cars stand on the south street, going east: `back`, and
        // `front` kStandstillGap ahead of it. A parked car stands in the
        // lane kStandstillGap ahead of `front`, so both wait.
        const float carLength = 2.0F * kCarHalfSize.x;
        const std::optional<std::size_t> back = world.startTrafficCar(0, kStripHalf, 1);
        const std::optional<std::size_t> front =
            world.startTrafficCar(0, kStripHalf + carLength + kStandstillGap, 2);
        REQUIRE(back);
        REQUIRE(front);
        const float heading = world.carHeading(*back);
        const Vec2 forward = facingOf(heading);
        const std::size_t wall = parkedCarBut(world, {mine});
        const std::size_t pushed = parkedCarBut(world, {mine, wall});
        world.placeCar(wall,
                       add(world.carPosition(*front), scaled(forward, carLength + kStandstillGap)),
                       world.carHeading(*front));
        // One step. Only our two AI cars drive. The pool may fill again in a
        // step, so every other AI car is turned off after it.
        const auto step = [&](const InputState& input) {
            world.update(input);
            for (const std::size_t i : activeAiCars(world)) {
                if (i != *back && i != *front) {
                    world.deactivateCar(i);
                }
            }
            return world.checkInvariants();
        };
        for (int i = 0; i < kSimHz; ++i) {
            REQUIRE(step(InputState{}).empty());
        }
        REQUIRE(speedOf(world, *back) < 0.1F);
        REQUIRE(speedOf(world, *front) < 0.1F);

        // The parked car stands in the lane 1 m behind the back car. The
        // player's car comes from behind at `hit`, 0.3 m from it, with the
        // gas held down for 3 s.
        const Vec2 at = sub(world.carPosition(*back), scaled(forward, carLength + 1.0F));
        world.placeCar(pushed, at, heading);
        world.placeCar(mine, sub(at, scaled(forward, carLength + 0.3F)), heading,
                       scaled(forward, hit));
        const Vec2 waitedAt = world.carPosition(*back);
        const std::uint64_t contactsBefore = world.trafficContactSteps();
        bool touchedAiCar = false;
        bool reported = false;
        std::vector<std::string> allBroken;
        InputState gas;
        gas.drive.throttle = 1.0F;
        for (int i = 0; i < 3 * kSimHz; ++i) {
            const std::vector<std::string> broken = step(gas);
            reported = reported || reports(broken, crashOf(*back, *front));
            touchedAiCar =
                touchedAiCar || carsTouch(world, mine, *back) || carsTouch(world, mine, *front);
            for (const std::string& b : broken) {
                if (!reports(allBroken, b)) {
                    allBroken.push_back(b);
                }
            }
        }
        const float shoved = dot(sub(world.carPosition(*back), waitedAt), forward);
        MESSAGE("hit " << hit << " m/s: the back car moved " << shoved << " m, contacts "
                       << (world.trafficContactSteps() - contactsBefore)
                       << ", the player's car touched an AI car " << touchedAiCar);
        CAPTURE(allBroken);
        // The player's car never touched an AI car, but the back car hit the
        // front one.
        REQUIRE_FALSE(touchedAiCar);
        REQUIRE(world.trafficContactSteps() > contactsBefore);
        CHECK_FALSE(reported);
        CHECK(allBroken.empty());
    }
}

// --- A fast hit that is over before the step ends (#283) --------------------------

namespace {

// How a car stands just before such a hit: this far behind the other car, and
// this far to its left. At kFastHit, Box2D parts the two again in the same
// step, and it ends with about 21 mm between them. A straight hit parts them
// less: by about 10 mm at 23 m/s.
constexpr float kFastHit = 29.0F; // meters per second
constexpr float kFastHitGap = 0.011F;
constexpr float kFastHitLeft = 1.5F;

// Puts `car` just behind car `target`, facing the same way, at kFastHit. The
// next step is the hit.
void startFastHit(World& world, std::size_t car, std::size_t target) {
    const float heading = world.carHeading(target);
    const Vec2 forward = facingOf(heading);
    const Vec2 left{-forward.y, forward.x};
    const Vec2 behind =
        sub(world.carPosition(target), scaled(forward, (2.0F * kCarHalfSize.x) + kFastHitGap));
    world.placeCar(car, add(behind, scaled(left, kFastHitLeft)), heading,
                   scaled(forward, kFastHit));
}

// True if the step that just ran was such a hit: `target` got a hard push,
// but the two cars do not touch now.
bool wasFastHit(const World& world, std::size_t car, std::size_t target) {
    return speedOf(world, target) > 3.0F && !carsTouch(world, car, target);
}

} // namespace

TEST_CASE("a fast hit by the player's car excuses the AI car it shoves into the next one") {
    // The case of #283. In a run, the player's car hit a waiting AI car at
    // 23 m/s. The gap was 11 mm before that step and 17 mm after it, so the
    // boxes never touched at the end of a step. The AI car got no excuse, and
    // it was reported when it hit the car ahead.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    for (const std::size_t i : activeAiCars(world)) {
        world.deactivateCar(i);
    }
    // Two AI cars stand on the south street, going east, kStandstillGap
    // apart. A parked car stands as far ahead of the front one, so both wait.
    const float carLength = 2.0F * kCarHalfSize.x;
    const std::optional<std::size_t> back = world.startTrafficCar(0, kStripHalf, 1);
    const std::optional<std::size_t> front =
        world.startTrafficCar(0, kStripHalf + carLength + kStandstillGap, 2);
    REQUIRE(back);
    REQUIRE(front);
    const std::array<std::size_t, 2> ours{*back, *front};
    const float heading = world.carHeading(*front);
    world.placeCar(
        parkedCarBut(world, {mine}),
        add(world.carPosition(*front), scaled(facingOf(heading), carLength + kStandstillGap)),
        heading);
    for (int i = 0; i < kSimHz; ++i) {
        REQUIRE(stepOnly(world, ours).empty());
    }

    // The hit comes from the player's car, or from a parked car that nobody
    // pushed. That one excuses nothing.
    std::size_t hitter = mine;
    SUBCASE("the player's car hits it") {
    }
    SUBCASE("a car that the player never touched hits it") {
        hitter = parkedCarBut(world, {mine, parkedCarBut(world, {mine})});
    }
    const Vec2 home = world.carPosition(hitter);
    startFastHit(world, hitter, *back);
    REQUIRE(stepOnly(world, ours).empty());
    REQUIRE(wasFastHit(world, hitter, *back));
    // The car goes away at once. So it cannot touch the back car again.
    world.placeCar(hitter, home, 0.0F);

    const std::uint64_t contactsBefore = world.trafficContactSteps();
    bool reported = false;
    for (int i = 0; i < 2 * kSimHz; ++i) {
        reported = reported || reports(stepOnly(world, ours), crashOf(*back, *front));
    }
    REQUIRE(world.trafficContactSteps() > contactsBefore); // they did meet
    CHECK(reported == (hitter != mine));
}

TEST_CASE("AI cars that touch crash, unless a fast hit that the player started reaches them") {
    // Each hit here is over before its step ends (see startFastHit()). The
    // crash check must see it on every way that an excuse takes.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    const std::size_t parked = parkedCarBut(world, {mine});
    for (const std::size_t i : activeAiCars(world)) {
        world.deactivateCar(i);
    }
    // Off the street, 100 m from it: the player's car stands at `spot`, and
    // the parked car 20 m from it. An AI car stands on the street.
    const Vec2 spot = world.carPosition(mine);
    world.placeCar(parked, {spot.x, spot.y + 20.0F}, 0.0F);
    const std::optional<std::size_t> ai = world.startTrafficCar(0, kStripHalf - 20.0F, 1);
    REQUIRE(ai);
    // One step in which the player's car rolls into the back of `other` at
    // 1 m/s. Both boxes touch at its end.
    const auto rollInto = [&](std::size_t other) {
        const float heading = world.carHeading(other);
        const Vec2 ahead = facingOf(heading);
        world.placeCar(
            mine, sub(world.carPosition(other), scaled(ahead, (2.0F * kCarHalfSize.x) + 0.004F)),
            heading, ahead);
        stepOnly(world, std::array{*ai});
        REQUIRE(carsTouch(world, mine, other));
        world.placeCar(mine, spot, 0.0F);
    };
    std::size_t hitter = mine;
    bool excused = true;

    SUBCASE("the player's car hits the back one") {
    }
    SUBCASE("a parked car hits it, on its own") {
        hitter = parked;
        excused = false;
    }
    SUBCASE("a parked car that the player's car pushed hits it") {
        rollInto(parked);
        hitter = parked;
    }
    SUBCASE("a third AI car hits it, on its own") {
        hitter = *ai;
        excused = false;
    }
    SUBCASE("a third AI car that the player's car touched hits it, and passes its excuse on") {
        rollInto(*ai);
        hitter = *ai;
    }

    // Two AI cars stand nose to tail, 4 mm apart. The hit reaches them.
    const std::optional<std::size_t> back = world.startTrafficCar(0, kStripHalf, 2);
    const std::optional<std::size_t> front =
        world.startTrafficCar(0, kStripHalf + (2.0F * kCarHalfSize.x) + 0.004F, 3);
    REQUIRE(back);
    REQUIRE(front);
    startFastHit(world, hitter, *back);
    world.update(InputState{});
    REQUIRE(wasFastHit(world, hitter, *back));
    REQUIRE(carsTouch(world, *back, *front));
    const std::vector<std::string> broken = world.checkInvariants();
    CAPTURE(broken);
    CHECK(reports(broken, crashOf(*back, *front)) == !excused);
}

TEST_CASE("a fast hit marks the parked car that the player's car pushed") {
    // As in the #258 test above, but the player's car hits the parked car
    // fast, and the two part inside the step.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    const std::size_t parked = parkedCarBut(world, {mine});
    const Vec2 spot = world.carPosition(mine);
    const Vec2 middle{spot.x + 20.0F, spot.y};
    const Vec2 aside{spot.x, spot.y + 20.0F};
    world.placeCar(parked, middle, 0.0F);
    bool excused = false;
    SUBCASE("the player's car hits it") {
        startFastHit(world, mine, parked);
        world.update(InputState{});
        REQUIRE(wasFastHit(world, mine, parked));
        excused = true;
    }
    SUBCASE("the player's car passes 12 mm from its side") {
        // Box2D has a contact for two cars this close, but no push.
        world.placeCar(mine, {middle.x - 1.0F, middle.y + (2.0F * kCarHalfSize.y) + 0.012F}, 0.0F,
                       {kFastHit, 0.0F});
        world.update(InputState{});
        REQUIRE_FALSE(carsTouch(world, mine, parked));
    }
    world.placeCar(mine, spot, 0.0F);
    world.placeCar(parked, aside, 0.0F);

    // The parked car stands 2 mm behind two AI cars that touch.
    const std::vector<std::size_t> queue = touchingQueue(world, 2);
    const float heading = world.carHeading(queue[0]);
    world.placeCar(parked,
                   sub(world.carPosition(queue[0]),
                       scaled(facingOf(heading), (2.0F * kCarHalfSize.x) + 0.002F)),
                   heading);
    world.update(InputState{});
    REQUIRE(carsTouch(world, parked, queue[0]));
    const std::vector<std::string> broken = world.checkInvariants();
    CAPTURE(broken);
    CHECK(reports(broken, crashOf(queue[0], queue[1])) == !excused);
}

TEST_CASE("the player's car that passes close by an AI car excuses nothing") {
    // The boxes come 12 mm close, and Box2D has a contact for them, but
    // nothing pushed. A near miss moves no car, so the crash is the AI's own.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    const std::vector<std::size_t> queue = touchingQueue(world, 2);
    const float heading = world.carHeading(queue[0]);
    const Vec2 forward = facingOf(heading);
    const Vec2 left{-forward.y, forward.x};
    float speed = 5.0F;
    SUBCASE("slow") {
    }
    SUBCASE("fast") {
        speed = kFastHit;
    }
    world.placeCar(mine,
                   add(world.carPosition(queue[0]),
                       add(scaled(left, (2.0F * kCarHalfSize.y) + 0.012F), scaled(forward, -1.0F))),
                   heading, scaled(forward, speed));
    const std::vector<std::string> broken = stepOnly(world, queue);
    CAPTURE(broken);
    REQUIRE_FALSE(carsTouch(world, mine, queue[0]));
    CHECK(reports(broken, crashOf(queue[0], queue[1])));
}

// --- AI cars that the player's car leaves pressed together (#256) ------------------

TEST_CASE("the player's car shoves a waiting queue of AI cars together and leaves: no crash") {
    // The case behind #256. In a run, the player's car ran into the back of
    // a queue of three waiting AI cars at about 12 m/s. It shoved them
    // together, bumper to bumper, and left. They stood pressed together, and
    // no AI car drove into another. Their touches keep their excuse while
    // they stand (see kCrashExcuseSteps). Before #256 the excuse ran out
    // 3 s after the player's car let go, and the check reported a crash.
    // Since #261 a shoved AI car keeps its brake fully down once it is
    // closer than kStandstillGap to the car ahead. So the test hits harder
    // than the run did. At 16 m/s the middle car stops short of the front
    // one, and it takes 18 m/s to press all three together.
    World world(stripCity());
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    world.update(InputState{});
    const std::size_t mine = getInCarOffStreet(world);
    for (const std::size_t i : activeAiCars(world)) {
        world.deactivateCar(i);
    }
    // Three AI cars stand on the south street, going east, kStandstillGap
    // apart. A parked car stands in the lane kStandstillGap ahead of the
    // front one, so all three wait.
    const float carLength = 2.0F * kCarHalfSize.x;
    std::vector<std::size_t> queue; // from the back to the front
    for (std::uint32_t k = 0; k < 3; ++k) {
        const float station = kStripHalf + (static_cast<float>(k) * (carLength + kStandstillGap));
        const std::optional<std::size_t> car = world.startTrafficCar(0, station, k + 1);
        REQUIRE(car);
        queue.push_back(*car);
    }
    const float heading = world.carHeading(queue[0]);
    const Vec2 forward = facingOf(heading);
    const std::size_t wall = parkedCarBut(world, {mine});
    world.placeCar(wall,
                   add(world.carPosition(queue[2]), scaled(forward, carLength + kStandstillGap)),
                   world.carHeading(queue[2]));
    // One step. Only the queue drives. The pool may fill again in a step,
    // so every other AI car is turned off after it.
    const auto step = [&](const InputState& input) {
        world.update(input);
        for (const std::size_t i : activeAiCars(world)) {
            if (std::ranges::find(queue, i) == queue.end()) {
                world.deactivateCar(i);
            }
        }
        const std::vector<std::string> broken = world.checkInvariants();
        CAPTURE(broken);
        REQUIRE(broken.empty());
    };
    const auto pressed = [&] {
        return carsTouch(world, queue[0], queue[1]) && carsTouch(world, queue[1], queue[2]);
    };
    for (int i = 0; i < kSimHz; ++i) {
        step(InputState{});
    }
    for (const std::size_t car : queue) {
        REQUIRE(speedOf(world, car) < 0.1F);
    }

    // The player's car comes from behind at 20 m/s, 0.3 m from the back
    // car, with the gas held down for 2 s. Then the brake pedal stops it,
    // and backs it away for 1 s.
    const Vec2 waitedAt = world.carPosition(queue[0]);
    world.placeCar(mine, sub(waitedAt, scaled(forward, carLength + 0.3F)), heading,
                   scaled(forward, 20.0F));
    // The steps since the player's car last touched the back car.
    int sinceTouch = 0;
    const auto shove = [&](const InputState& input) {
        step(input);
        sinceTouch = carsTouch(world, mine, queue[0]) ? 0 : sinceTouch + 1;
    };
    InputState gas;
    gas.drive.throttle = 1.0F;
    for (int i = 0; i < 2 * kSimHz; ++i) {
        CAPTURE(i);
        shove(gas);
    }
    InputState brake;
    brake.drive.brake = 1.0F;
    for (int i = 0; i < kSimHz; ++i) {
        CAPTURE(i);
        shove(brake);
    }
    REQUIRE_FALSE(carsTouch(world, mine, queue[0]));
    const float shoved = dot(sub(world.carPosition(queue[0]), waitedAt), forward);
    MESSAGE("the player's car shoved the back car " << shoved << " m");
    REQUIRE(pressed());

    // They stand pressed together for 3 s more: no crash. The excuse of the
    // cars themselves runs out 3 s after the player's car last touched the
    // back one. That is in this time.
    for (int i = 0; i < kCrashExcuseSteps; ++i) {
        CAPTURE(i);
        shove(InputState{});
        REQUIRE(pressed());
    }
    REQUIRE(sinceTouch > kCrashExcuseSteps);

    // The parked car goes away. The queue drives on, and the cars come
    // apart: no crash.
    world.placeCar(wall, {0.0F, kStripDepth / 2.0F}, 0.0F);
    for (int i = 0; i < 3 * kSimHz; ++i) {
        CAPTURE(i);
        step(InputState{});
    }
    CHECK_FALSE(carsTouch(world, queue[0], queue[1]));
    CHECK_FALSE(carsTouch(world, queue[1], queue[2]));
    for (const std::size_t car : queue) {
        CHECK(speedOf(world, car) > 1.0F);
    }
}

// --- Detours (#236) ---------------------------------------------------------------

namespace {

// The result of driving the lone car past a still car (see passStill()).
struct Pass {
    bool passed = false;       // the lone car got past the still car
    float seconds = 0.0F;      // how long that took, from the start
    float longestStand = 0.0F; // the longest time it stood still in a row, seconds
    bool touched = false;      // it touched the still car
    bool detoured = false;     // it was on a detour at some point
};

// Steps until the lone car is past car `still` (its rear bumper 5 m past
// the still car's front), or `seconds` run out. `alsoKeep` is a second AI
// car that the test needs. Every broken rule fails the test.
Pass passStill(World& world, const LoneCar& lone, std::size_t still, float seconds,
               std::optional<std::size_t> alsoKeep = std::nullopt) {
    Pass result;
    int standing = 0;
    for (int step = 0; step < static_cast<int>(seconds * kSimHz); ++step) {
        stepLone(world, lone, alsoKeep);
        result.touched =
            result.touched || boxTouchesBox(carBox(world, lone.car), carBox(world, still));
        result.detoured = result.detoured || world.trafficOnDetour(lone.car);
        standing = speedOf(world, lone.car) < kCarStopSpeed ? standing + 1 : 0;
        result.longestStand = std::max(result.longestStand, static_cast<float>(standing) / kSimHz);
        if (alongLane(lone, world.carPosition(lone.car)) >
            alongLane(lone, world.carPosition(still)) + (4.0F * kCarHalfSize.x) + 5.0F) {
            result.passed = true;
            result.seconds = static_cast<float>(step + 1) / kSimHz;
            return result;
        }
    }
    return result;
}

// Drives the lone car on for `seconds` after a pass. It must end back on
// its lane, at its speed limit.
void driveOnAfterPass(World& world, const LoneCar& lone, float seconds) {
    for (int step = 0; step < static_cast<int>(seconds * kSimHz); ++step) {
        stepLone(world, lone);
    }
    CHECK_FALSE(world.trafficOnDetour(lone.car));
    CHECK(std::abs(rightOfLane(lone, world.carPosition(lone.car))) < 0.3F);
    CHECK(speedOf(world, lone.car) > 0.9F * kStripLimit);
}

} // namespace

TEST_CASE("an AI car drives around a car the player left in its lane, in view") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // The player drives a car into the lane, 40 m ahead, gets out, and
    // walks off. The camera stays over the AI car, so the left car is in
    // view all the time.
    const std::size_t left = spareParkedCar(world, lone);
    world.placeCar(left, onLane(lone, 40.0F), headingOf(lone.forward));
    sitPlayerIn(world, lone, left);
    pressE(world, lone);
    REQUIRE_FALSE(world.playerCar().has_value());
    world.placePlayer({0.0F, kStripDepth / 2.0F});

    const Pass pass = passStill(world, lone, left, 30.0F);
    MESSAGE("passed after " << pass.seconds << " s, longest stand " << pass.longestStand << " s");
    REQUIRE(pass.passed);
    CHECK(pass.detoured);
    CHECK_FALSE(pass.touched);
    CHECK(pass.longestStand < 5.0F);
    // The left car never moved.
    CHECK(distanceBetween(world.carPosition(left), onLane(lone, 40.0F)) < 0.01F);
    driveOnAfterPass(world, lone, 5.0F);
}

TEST_CASE("an AI car drives around a stranded AI car in its lane, in view") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // A second AI car on the same lane. The south street's lanes are edge
    // 0 (east) and edge 1 (west). Each lane starts near the street's far
    // end, so this station is about 40 m ahead of the lone car. The test
    // then puts the car exactly there.
    const bool east = lone.forward.x > 0.0F;
    const float station = (east ? lone.start.x : -lone.start.x) + kStripHalf + 40.0F;
    const std::optional<std::size_t> other = world.startTrafficCar(east ? 0 : 1, station, 7U);
    REQUIRE(other);
    // A crash turned it around in the lane. Its nose points back down the
    // lane, so its driver gives up for good: it is stranded, and it never
    // drives back onto its lane (kMaxRejoinDegrees).
    world.placeCar(*other, onLane(lone, 40.0F), headingOf(lone.forward) + kPi);
    stepLone(world, lone, *other);
    REQUIRE(world.trafficStranded(*other));

    const Pass pass = passStill(world, lone, *other, 30.0F, *other);
    MESSAGE("passed after " << pass.seconds << " s, longest stand " << pass.longestStand << " s");
    REQUIRE(pass.passed);
    CHECK(pass.detoured);
    CHECK_FALSE(pass.touched);
    CHECK(pass.longestStand < 5.0F);
    CHECK(world.trafficStranded(*other));
    CHECK(distanceBetween(world.carPosition(*other), onLane(lone, 40.0F)) < 0.01F);
    driveOnAfterPass(world, lone, 5.0F);
}

TEST_CASE("a stranded AI car in view drives back onto its lane") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    for (int step = 0; step < 2 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    // A knock moves the car 2.5 m to the left, into the other lane, and
    // turns its nose a little back toward its lane. Its driver gives up: it
    // is stranded. (A nose turned the other way would point at a car parked
    // at the far curb, about 5 cm from the car's side. Then the car must
    // wait: see the swing test below.)
    const Vec2 at = world.carPosition(lone.car);
    const Vec2 knocked = onLane(lone, alongLane(lone, at), -2.5F);
    world.placeCar(lone.car, knocked, headingOf(lone.forward) - 0.2F);
    stepLone(world, lone);
    REQUIRE(world.trafficStranded(lone.car));

    // Within 10 s it is back on its lane, and drives on.
    int stranded = 0; // steps
    bool detoured = false;
    for (int step = 0; step < 10 * kSimHz; ++step) {
        stepLone(world, lone);
        stranded += world.trafficStranded(lone.car) ? 1 : 0;
        detoured = detoured || world.trafficOnDetour(lone.car);
    }
    MESSAGE("stranded for " << static_cast<float>(stranded) / kSimHz << " s");
    CHECK(detoured);
    CHECK_FALSE(world.trafficStranded(lone.car));
    CHECK(stranded < 3 * kSimHz);
    CHECK_FALSE(world.trafficOnDetour(lone.car));
    CHECK(std::abs(rightOfLane(lone, world.carPosition(lone.car))) < 0.3F);
    CHECK(alongLane(lone, world.carPosition(lone.car)) > alongLane(lone, knocked) + 20.0F);
}

// --- Detour safety (#236 review) ---------------------------------------------------

namespace {

// A parked car moved into the lone car's lane, `along` meters ahead of its
// start and `right` meters to the right. No one drives it, so it stands
// still for good. `skip` is a car that is taken already.
std::size_t stillCarAt(World& world, const LoneCar& lone, float along, float right = 0.0F,
                       std::optional<std::size_t> skip = std::nullopt) {
    std::optional<std::size_t> spare;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsParked(i) && i != skip &&
            (!spare || distanceBetween(world.carPosition(i), lone.start) >
                           distanceBetween(world.carPosition(*spare), lone.start))) {
            spare = i;
        }
    }
    REQUIRE(spare);
    world.placeCar(*spare, onLane(lone, along, right), headingOf(lone.forward));
    return *spare;
}

// An AI car on the south street's other lane, `ahead` meters ahead of the
// lone car's start. It comes toward the lone car at `speed`. The south
// street's lanes are edge 0 (east) and edge 1 (west). Each starts at the
// street's far end, so a station is how far the car is from there.
std::size_t oncomingCar(World& world, const LoneCar& lone, float ahead, float speed) {
    const bool east = lone.forward.x > 0.0F;
    const float station = kStripHalf - (east ? lone.start.x : -lone.start.x) - ahead;
    const std::optional<std::size_t> car = world.startTrafficCar(east ? 1 : 0, station, 11U);
    REQUIRE(car);
    const Vec2 toward{-lone.forward.x * speed, -lone.forward.y * speed};
    world.placeCar(*car, world.carPosition(*car), world.carHeading(*car), toward);
    return *car;
}

// An AI car in the lone car's own lane, `ahead` meters ahead of its start,
// at rest.
std::size_t sameLaneCar(World& world, const LoneCar& lone, float ahead) {
    const bool east = lone.forward.x > 0.0F;
    const float station = (east ? lone.start.x : -lone.start.x) + kStripHalf + ahead;
    const std::optional<std::size_t> car = world.startTrafficCar(east ? 0 : 1, station, 13U);
    REQUIRE(car);
    return *car;
}

// True if two cars' boxes touch, or come within kTrafficTouchMargin, as the
// crash rule sees it. Two bodies in contact stay a few millimeters apart in
// Box2D, so a plain overlap test would miss a push.
bool touching(const World& world, std::size_t a, std::size_t b) {
    TurnedBox grown = carBox(world, a);
    grown.halfSize = {grown.halfSize.x + kTrafficTouchMargin,
                      grown.halfSize.y + kTrafficTouchMargin};
    return boxTouchesBox(grown, carBox(world, b));
}

// Moves the parked cars within `near` meters of the lone car's start onto
// the open ground inside the loop, out of the test's way.
void clearParkedCarsNear(World& world, const LoneCar& lone, float near) {
    float x = -300.0F;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsParked(i) && distanceBetween(world.carPosition(i), lone.start) < near) {
            world.placeCar(i, {x, kStripDepth / 4.0F}, 0.0F);
            x += 3.0F * kCarHalfSize.x;
        }
    }
}

} // namespace

TEST_CASE("a stranded AI car never swings its corner into a car next to it on its way back") {
    // The #236 review found this in a city run (--player-at -400,300, frame
    // 21885). Stranded AI car 3000 stood 2.34 m right of its lane, its nose
    // 38 degrees toward the lane. AI car 3013 stood 0.32 m from its front
    // left corner, outside the corridor of its way back. The car cannot
    // turn on the spot. It drove on along its nose while it turned, so that
    // corner swept into car 3013 and pushed it. Here is the same scene,
    // seen in a mirror: the stranded car stands left of its lane, in the
    // other lane.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    clearParkedCarsNear(world, lone, 25.0F);
    const float heading = headingOf(lone.forward) - (38.0F * kPi / 180.0F);
    const Vec2 at = onLane(lone, 0.0F, -2.34F);
    world.placeCar(lone.car, at, heading);
    // Car 3013, where it stood seen from car 3000: 3.12 m ahead, 1.70 m to
    // the side, turned 131 degrees from car 3000.
    const Vec2 nose{std::cos(heading), std::sin(heading)};
    const Vec2 right{nose.y, -nose.x};
    const Vec2 otherAt = add(at, add(scaled(nose, 3.122F), scaled(right, 1.704F)));
    const std::size_t other = sameLaneCar(world, lone, 30.0F);
    world.placeCar(other, otherAt, heading - 2.285F);
    stepLone(world, lone, other);
    REQUIRE(world.trafficStranded(lone.car));
    REQUIRE_FALSE(touching(world, lone.car, other));

    // The lone car may wait. It must never touch the other car.
    bool touched = false;
    for (int step = 0; step < 10 * kSimHz; ++step) {
        stepLone(world, lone, other);
        touched = touched || touching(world, lone.car, other);
    }
    CHECK_FALSE(touched);
    CHECK(distanceBetween(world.carPosition(other), otherAt) < 0.01F);
}

TEST_CASE("an AI car does not pull out to pass while an AI car comes the other way") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // A still car 4.9 m ahead of the lone car's front bumper: the lone car
    // stands, and looks for a way around after 2 s.
    const std::size_t still = stillCarAt(world, lone, (2.0F * kCarHalfSize.x) + 4.9F);
    // At that moment the oncoming car is about 50 m ahead. That is past the
    // corridor of the pass, but it will be there soon.
    const std::size_t oncoming = oncomingCar(world, lone, 70.0F, kStripLimit);
    float slowest = kStripLimit;
    bool touched = false;
    bool detouredEarly = false;
    bool met = false;
    for (int step = 0; step < 20 * kSimHz; ++step) {
        stepLone(world, lone, oncoming);
        const float oncomingAlong = alongLane(lone, world.carPosition(oncoming));
        const float loneAlong = alongLane(lone, world.carPosition(lone.car));
        // Until the two cars meet. (Later the oncoming car drives out of the
        // despawn ring, and comes back from rest far ahead.)
        met = met || oncomingAlong <= loneAlong;
        if (!met) {
            detouredEarly = detouredEarly || world.trafficOnDetour(lone.car);
            slowest = std::min(slowest, speedOf(world, oncoming));
        }
        touched =
            touched || touching(world, lone.car, oncoming) || touching(world, lone.car, still);
    }
    MESSAGE("the oncoming car's lowest speed: " << slowest);
    REQUIRE(met);
    CHECK_FALSE(detouredEarly);
    CHECK_FALSE(touched);
    CHECK(slowest > 0.9F * kStripLimit);
    // Once it is past, the lone car drives around the still car.
    CHECK(alongLane(lone, world.carPosition(lone.car)) >
          alongLane(lone, world.carPosition(still)) + (2.0F * kCarHalfSize.x));
}

TEST_CASE("an AI car that backs up to pass stops when someone steps in behind it") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    // A still car only 1.5 m ahead of the lone car's front bumper. The lone
    // car must back up before it can steer out.
    const std::size_t still = stillCarAt(world, lone, (2.0F * kCarHalfSize.x) + 1.5F);
    const Vec2 start = world.carPosition(lone.car);
    // It starts to back up after about 2 s.
    bool backing = false;
    for (int step = 0; step < 4 * kSimHz && !backing; ++step) {
        stepLone(world, lone);
        backing = alongLane(lone, world.carPosition(lone.car)) < alongLane(lone, start) - 0.3F;
    }
    REQUIRE(backing);
    // The player steps in 0.6 m behind its rear bumper and stands there.
    const float rear = alongLane(lone, world.carPosition(lone.car)) - kCarHalfSize.x;
    world.placePlayer(onLane(lone, rear - 0.6F - kPlayerRadius));
    float closest = std::numeric_limits<float>::max();
    for (int step = 0; step < 6 * kSimHz; ++step) {
        stepLone(world, lone);
        closest = std::min(closest, alongLane(lone, world.carPosition(lone.car)) - kCarHalfSize.x -
                                        alongLane(lone, world.playerPosition()) - kPlayerRadius);
        CHECK_FALSE(touching(world, lone.car, still));
    }
    MESSAGE("closest gap to the player: " << closest);
    CHECK(closest > 0.2F);
}

TEST_CASE("an AI car with a car close behind it does not back up into it") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t still = stillCarAt(world, lone, (2.0F * kCarHalfSize.x) + 1.5F);
    // A car 0.3 m behind the lone car's rear bumper.
    const std::size_t behind =
        stillCarAt(world, lone, -(2.0F * kCarHalfSize.x) - 0.3F, 0.0F, still);
    const float startAlong = alongLane(lone, world.carPosition(lone.car));
    for (int step = 0; step < 10 * kSimHz; ++step) {
        stepLone(world, lone);
        CHECK_FALSE(touching(world, lone.car, behind));
        CHECK_FALSE(touching(world, lone.car, still));
    }
    CHECK(alongLane(lone, world.carPosition(lone.car)) > startAlong - 0.2F);
}

TEST_CASE("an AI car never drives around an AI car that waits in front of it") {
    // The AI car in front waits for the player, who stands in the lane. It
    // will drive on once the player steps away, so it is not a still car.
    // The car behind waits in the queue like any other car.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t front = sameLaneCar(world, lone, 30.0F);
    const float frontAlong = alongLane(lone, world.carPosition(front));
    world.placePlayer(onLane(lone, frontAlong + kCarHalfSize.x + 4.0F));
    bool detoured = false;
    for (int step = 0; step < 20 * kSimHz; ++step) {
        stepLone(world, lone, front);
        detoured = detoured || world.trafficOnDetour(lone.car) || world.trafficOnDetour(front);
    }
    CHECK_FALSE(detoured);
    // It waits a normal gap behind the car in front.
    const float gap = alongLane(lone, world.carPosition(front)) -
                      alongLane(lone, world.carPosition(lone.car)) - (2.0F * kCarHalfSize.x);
    MESSAGE("gap to the car in front: " << gap);
    CHECK(gap < kDetourStandoff);
}

TEST_CASE("an AI car that comes the other way stops short of a car's way around a still car") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t still = stillCarAt(world, lone, (2.0F * kCarHalfSize.x) + 4.9F);
    // The lone car pulls out to pass the still car.
    for (int step = 0; step < 6 * kSimHz && !world.trafficOnDetour(lone.car); ++step) {
        stepLone(world, lone);
    }
    REQUIRE(world.trafficOnDetour(lone.car));
    // Then an AI car comes the other way, in the lane the lone car drives
    // in now. It must stop short of the lone car's whole way around the
    // still car, not only of the lone car. Else the two cars meet nose to
    // nose beside the still car, and neither can go on.
    const std::size_t oncoming = oncomingCar(world, lone, 45.0F, kStripLimit);
    const float stillAlong = alongLane(lone, world.carPosition(still));
    float nearest = std::numeric_limits<float>::max();
    bool touched = false;
    int onDetourSteps = 0;
    for (int step = 0; step < 15 * kSimHz; ++step) {
        stepLone(world, lone, oncoming);
        if (world.trafficOnDetour(lone.car)) {
            ++onDetourSteps;
            nearest = std::min(nearest, alongLane(lone, world.carPosition(oncoming)) - stillAlong);
        }
        touched =
            touched || touching(world, lone.car, oncoming) || touching(world, lone.car, still);
    }
    MESSAGE("while the lone car was on its way around, the oncoming car came within "
            << nearest << " m of the still car; the way took " << onDetourSteps << " steps");
    CHECK_FALSE(touched);
    CHECK_FALSE(world.trafficOnDetour(lone.car));
    CHECK(alongLane(lone, world.carPosition(lone.car)) > stillAlong + 20.0F);
    CHECK(nearest > 15.0F);
}

// --- A car that stands on its detour (#242) -----------------------------------------

namespace {

// The lone car on its way around a still car, with the player in front of
// it. The player stands 1.5 m ahead of its front bumper, in its way, so the
// car stops and waits.
struct HeldDetour {
    std::size_t still = 0;
    Vec2 heldAt; // where the car stood once it had stopped
};

HeldDetour holdOnDetour(World& world, const LoneCar& lone) {
    HeldDetour held{.still = stillCarAt(world, lone, (2.0F * kCarHalfSize.x) + 4.9F)};
    // It pulls out to the left. The test steps in once it is out by 1.5 m.
    for (int step = 0; step < 10 * kSimHz && rightOfLane(lone, world.carPosition(lone.car)) > -1.5F;
         ++step) {
        stepLone(world, lone);
    }
    const Vec2 at = world.carPosition(lone.car);
    REQUIRE(world.trafficOnDetour(lone.car));
    REQUIRE(rightOfLane(lone, at) <= -1.5F);
    world.placePlayer(onLane(lone, alongLane(lone, at) + kCarHalfSize.x + 1.5F, -2.5F));
    for (int step = 0; step < 2 * kSimHz; ++step) {
        stepLone(world, lone);
    }
    held.heldAt = world.carPosition(lone.car);
    REQUIRE(world.trafficOnDetour(lone.car));
    REQUIRE(speedOf(world, lone.car) < 0.01F);
    return held;
}

} // namespace

TEST_CASE("a car held on its detour goes back to its lane once its still car has left") {
    // Before #242, the car stood on its way around nothing for as long as
    // the player stood in front of it.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const HeldDetour held = holdOnDetour(world, lone);
    // The still car leaves. The player stays.
    world.placeCar(held.still, {0.0F, kStripDepth / 2.0F}, 0.0F);
    const Vec2 player = world.playerPosition();

    float farthestBack = 0.0F;
    bool touchedPlayer = false;
    std::optional<float> backAfter; // seconds until it is past the player, on its lane
    for (int step = 0; step < 25 * kSimHz && !backAfter; ++step) {
        stepLone(world, lone);
        const Vec2 at = world.carPosition(lone.car);
        farthestBack = std::max(farthestBack, alongLane(lone, held.heldAt) - alongLane(lone, at));
        touchedPlayer = touchedPlayer || circleTouchesBox(world.playerPosition(), kPlayerRadius,
                                                          carBox(world, lone.car));
        if (alongLane(lone, at) > alongLane(lone, player) + (2.0F * kCarHalfSize.x) &&
            std::abs(rightOfLane(lone, at)) < 0.3F) {
            backAfter = static_cast<float>(step + 1) / kSimHz;
        }
    }
    MESSAGE("it backed up " << farthestBack << " m");
    REQUIRE(backAfter);
    MESSAGE("back on its lane, past the player, after " << *backAfter << " s");
    CHECK_FALSE(touchedPlayer);
    CHECK(farthestBack > 3.0F);
    CHECK(farthestBack <= kMaxBackUp + 0.1F);
    CHECK_FALSE(world.trafficStranded(lone.car));
    CHECK(distanceBetween(world.playerPosition(), player) < 0.01F);
}

TEST_CASE("a car held on its detour gives it up, and passes once the way is free") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const HeldDetour held = holdOnDetour(world, lone);
    const Vec2 stillAt = world.carPosition(held.still);
    // The player stays in front of it for 30 s. The car stands on its detour
    // for 10 s. Then it backs up, and waits as a stranded car. So it holds
    // no way for itself, and other cars may drive around it.
    int onDetour = 0;
    int stranded = 0;
    for (int step = 0; step < 30 * kSimHz; ++step) {
        stepLone(world, lone);
        onDetour += world.trafficOnDetour(lone.car) ? 1 : 0;
        stranded += world.trafficStranded(lone.car) ? 1 : 0;
        CHECK_FALSE(touching(world, lone.car, held.still));
    }
    MESSAGE("on its detour for " << static_cast<float>(onDetour) / kSimHz << " s, stranded for "
                                 << static_cast<float>(stranded) / kSimHz << " s");
    CHECK(onDetour < 16 * kSimHz);
    CHECK(world.trafficStranded(lone.car));
    CHECK_FALSE(world.trafficOnDetour(lone.car));

    // The player walks away. Now the car finds a new way around.
    world.placePlayer({0.0F, kStripDepth / 2.0F});
    const Pass pass = passStill(world, lone, held.still, 20.0F);
    MESSAGE("passed after " << pass.seconds << " s");
    CHECK(pass.passed);
    CHECK_FALSE(pass.touched);
    CHECK(distanceBetween(world.carPosition(held.still), stillAt) < 0.01F);
    driveOnAfterPass(world, lone, 6.0F);
}

// --- A car off its line, stuck cars and knots (#238) ---

namespace {

constexpr float kDegree = kPi / 180.0F;

// How far the lone car's front corners stick out of its corridor, as the
// game's offLine() test sees it on the strip city's straight street.
float loneCornersOutside(const World& world, const LoneCar& lone) {
    const float turn = world.carHeading(lone.car) - headingOf(lone.forward);
    return cornersOutside(rightOfLane(lone, world.carPosition(lone.car)),
                          std::abs(std::remainder(turn, 2.0F * kPi)));
}

// A knot: the lone car stands `right` meters right of its line, its nose
// `turnDegrees` to the left, so its front left corner is in the other
// lane. An AI car stands in that lane 7.5 m ahead, facing it. The oncoming
// car waits for the corner in its corridor. The lone car waits for the
// oncoming car in its sweep. Gives the oncoming car.
std::size_t knotScene(World& world, const LoneCar& lone, float turnDegrees, float right = 0.0F) {
    clearParkedCarsNear(world, lone, 30.0F);
    world.placeCar(lone.car, onLane(lone, 0.0F, right),
                   headingOf(lone.forward) + (turnDegrees * kDegree));
    return oncomingCar(world, lone, 7.5F, 0.0F);
}

// Moves a parked car right behind car `car`, 0.3 m from its back bumper:
// the car has no room to back up. `skip` is a car that is taken already.
std::size_t blockBehind(World& world, const LoneCar& lone, std::size_t car,
                        std::optional<std::size_t> skip = std::nullopt) {
    std::optional<std::size_t> spare;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsParked(i) && i != skip &&
            (!spare || distanceBetween(world.carPosition(i), lone.start) >
                           distanceBetween(world.carPosition(*spare), lone.start))) {
            spare = i;
        }
    }
    REQUIRE(spare);
    const float heading = world.carHeading(car);
    const Vec2 back = scaled(facingOf(heading), -((2.0F * kCarHalfSize.x) + 0.3F));
    world.placeCar(*spare, add(world.carPosition(car), back), heading);
    return *spare;
}

// What happened in a knot scene, step by step.
struct KnotWatch {
    std::optional<std::size_t> firstYield; // the first car that gave way
    int yields = 0;                        // how many times a car began to give way
    bool touched = false;
    bool met = false; // the two cars have passed each other
    std::array<bool, 2> wasYielding{};

    void step(const World& world, const LoneCar& lone, std::size_t oncoming) {
        const std::array<std::size_t, 2> cars{lone.car, oncoming};
        for (std::size_t k = 0; k < cars.size(); ++k) {
            const bool now = world.trafficYielding(cars[k]);
            if (now && !wasYielding[k]) {
                ++yields;
                if (!firstYield) {
                    firstYield = cars[k];
                }
            }
            wasYielding[k] = now;
        }
        touched = touched || touching(world, lone.car, oncoming);
        met = met || alongLane(lone, world.carPosition(oncoming)) <
                         alongLane(lone, world.carPosition(lone.car)) - (2.0F * kCarHalfSize.x);
    }
};

} // namespace

TEST_CASE("an AI car off its line does not start into a car beside its way, then creeps back") {
    // In a city run (#238), an AI car stood off its lane, its nose turned
    // toward another car. That car was outside the corridor of its gap
    // keeping, so the car drove off and swung its corner into it.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    clearParkedCarsNear(world, lone, 30.0F);
    // 0.9 m left of its lane, its nose 20 degrees to the left: its front
    // left corner is in the other lane.
    world.placeCar(lone.car, onLane(lone, 0.0F, -0.9F),
                   headingOf(lone.forward) + (20.0F * kDegree));
    // The player sits in a car in the other lane, 5.5 m ahead: outside the
    // lone car's corridor, but where its corner swings as it drives off.
    // The player may drive on at any moment, so the car waits for them.
    const std::size_t parked = spareParkedCar(world, lone);
    world.placeCar(parked, onLane(lone, 5.5F, -kOtherLaneLeft), headingOf(lone.forward) + kPi);
    sitPlayerIn(world, lone, parked);
    REQUIRE(loneCornersOutside(world, lone) > kStartSweepOutside);
    const Vec2 start = world.carPosition(lone.car);
    for (int step = 0; step < 3 * kSimHz; ++step) {
        stepLone(world, lone);
        REQUIRE_FALSE(touching(world, lone.car, parked));
    }
    CHECK(distanceBetween(world.carPosition(lone.car), start) < 0.3F);

    // The player's car leaves. The lone car creeps back to its line: no
    // faster than kDetourSpeed until it is there.
    world.placeCar(parked, {-300.0F, kStripDepth / 4.0F}, 0.0F);
    float fastestOff = 0.0F;
    for (int step = 0; step < 8 * kSimHz && alongLane(lone, world.carPosition(lone.car)) < 15.0F;
         ++step) {
        const bool off = loneCornersOutside(world, lone) > kStartSweepOutside;
        stepLone(world, lone);
        if (off) {
            fastestOff = std::max(fastestOff, speedOf(world, lone.car));
        }
    }
    MESSAGE("fastest speed off its line: " << fastestOff);
    CHECK(fastestOff > 0.5F * kDetourSpeed);
    CHECK(fastestOff < kDetourSpeed + 0.3F);
    CHECK(alongLane(lone, world.carPosition(lone.car)) > 15.0F);
    CHECK(std::abs(rightOfLane(lone, world.carPosition(lone.car))) < 0.3F);
}

TEST_CASE("an AI car off its line next to a car no one drives does not wait for it") {
    // The lone car stands 0.5 m left of its line. A car that no one drives
    // stands in the other lane, 8 cm from the side of the lone car's front.
    // The car turns right, back to its line, and its side swings about 5 cm
    // toward that car. So the start sweep comes closer than kDetourSweepGap
    // to it. But that car never moves away, so the lone car must not wait
    // for it for good.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    clearParkedCarsNear(world, lone, 30.0F);
    world.placeCar(lone.car, onLane(lone, 0.0F, -0.5F), headingOf(lone.forward));
    const std::size_t still =
        stillCarAt(world, lone, 2.5F, -0.5F - (2.0F * kCarHalfSize.y) - 0.08F);
    REQUIRE(loneCornersOutside(world, lone) > kStartSweepOutside);
    for (int step = 0; step < 4 * kSimHz && alongLane(lone, world.carPosition(lone.car)) < 10.0F;
         ++step) {
        stepLone(world, lone);
        REQUIRE_FALSE(touching(world, lone.car, still));
    }
    CHECK(alongLane(lone, world.carPosition(lone.car)) > 10.0F);
}

TEST_CASE("two AI cars that wait for each other untie the knot: the lower index gives way") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = knotScene(world, lone, 25.0F);
    KnotWatch watch;
    for (int step = 0; step < 15 * kSimHz && !watch.met; ++step) {
        stepLone(world, lone, oncoming);
        watch.step(world, lone, oncoming);
    }
    CHECK_FALSE(watch.touched);
    CHECK(watch.met);
    REQUIRE(watch.firstYield);
    CHECK(*watch.firstYield == std::min(lone.car, oncoming));
    // It backs up far enough the first time. The other car looks farther
    // ahead as it drives, and would find the car in its way again.
    CHECK(watch.yields == 1);
}

TEST_CASE("in a knot where the lower index has no room behind it, the other car gives way") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = knotScene(world, lone, 25.0F);
    const std::size_t lower = std::min(lone.car, oncoming);
    const std::size_t higher = std::max(lone.car, oncoming);
    const std::size_t blocker = blockBehind(world, lone, lower);
    KnotWatch watch;
    for (int step = 0; step < 15 * kSimHz && !watch.met; ++step) {
        stepLone(world, lone, oncoming);
        watch.step(world, lone, oncoming);
        REQUIRE_FALSE(touching(world, lower, blocker));
    }
    CHECK_FALSE(watch.touched);
    CHECK(watch.met);
    REQUIRE(watch.firstYield);
    CHECK(*watch.firstYield == higher);
}

TEST_CASE("a car that gives way backs up out of the other car's sweep for kYieldPassed more") {
    // The lone car stands 1.2 m left of its line, its nose 35 degrees to
    // the left. Its way back to its line runs through the other lane for
    // many meters. The oncoming car cannot back up out of all of it, so the
    // lone car gives way instead. An oncoming car that backed up out of
    // only the first kDetourStartSweep meters was in the lone car's way
    // again as it drove, and the two still stood after 15 s.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = knotScene(world, lone, 35.0F, -1.2F);
    KnotWatch watch;
    for (int step = 0; step < 10 * kSimHz && !watch.met; ++step) {
        stepLone(world, lone, oncoming);
        watch.step(world, lone, oncoming);
    }
    CHECK_FALSE(watch.touched);
    CHECK(watch.met);
    CHECK(watch.yields == 1);
}

TEST_CASE("a car that gives way in a knot stops when someone steps in behind it") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = knotScene(world, lone, 25.0F);
    // Wait until a car has backed up 0.3 m.
    std::optional<std::size_t> yielder;
    Vec2 from;
    for (int step = 0; step < 4 * kSimHz; ++step) {
        stepLone(world, lone, oncoming);
        for (const std::size_t car : {lone.car, oncoming}) {
            if (!yielder && world.trafficYielding(car)) {
                yielder = car;
                from = world.carPosition(car);
            }
        }
        if (yielder && distanceBetween(world.carPosition(*yielder), from) > 0.3F) {
            break;
        }
    }
    REQUIRE(yielder);
    REQUIRE(world.trafficYielding(*yielder));
    // The player steps in 0.6 m behind its back bumper, and stands there.
    const Vec2 back = facingOf(world.carHeading(*yielder) + kPi);
    const auto gapToPlayer = [&] {
        const Vec2 rear = add(world.carPosition(*yielder), scaled(back, kCarHalfSize.x));
        return dot(sub(world.playerPosition(), rear), back) - kPlayerRadius;
    };
    world.placePlayer(
        add(world.carPosition(*yielder), scaled(back, kCarHalfSize.x + 0.6F + kPlayerRadius)));
    float closest = gapToPlayer();
    for (int step = 0; step < 2 * kSimHz; ++step) {
        stepLone(world, lone, oncoming);
        closest = std::min(closest, gapToPlayer());
    }
    MESSAGE("closest gap to the player: " << closest);
    CHECK(closest > 0.2F);
}

TEST_CASE("a car does not give way by backing out of its lane") {
    // The lone car's nose turns 55 degrees into the other lane. To get its
    // corner out of the oncoming car's way, it would have to back up more
    // than kYieldLaneError off its lane. The oncoming car has no room
    // behind it. So neither car gives way, and the lone car stays near its
    // lane.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = knotScene(world, lone, 55.0F);
    blockBehind(world, lone, oncoming);
    float farthest = 0.0F;
    bool yielded = false;
    for (int step = 0; step < 4 * kSimHz; ++step) {
        stepLone(world, lone, oncoming);
        farthest = std::max(farthest, std::abs(rightOfLane(lone, world.carPosition(lone.car))));
        yielded = yielded || world.trafficYielding(lone.car) || world.trafficYielding(oncoming);
    }
    MESSAGE("farthest off its lane: " << farthest);
    CHECK_FALSE(yielded);
    CHECK(farthest < kYieldLaneError);
}

TEST_CASE("a car that gives way drives on after kYieldMaxSteps if the other car never goes") {
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    const std::size_t oncoming = knotScene(world, lone, 25.0F);
    std::optional<std::size_t> yielder;
    for (int step = 0; step < 4 * kSimHz && !yielder; ++step) {
        stepLone(world, lone, oncoming);
        for (const std::size_t car : {lone.car, oncoming}) {
            if (world.trafficYielding(car)) {
                yielder = car;
            }
        }
    }
    REQUIRE(yielder);
    // The player steps in front of the other car, so it never drives on.
    const std::size_t other = *yielder == lone.car ? oncoming : lone.car;
    const float heading = world.carHeading(other);
    world.placePlayer(add(world.carPosition(other),
                          scaled(facingOf(heading), kCarHalfSize.x + 1.0F + kPlayerRadius)));
    int steps = 1;
    while (world.trafficYielding(*yielder) && steps < kYieldMaxSteps + kSimHz) {
        stepLone(world, lone, oncoming);
        ++steps;
    }
    CHECK(steps <= kYieldMaxSteps);
    CHECK(steps > kYieldMaxSteps - kSimHz);
}

TEST_CASE("an AI car drives around an AI car that is stuck behind a still car") {
    // A push left an AI car 0.1 m behind a still car. It cannot drive around
    // it: it would have to back up farther than kMaxBackUp. The lone car
    // comes up behind it. It must not wait for the stuck car for good. Nor
    // is the pair a knot: backing up cannot help a car behind.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    clearParkedCarsNear(world, lone, 45.0F);
    const float stillAlong = 22.0F;
    const std::size_t still = stillCarAt(world, lone, stillAlong);
    const std::size_t stuck = sameLaneCar(world, lone, stillAlong - (2.0F * kCarHalfSize.x) - 0.1F);
    // Past the still car: the lone car's back is ahead of its front.
    const float past = stillAlong + (2.0F * kCarHalfSize.x) + 0.5F;
    bool touched = false;
    bool knot = false;
    for (int step = 0; step < 20 * kSimHz && alongLane(lone, world.carPosition(lone.car)) < past;
         ++step) {
        stepLone(world, lone, stuck);
        touched = touched || touching(world, lone.car, stuck) || touching(world, lone.car, still);
        knot = knot || world.trafficInKnot(lone.car);
    }
    CHECK_FALSE(touched);
    CHECK_FALSE(knot);
    CHECK(alongLane(lone, world.carPosition(lone.car)) >= past);
}

TEST_CASE("an AI car drives around a still car while a stuck AI car waits the other way") {
    // In a city run (#238), a car the player left stood across both lanes.
    // An AI car waited behind it on each side, and each waited for the
    // other to come through first, for minutes. Here the stuck AI car waits
    // in the other lane, 0.1 m behind a still car of its own. Its way ahead
    // runs along the lone car's way around its still car.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    clearParkedCarsNear(world, lone, 45.0F);
    const float stillAlong = (2.0F * kCarHalfSize.x) + 4.9F;
    const std::size_t still = stillCarAt(world, lone, stillAlong);
    const float otherStillAlong = 26.0F;
    const std::size_t otherStill = stillCarAt(world, lone, otherStillAlong, -kOtherLaneLeft, still);
    const std::size_t stuck =
        oncomingCar(world, lone, otherStillAlong + (2.0F * kCarHalfSize.x) + 0.1F, 0.0F);
    bool touched = false;
    for (int step = 0; step < 15 * kSimHz &&
                       alongLane(lone, world.carPosition(lone.car)) < otherStillAlong + 10.0F;
         ++step) {
        stepLone(world, lone, stuck);
        touched = touched || touching(world, lone.car, still) ||
                  touching(world, lone.car, otherStill) || touching(world, lone.car, stuck);
    }
    CHECK_FALSE(touched);
    CHECK(alongLane(lone, world.carPosition(lone.car)) > otherStillAlong + 10.0F);
}

TEST_CASE("a stuck AI car whose corner blocks a lane backs up to let a car through") {
    // The stuck AI car stands in the other lane, 0.1 m behind a still car,
    // its nose turned 15 degrees toward the lone car's lane. Its front
    // corner sticks into that lane. The lone car cannot drive around it:
    // the still car is in the way on the left, and a car parked at the curb
    // on the right. So the stuck car gives way.
    World world(stripCity());
    const LoneCar lone = startLoneCar(world);
    clearParkedCarsNear(world, lone, 45.0F);
    const float otherStillAlong = 20.0F;
    const std::size_t otherStill = stillCarAt(world, lone, otherStillAlong, -kOtherLaneLeft);
    const float turn = 15.0F * kDegree;
    // The stuck car's front right corner then stands 0.1 m from the still
    // car's back.
    const float stuckAlong = otherStillAlong + kCarHalfSize.x + 0.1F +
                             (kCarHalfSize.x * std::cos(turn)) + (kCarHalfSize.y * std::sin(turn));
    const std::size_t stuck = oncomingCar(world, lone, stuckAlong, 0.0F);
    world.placeCar(stuck, world.carPosition(stuck), world.carHeading(stuck) + turn);
    const std::size_t parked = stillCarAt(world, lone, otherStillAlong, kParkedRight, otherStill);
    // Past the stuck car: the lone car's back is ahead of its front.
    const float past = stuckAlong + (2.0F * kCarHalfSize.x) + 0.5F;
    bool touched = false;
    bool yielded = false;
    for (int step = 0; step < 20 * kSimHz && alongLane(lone, world.carPosition(lone.car)) < past;
         ++step) {
        stepLone(world, lone, stuck);
        touched = touched || touching(world, lone.car, stuck) ||
                  touching(world, lone.car, otherStill) || touching(world, lone.car, parked);
        yielded = yielded || world.trafficYielding(stuck);
    }
    CHECK_FALSE(touched);
    CHECK(yielded);
    CHECK(alongLane(lone, world.carPosition(lone.car)) >= past);
}
