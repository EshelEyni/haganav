#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/headless.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/routes.hpp"
#include "core/traffic/traffic.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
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
    CHECK_FALSE(world.carIsTraffic(*stolen));
}
