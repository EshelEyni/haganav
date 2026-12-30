#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/cash_spot.hpp"
#include "core/combat/fallen.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/spawn.hpp"
#include "core/spawn_ring.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

// The test city: a grid of streets every kBlock meters, kLines each way,
// with one building in each block.
// - The east-west street at y = 0 is a 12 m primary road. It is wide enough
//   for parked cars on both sides.
// - Every other street is a 6 m residential road. It has sidewalks, but it
//   is too narrow for parked cars.
// - The block from (100, 100) to (200, 200) has no building. Its middle is
//   more than kReturnReach from every sidewalk.
constexpr float kBlock = 100.0F;
constexpr int kLines = 9;
constexpr float kGridHalf = kBlock * (kLines - 1) / 2.0F;
// Each building starts this far from the center lines of its streets, so
// it stays clear of the sidewalks.
constexpr float kSetback = 12.0F;
constexpr Vec2 kEmptyBlock{100.0F, 100.0F}; // its south-west corner

float lineAt(int k) {
    return -kGridHalf + (static_cast<float>(k) * kBlock);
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
    // Roads 0 to 8 run east-west. Roads 9 to 17 run north-south. Every
    // junction is a point of both its roads.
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
            if (lineAt(i) == kEmptyBlock.x && lineAt(j) == kEmptyBlock.y) {
                continue;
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

// The grid city's walk network, built the way the World builds it.
WalkNetwork gridNetwork(const CityMap& map) {
    return buildWalkNetwork(map, makeCollisionMap(map));
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// How far `p` is from the walk network, or a big number if it is more than
// 50 m away.
float offNetwork(const WalkNetwork& network, Vec2 p) {
    const std::optional<NetworkPoint> point = network.nearest(p, 50.0F);
    return point ? point->distance : 1.0e9F;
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

// The index of every active pedestrian.
std::vector<std::size_t> activePeople(const World& world) {
    std::vector<std::size_t> active;
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        if (world.pedestrianActive(i)) {
            active.push_back(i);
        }
    }
    return active;
}

// Turns every AI car off. Some tests need streets with no AI traffic, so
// they know which car comes when. The traffic sees a car that was turned
// off as gone, and a new one appears far away in the next step. Each test
// turns them off again after every step.
void clearTraffic(World& world) {
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsTraffic(i) && world.carActive(i)) {
            world.deactivateCar(i);
        }
    }
}

// One step with no AI traffic. Returns the broken rules, or an empty list.
std::vector<std::string> stepQuiet(World& world, const InputState& input) {
    world.update(input);
    clearTraffic(world);
    return world.checkInvariants();
}

// The player gets into the parked car closest to x = 0. It stands on the
// primary road at y = 0. Returns the car's index.
std::size_t getInParkedCar(World& world) {
    std::optional<std::size_t> car;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        const bool closer =
            !car || std::abs(world.carPosition(i).x) < std::abs(world.carPosition(*car).x);
        if (!world.carIsTraffic(i) && closer) {
            car = i;
        }
    }
    REQUIRE(car);
    const Vec2 parked = world.carPosition(*car);
    REQUIRE(std::abs(parked.y) < 6.0F);
    REQUIRE(std::abs(parked.x) < 60.0F);
    world.placePlayer({parked.x, parked.y - (std::copysign(2.0F, parked.y))});
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar() == car);
    return *car;
}

// How fast car `i` moved in the last step, in meters per second.
float carSpeed(const World& world, std::size_t i) {
    return distanceBetween(world.previousCarPosition(i), world.carPosition(i)) / kStep;
}

// The pedals that keep the player's car near `speed`: the gas below it,
// nothing above it. The car then rolls slower again by itself.
InputState holdSpeed(const World& world, float speed) {
    InputState input;
    if (world.playerCar() && carSpeed(world, *world.playerCar()) < speed) {
        input.drive.throttle = 1.0F;
    }
    return input;
}

// Both pedals: the car stops and stays put.
InputState brakes() {
    InputState input;
    input.drive = DriveInput{.throttle = 1.0F, .brake = 1.0F};
    return input;
}

// Puts car `i` at `at`, facing `way` (a unit vector), and moving that way at
// `speed`.
void aimCar(World& world, std::size_t i, Vec2 at, Vec2 way, float speed) {
    world.placeCar(i, at, std::atan2(way.y, way.x), {way.x * speed, way.y * speed});
}

// How far the person at `at` is from the box of car `i`.
float gapToCar(const World& world, std::size_t i, Vec2 at) {
    return distanceToBox(at, {world.carPosition(i), kCarHalfSize, world.carHeading(i)});
}

// A person who walks along a straight sidewalk, well away from the
// junctions.
std::optional<std::size_t> midBlockWalker(const World& world) {
    const auto midBlock = [](float v) {
        const float fromStreet = std::abs(std::remainder(v, kBlock));
        return fromStreet > 20.0F && fromStreet < 40.0F;
    };
    for (const std::size_t i : activePeople(world)) {
        const Vec2 at = world.pedestrianPosition(i);
        if (world.pedestrianState(i) == WalkerState::Walk && (midBlock(at.x) || midBlock(at.y))) {
            return i;
        }
    }
    return std::nullopt;
}

// The crossing link with an end within 0.6 m of `p`: the spot where a
// person waits to cross is kKeepRight from the end of the link.
std::optional<std::size_t> crossingNear(const WalkNetwork& network, Vec2 p) {
    const auto links = network.links();
    for (std::size_t i = 0; i < links.size(); ++i) {
        const WalkLink& link = links[i];
        if (link.kind == WalkLinkKind::Crossing &&
            (distanceBetween(link.points.front(), p) < 0.6F ||
             distanceBetween(link.points.back(), p) < 0.6F)) {
            return i;
        }
    }
    return std::nullopt;
}

// Person `person` was just knocked down by the player's car. The car
// brakes. Checks that the person lies down for kDownSeconds, lies still
// once the car has stopped, gets up, and walks on along the network, with
// clean invariants all the while.
void checkFallAndGetUp(World& world, const WalkNetwork& network, std::size_t person) {
    REQUIRE(world.pedestrianState(person) == WalkerState::Down);
    int downSteps = 1; // this step
    std::optional<Vec2> settled;
    while (world.pedestrianState(person) == WalkerState::Down && downSteps < 10 * kSimHz) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        ++downSteps;
        // The car stops within about a second. From 1.5 s on, the person
        // lies still.
        if (downSteps == 3 * kSimHz / 2) {
            settled = world.pedestrianPosition(person);
        }
        if (settled) {
            CHECK(distanceBetween(*settled, world.pedestrianPosition(person)) < 0.05F);
        }
    }
    // The step that ends Down counts too, so allow one step either way.
    CHECK(std::abs(downSteps - static_cast<int>(kDownSeconds * kSimHz)) <= 2);
    CHECK(world.pedestrianState(person) == WalkerState::GetUp);
    // They get up unhurt, walk back to the network, and on along it.
    for (int step = 0; step < 8 * kSimHz && world.pedestrianState(person) != WalkerState::Walk;
         ++step) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        REQUIRE(world.pedestrianState(person) != WalkerState::Down);
    }
    CHECK(world.pedestrianState(person) == WalkerState::Walk);
    REQUIRE(stepQuiet(world, brakes()).empty());
    CHECK(offNetwork(network, world.pedestrianPosition(person)) <= kKeepRight + 0.05F);
    CHECK(world.pedestrianDown(person) == 0.0F);
}

// Sends every active person except `keep` far away, to the corner of the
// city farthest from the camera. On the next step they are past the
// despawn ring, so they leave. New people then appear in the spawn ring,
// at least 55 m from the camera. So the street near `keep` is empty for a
// few seconds, and a test car hits nobody else.
void sendOthersAway(World& world, std::size_t keep) {
    const Vec2 camera = world.cameraFocus();
    const Vec2 far{camera.x > 0.0F ? world.areaMin().x + 5.0F : world.areaMax().x - 5.0F,
                   camera.y > 0.0F ? world.areaMin().y + 5.0F : world.areaMax().y - 5.0F};
    for (const std::size_t i : activePeople(world)) {
        if (i != keep) {
            world.placePedestrian(i, far);
        }
    }
}

// The way person `i` faces, as a unit vector.
Vec2 facingOf(const World& world, std::size_t i) {
    return {std::cos(world.pedestrianFacing(i)), std::sin(world.pedestrianFacing(i))};
}

// One step of a Pedestrians pool on its own, with nothing else in the way.
void stepAlone(Pedestrians& people, PhysicsWorld& physics, Vec2 center) {
    people.beforeStep(
        physics, SpawnView{center, kCameraStartDistance},
        [](Vec2 /*center*/, float /*radius*/) { return false; },
        [](std::span<const Vec2> /*centers*/, std::span<Vec2> /*velocities*/) {},
        Pedestrians::Lookout{}, kStep);
    physics.step(kStep);
    people.afterStep(physics, {}, kStep);
}

} // namespace

TEST_CASE("the pool starts with every body turned off") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    const Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    CHECK(people.count() == kMaxPedestrians);
    CHECK(people.activeCount() == 0);
    CHECK(people.hasSidewalks());
    CHECK(physics.bodyCount() == static_cast<int>(kMaxPedestrians));
    CHECK(physics.shapeCount() == static_cast<int>(kMaxPedestrians));
    for (std::size_t i = 0; i < people.count(); ++i) {
        CHECK_FALSE(people.active(i));
        CHECK_FALSE(people.bodyProblem(physics, i).has_value());
    }
}

TEST_CASE("a network with no sidewalks has no spots for anyone") {
    PhysicsWorld physics;
    Pedestrians people(physics, WalkNetwork{}, {0.0F, 0.0F});
    CHECK_FALSE(people.hasSidewalks());
    stepAlone(people, physics, {0.0F, 0.0F});
    CHECK(people.activeCount() == 0);
}

TEST_CASE("after the first step the pedestrians stand on sidewalks, clear of solids, in the ring") {
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    REQUIRE(world.pedestrianCount() == kMaxPedestrians);
    CHECK(world.activePedestrianCount() == 0); // nobody before the first step
    const Vec2 center = world.cameraFocus();
    world.update(InputState{});
    // The first step fills the whole pool at once.
    CHECK(world.activePedestrianCount() == kMaxPedestrians);
    const SpawnRing ring = pedestrianRing(world.cameraDistance());
    for (const std::size_t i : activePeople(world)) {
        CAPTURE(i);
        const Vec2 at = world.pedestrianPosition(i);
        // kKeepRight off the line, plus a little for the first step.
        CHECK(offNetwork(network, at) <= kKeepRight + 0.05F);
        CHECK_FALSE(world.touchesSolid(at, kPedestrianRadius));
        CHECK_FALSE(world.touchesCar(at, kPedestrianRadius));
        // Between kFirstFillInner and the outer edge, give or take the
        // place beside the line and one step.
        const float distance = distanceBetween(at, center);
        CHECK(distance >= kFirstFillInner - 0.5F);
        CHECK(distance <= ring.outer + 0.5F);
        CHECK(world.pedestrianState(i) == WalkerState::Walk);
        CHECK(world.pedestrianDown(i) == 0.0F);
    }
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("pedestrians walk the sidewalks for 20 s with clean invariants") {
    World world(gridCity());
    // The last half second runs one step at a time. It notes everyone who
    // touches another person then (see below).
    constexpr int kBumpSteps = kSimHz / 2;
    CHECK(runChecked(world, InputState{}, (20 * kSimHz) - kBumpSteps).empty());
    std::vector<bool> bumped(world.pedestrianCount(), false);
    for (int step = 0; step < kBumpSteps; ++step) {
        CHECK(runChecked(world, InputState{}, 1).empty());
        const std::vector<std::size_t> active = activePeople(world);
        for (const std::size_t a : active) {
            for (const std::size_t b : active) {
                const float apart =
                    distanceBetween(world.pedestrianPosition(a), world.pedestrianPosition(b));
                if (a != b && apart < (2.0F * kPedestrianRadius) + 0.01F) {
                    bumped[a] = true;
                }
            }
        }
    }
    CHECK(world.activePedestrianCount() == kMaxPedestrians);
    for (const std::size_t i : activePeople(world)) {
        CAPTURE(i);
        const WalkerState state = world.pedestrianState(i);
        const float moved =
            distanceBetween(world.previousPedestrianPosition(i), world.pedestrianPosition(i));
        // The AI cars drive these streets too. A person who waits at a
        // crossing for them stands still. One who steps out of a car's way
        // runs.
        if (state == WalkerState::WaitToCross) {
            CHECK(moved < 0.01F * kStep);
            continue;
        }
        CHECK(moved <= (kPedestrianRunSpeed + kPedestrianSpeedTolerance) * kStep);
        if (state == WalkerState::Dodge) {
            continue;
        }
        // Everyone else is on the move: their legs swing, and they moved one
        // step's worth of walking (1.3 to 1.9 m/s, a little more on bends).
        CHECK(world.pedestrianWalk(i).stride > 0.0F);
        CHECK(moved < kPedestrianRunSpeed * kStep);
        // But two people on one sidewalk can bump. A faster walker pushes a
        // slower one ahead of their place. That one then stands for up to
        // about 0.4 s, until the place catches up (followPlace() in
        // walker.cpp). So the lowest speed only holds for a person who
        // touched nobody in the last half second.
        if (!bumped[i]) {
            CHECK(moved > 1.0F * kStep);
        }
    }
}

TEST_CASE("two worlds with the same inputs move their pedestrians the same way") {
    const CityMap map = gridCity();
    World a(map);
    World b(map);
    for (int i = 0; i < 5 * kSimHz; ++i) {
        a.update(InputState{});
        b.update(InputState{});
    }
    REQUIRE(a.activePedestrianCount() == b.activePedestrianCount());
    for (std::size_t i = 0; i < a.pedestrianCount(); ++i) {
        CAPTURE(i);
        // Exact float equality on purpose: the same inputs give the same bits.
        CHECK(a.pedestrianActive(i) == b.pedestrianActive(i));
        CHECK(a.pedestrianPosition(i).x == b.pedestrianPosition(i).x);
        CHECK(a.pedestrianPosition(i).y == b.pedestrianPosition(i).y);
        CHECK(a.pedestrianLook(i) == b.pedestrianLook(i));
    }
}

TEST_CASE("the player moves 300 m away: the far pedestrians go, and new ones appear there") {
    World world(gridCity());
    world.update(InputState{});
    REQUIRE(world.activePedestrianCount() == kMaxPedestrians);

    // On the center line of the north-south street at x = 300, in the
    // middle of a block. No car parks on that narrow street.
    const Vec2 there{300.0F, 50.0F};
    world.placePlayer(there);
    world.update(InputState{});
    // Everyone from the old spot is gone, and at most two people appeared.
    CHECK(world.activePedestrianCount() <= kMaxSpawnsPerStep);
    const SpawnRing ring = pedestrianRing(world.cameraDistance());
    std::size_t before = world.activePedestrianCount();
    for (int step = 0; step < 10 * kSimHz; ++step) {
        world.update(InputState{});
        const std::size_t now = world.activePedestrianCount();
        REQUIRE(now <= kMaxPedestrians);
        REQUIRE(now <= before + kMaxSpawnsPerStep);
        before = now;
        REQUIRE(world.checkInvariants().empty());
    }
    // The pool filled up again, and everyone is around the new spot, out
    // of the view when they appeared.
    CHECK(world.activePedestrianCount() == kMaxPedestrians);
    for (const std::size_t i : activePeople(world)) {
        CHECK(distanceBetween(world.pedestrianPosition(i), there) <= ring.despawn);
    }
}

TEST_CASE("after the first step at most two people appear in a step, out of view") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    stepAlone(people, physics, {0.0F, 0.0F});
    REQUIRE(people.activeCount() == kMaxPedestrians);
    // 300 m away: everyone leaves, and the refill is spread over steps.
    const Vec2 there{300.0F, 0.0F};
    const SpawnRing ring = pedestrianRing(kCameraStartDistance);
    stepAlone(people, physics, there);
    CHECK(people.activeCount() == kMaxSpawnsPerStep);
    for (std::size_t i = 0; i < people.count(); ++i) {
        if (people.active(i)) {
            // On the place beside the line, and one step further on.
            const float distance = distanceBetween(people.position(i), there);
            CHECK(distance >= ring.inner - 0.5F);
            CHECK(distance <= ring.outer + 0.5F);
        }
    }
    stepAlone(people, physics, there);
    CHECK(people.activeCount() == 2 * kMaxSpawnsPerStep);
}

TEST_CASE("the body count stays the same before and after spawns and despawns") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    const int bodies = physics.bodyCount();
    const int shapes = physics.shapeCount();

    stepAlone(people, physics, {0.0F, 0.0F});
    CHECK(people.activeCount() == kMaxPedestrians); // the first fill
    CHECK(physics.bodyCount() == bodies);
    CHECK(physics.shapeCount() == shapes);

    stepAlone(people, physics, {300.0F, 0.0F}); // everyone leaves, two appear
    CHECK(people.activeCount() == kMaxSpawnsPerStep);
    CHECK(physics.bodyCount() == bodies);
    CHECK(physics.shapeCount() == shapes);
    for (std::size_t i = 0; i < people.count(); ++i) {
        CHECK_FALSE(people.bodyProblem(physics, i).has_value());
    }
}

TEST_CASE("the player runs into a pedestrian: a push, never a knockdown, and they walk on") {
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::optional<std::size_t> pick = midBlockWalker(world);
    REQUIRE(pick);
    const std::size_t person = *pick;
    const Vec2 at = world.pedestrianPosition(person);
    // The way from the line to the person. The player stands on the other
    // side of the person and runs into them that way.
    const std::optional<NetworkPoint> line = network.nearest(at, 1.0F);
    REQUIRE(line);
    REQUIRE(line->distance > 0.1F);
    const Vec2 out{(at.x - line->point.x) / line->distance,
                   (at.y - line->point.y) / line->distance};
    const float gap = kPlayerRadius + kPedestrianRadius + 0.3F;
    world.placePlayer({at.x - (out.x * gap), at.y - (out.y * gap)});

    // The player runs after the person for 2 s, at their center in every
    // step. A running player is a threat, so the person steps aside, again
    // and again. The player still catches them, and pushes them.
    bool stepped = false;
    bool pushed = false;
    for (int step = 0; step < 2 * kSimHz; ++step) {
        const Vec2 now = world.pedestrianPosition(person);
        const Vec2 player = world.playerPosition();
        const Vec2 aim{now.x - player.x, now.y - player.y};
        const float length = std::hypot(aim.x, aim.y);
        InputState chase;
        chase.move = {aim.x / length, aim.y / length};
        chase.run = true;
        REQUIRE(stepQuiet(world, chase).empty());
        stepped = stepped || world.pedestrianState(person) == WalkerState::Dodge;
        // Box2D keeps two touching bodies a hair apart. 1 cm is a touch.
        pushed =
            pushed || distanceBetween(world.pedestrianPosition(person), world.playerPosition()) <=
                          kPlayerRadius + kPedestrianRadius + 0.01F;
        // The player on foot never knocks anyone down.
        REQUIRE(world.pedestrianState(person) != WalkerState::Down);
    }
    CHECK(stepped);
    CHECK(pushed);
    CHECK(world.knockdowns() == 0);

    // The player stops. The person walks back to the network, and on along it.
    for (int step = 0; step < 6 * kSimHz; ++step) {
        REQUIRE(stepQuiet(world, InputState{}).empty());
    }
    CHECK(world.pedestrianActive(person));
    CHECK(world.pedestrianState(person) == WalkerState::Walk);
    CHECK(offNetwork(network, world.pedestrianPosition(person)) <= kKeepRight + 0.05F);
    CHECK(world.knockdowns() == 0);
}

TEST_CASE("pedestrians who walk into a standing player slide round with clean invariants") {
    World world(gridCity());
    world.update(InputState{});
    // The player stands 1 m ahead of a person, a little to their left, so
    // the person walks into the player and slides off to the right, away
    // from their line. A walker ignores a threat that stands still, so they
    // do not dodge. Try it with a few people, one at a time.
    const std::vector<std::size_t> people = activePeople(world);
    REQUIRE(people.size() >= 5);
    for (std::size_t k = 0; k < 5; ++k) {
        const std::size_t i = people[k];
        CAPTURE(i);
        const Vec2 at = world.pedestrianPosition(i);
        const Vec2 ahead{std::cos(world.pedestrianFacing(i)), std::sin(world.pedestrianFacing(i))};
        const Vec2 left{-ahead.y, ahead.x};
        world.placePlayer({at.x + ahead.x + (left.x * 0.25F), at.y + ahead.y + (left.y * 0.25F)});
        CHECK(runChecked(world, InputState{}, 4 * kSimHz).empty());
    }
}

TEST_CASE("the player's car hits a group of pedestrians with no overlap") {
    // Just under kCarKillSpeed, the car pushes on through people who lie on
    // the road. At top speed it kills the ones in front.
    float speed = 0.0F;
    SUBCASE("at 9 m/s") {
        speed = 9.0F;
    }
    SUBCASE("at 30 m/s") {
        speed = kCarTopSpeed;
    }
    World world(gridCity());
    world.update(InputState{});
    // The parked car closest to the start stands on the primary road at
    // y = 0. The player gets in.
    const std::size_t car = getInParkedCar(world);

    // The car drives east, in the lane south of the center line. Five people
    // stand right ahead of it in a tight group, 0.3 m from its bumper. That is
    // too close to step aside in time.
    world.placeCar(car, {-34.5F - kPedestrianRadius - 0.3F - kCarHalfSize.x, -2.0F}, 0.0F,
                   {speed, 0.0F});
    const std::vector<std::size_t> people = activePeople(world);
    REQUIRE(people.size() >= 5);
    const std::vector<Vec2> group{
        {-34.5F, -2.0F}, {-34.5F, -2.7F}, {-34.5F, -1.3F}, {-33.8F, -2.35F}, {-33.8F, -1.65F}};
    for (std::size_t k = 0; k < group.size(); ++k) {
        world.placePedestrian(people[k], group[k]);
    }

    // Hold the speed for 2 s: the car hits the group and pushes on into it.
    for (int step = 0; step < 2 * kSimHz; ++step) {
        const std::vector<std::string> broken = runChecked(world, holdSpeed(world, speed), 1);
        CAPTURE(step);
        CAPTURE(broken);
        REQUIRE(broken.empty());
    }
    // The car really hit them: it pushed on into the spot where they stood.
    CHECK(world.carPosition(car).x > group.front().x);
    if (speed > kCarKillSpeed) {
        CHECK(world.kills() >= 1);
        CHECK(world.kills() <= group.size());
    } else {
        // It slows down hard on the way. Each person's brain sets their
        // velocity again in every step, so a person soaks up the car's push.
        CHECK(world.knockdowns() >= 1);
        CHECK(world.knockdowns() <= group.size());
        CHECK(world.kills() == 0);
    }
}

TEST_CASE("the player's car presses a crowd against a wall and sinks into nobody") {
    // The cause of #302. The car shoves one person deep into another, who is
    // pinned to a wall. Then a third person stops the car. Box2D pushes the
    // two apart, and the first one springs back at the car while it drives
    // on. They meet in the middle of a step, and Box2D's sweep misses that.
    // Without Cars::stopAtPeople(), the car sank up to 17.5 cm into a person in
    // 3 of these 40 runs. The car is slower than kCarKillSpeed: a dead person
    // is gone at once, and then this rule has nothing to check.
    World world(gridCity());
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    // Two people stand with their backs to the wall at x = 12, and three
    // stand close in front of them. The car comes from the south-west.
    constexpr float kAtWall = kSetback - kPedestrianRadius;
    constexpr float kInFront = kAtWall - 0.52F;
    constexpr std::array<Vec2, 5> kCrowd{{{kAtWall, 49.7F},
                                          {kAtWall, 50.3F},
                                          {kInFront, 50.0F},
                                          {kInFront, 49.4F},
                                          {kInFront, 50.6F}}};
    constexpr float kAngle = 0.6F; // radians
    const Vec2 way{std::cos(kAngle), std::sin(kAngle)};
    InputState gas;
    gas.drive.throttle = 1.0F;
    for (int run = 0; run < 40; ++run) {
        CAPTURE(run);
        // Everyone from the run before goes far away. They lie down, and the
        // next run needs people who stand.
        const std::vector<std::size_t> people = activePeople(world);
        std::vector<std::size_t> standing;
        for (const std::size_t i : people) {
            if (world.pedestrianState(i) != WalkerState::Down) {
                standing.push_back(i);
            }
        }
        REQUIRE(standing.size() >= kCrowd.size());
        sendOthersAway(world, standing.front());
        for (std::size_t k = 0; k < kCrowd.size(); ++k) {
            world.placePedestrian(standing[k], kCrowd[k]);
        }
        // Each run starts the car 5 mm farther back.
        const float back = kCarHalfSize.x + 1.2F + (0.005F * static_cast<float>(run));
        aimCar(world, car, {kInFront - (way.x * back), 50.0F - (way.y * back)}, way, 8.5F);
        const std::uint64_t knocksBefore = world.knockdowns();
        for (int step = 0; step < kSimHz / 2; ++step) {
            const std::vector<std::string> broken = stepQuiet(world, gas);
            CAPTURE(step);
            CAPTURE(broken);
            REQUIRE(broken.empty());
        }
        CHECK(world.knockdowns() > knocksBefore); // the car really hit them
    }
    CHECK(world.kills() == 0);
}

TEST_CASE("a person who gave up on the network leaves once out of view") {
    World world(gridCity());
    world.update(InputState{});
    const std::size_t person = activePeople(world).front();
    // The player stands on the street south of the empty block. The person
    // stands in the block, 40 m north of the player. That is in view, but
    // more than kReturnReach from every sidewalk line.
    const Vec2 player{150.0F, kEmptyBlock.y};
    const Vec2 lost{150.0F, kEmptyBlock.y + 40.0F};
    world.placePlayer(player);
    world.placePedestrian(person, lost);
    REQUIRE(runChecked(world, InputState{}, kSimHz).empty());
    // They found no network point in reach, so they stand still and stay.
    CHECK(world.pedestrianActive(person));
    CHECK(world.pedestrianState(person) == WalkerState::Return);
    CHECK(distanceBetween(world.pedestrianPosition(person), lost) < 0.01F);

    // The player moves away. The person is now out of view, but still well
    // inside the despawn distance. They leave all the same.
    const Vec2 farther{kEmptyBlock.x, 60.0F}; // on the street at x = 100
    REQUIRE(distanceBetween(farther, lost) >
            viewRadius(world.cameraDistance()) + kGaveUpViewMargin);
    REQUIRE(distanceBetween(farther, lost) < pedestrianRing(world.cameraDistance()).despawn);
    world.placePlayer(farther);
    world.update(InputState{});
    // The slot is free now, or a new person in it appeared somewhere else
    // in the same step.
    CHECK((!world.pedestrianActive(person) ||
           distanceBetween(world.pedestrianPosition(person), lost) > 1.0F));
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("a pedestrian waits at a crossing while a car comes at 10 m/s, and crosses after it") {
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    // The first person who stops at a crossing. Every step is checked, so
    // they have only just stopped.
    std::optional<std::size_t> waiting;
    for (int step = 0; step < 30 * kSimHz && !waiting; ++step) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        for (const std::size_t i : activePeople(world)) {
            if (world.pedestrianState(i) == WalkerState::WaitToCross) {
                waiting = i;
                break;
            }
        }
    }
    REQUIRE(waiting);
    const std::size_t person = *waiting;
    // Nobody else may bump them off their spot, or walk in front of the car.
    sendOthersAway(world, person);
    const std::optional<std::size_t> link = crossingNear(network, world.pedestrianPosition(person));
    REQUIRE(link);
    const WalkLink& crossing = network.links()[*link];
    const Vec2 center = lerp(crossing.points.front(), crossing.points.back(), 0.5F);

    // The crossing is on an arm of a junction. The car comes along that
    // road from 30 m out, toward the junction, at 10 m/s, in its lane.
    const Vec2 junction{std::round(center.x / kBlock) * kBlock,
                        std::round(center.y / kBlock) * kBlock};
    const float armLength = distanceBetween(junction, center);
    REQUIRE(armLength > 1.0F);
    const Vec2 away{(center.x - junction.x) / armLength, (center.y - junction.y) / armLength};
    const Vec2 drive{-away.x, -away.y};
    const Vec2 right{drive.y, -drive.x};
    constexpr float kFrom = 30.0F;
    constexpr float kLane = 1.5F; // meters right of the center line
    aimCar(world, car,
           {center.x + (away.x * kFrom) + (right.x * kLane),
            center.y + (away.y * kFrom) + (right.y * kLane)},
           drive, 10.0F);

    // The car has passed once its rear is off the strip.
    constexpr float kPassed = (kCrossingStripWidth / 2.0F) + kCarHalfSize.x;
    std::optional<int> passedAt;
    std::optional<int> crossedAt;
    float fastest = 0.0F;
    for (int step = 0; step < 6 * kSimHz && !crossedAt; ++step) {
        REQUIRE(stepQuiet(world, passedAt ? brakes() : holdSpeed(world, 10.0F)).empty());
        const Vec2 c = world.carPosition(car);
        const float past = ((c.x - center.x) * drive.x) + ((c.y - center.y) * drive.y);
        const WalkerState state = world.pedestrianState(person);
        if (!passedAt) {
            // Until the car has passed, the person waits at the curb.
            REQUIRE(state == WalkerState::WaitToCross);
            fastest = std::max(fastest, carSpeed(world, car));
            if (past > kPassed) {
                passedAt = step;
            }
        } else if (state == WalkerState::Cross) {
            crossedAt = step;
        }
    }
    REQUIRE(passedAt);
    CHECK(fastest > 9.5F);
    CHECK(fastest < 10.5F);
    // The person crosses right after the car has passed.
    REQUIRE(crossedAt);
    CHECK(*crossedAt - *passedAt <= kSimHz / 4);
}

TEST_CASE("an AI car held on a crossing by its detour backs off, and the pedestrian crosses") {
    // An AI car passes a still car just before a junction. Its way leads over
    // the crossing there. The player steps in front of it, so it stops with
    // its front on the crossing. A pedestrian waits at the curb, and may not
    // cross while a car stands there. Before #242, the two stood there for as
    // long as the player did.
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    world.setFreeCamera(true);
    std::optional<std::size_t> waiting;
    for (int step = 0; step < 30 * kSimHz && !waiting; ++step) {
        REQUIRE(stepQuiet(world, InputState{}).empty());
        for (const std::size_t i : activePeople(world)) {
            // On a side street. The main road has parked cars on both sides.
            const Vec2 at = world.pedestrianPosition(i);
            if (world.pedestrianState(i) == WalkerState::WaitToCross && std::abs(at.y) > 20.0F) {
                waiting = i;
                break;
            }
        }
    }
    REQUIRE(waiting);
    const std::size_t person = *waiting;
    sendOthersAway(world, person);
    const std::optional<std::size_t> link = crossingNear(network, world.pedestrianPosition(person));
    REQUIRE(link);
    const WalkLink& crossing = network.links()[*link];
    const Vec2 center = lerp(crossing.points.front(), crossing.points.back(), 0.5F);
    const Vec2 junction{std::round(center.x / kBlock) * kBlock,
                        std::round(center.y / kBlock) * kBlock};
    const float armLength = distanceBetween(junction, center);
    REQUIRE(armLength > 1.0F);
    const Vec2 drive{(junction.x - center.x) / armLength, (junction.y - center.y) / armLength};
    const Vec2 right{drive.y, -drive.x};
    // How far past the middle of the crossing `p` is, for a car that drives
    // to the junction.
    const auto past = [&](Vec2 p) {
        return ((p.x - center.x) * drive.x) + ((p.y - center.y) * drive.y);
    };

    // The still car stands in the lane, 6 m before the strip.
    const std::size_t still = 0;
    REQUIRE_FALSE(world.carIsTraffic(still));
    constexpr float kLane = 1.5F; // meters right of the center line
    constexpr float kStillBack = (kCrossingStripWidth / 2.0F) + 6.0F + kCarHalfSize.x;
    world.placeCar(still,
                   {center.x - (drive.x * kStillBack) + (right.x * kLane),
                    center.y - (drive.y * kStillBack) + (right.y * kLane)},
                   std::atan2(drive.y, drive.x));
    // Until the AI car is there, a second car stands beside the road, over
    // the far end of the crossing. It keeps the pedestrian at the curb.
    const std::size_t blocker = 1;
    REQUIRE_FALSE(world.carIsTraffic(blocker));
    const Vec2 blockerHome = world.carPosition(blocker);
    const float blockerHeading = world.carHeading(blocker);
    const Vec2 near = world.pedestrianPosition(person);
    const Vec2 farEnd = distanceBetween(crossing.points.front(), near) <
                                distanceBetween(crossing.points.back(), near)
                            ? crossing.points.back()
                            : crossing.points.front();
    world.placeCar(blocker, farEnd, std::atan2(drive.y, drive.x));
    // The AI car comes along the same lane, from 40 m before the crossing.
    const Vec2 lastNode{junction.x - (drive.x * kBlock), junction.y - (drive.y * kBlock)};
    std::optional<std::size_t> edge;
    for (std::size_t e = 0; e < map.graph.edges.size(); ++e) {
        if (distanceBetween(map.graph.nodes[map.graph.edges[e].from], lastNode) < 1.0F &&
            distanceBetween(map.graph.nodes[map.graph.edges[e].to], junction) < 1.0F) {
            edge = e;
        }
    }
    REQUIRE(edge);
    const std::optional<std::size_t> car =
        world.startTrafficCar(*edge, kBlock - armLength - 40.0F, 1);
    REQUIRE(car);

    // One step with no other AI car. Every broken rule fails the test.
    const auto step = [&] {
        world.placeCamera(center, world.cameraDistance());
        world.update(InputState{});
        for (std::size_t i = 0; i < world.carCount(); ++i) {
            if (world.carIsTraffic(i) && world.carActive(i) && i != *car) {
                world.deactivateCar(i);
            }
        }
        REQUIRE(world.checkInvariants().empty());
        REQUIRE(world.carActive(*car));
    };
    // How far the car's front bumper is past the near edge of the strip.
    const auto frontOnStrip = [&] {
        return past(world.carPosition(*car)) + kCarHalfSize.x + (kCrossingStripWidth / 2.0F);
    };
    for (int i = 0; i < 30 * kSimHz && frontOnStrip() < 1.0F; ++i) {
        step();
    }
    REQUIRE(frontOnStrip() >= 1.0F);
    REQUIRE(world.trafficOnDetour(*car));
    REQUIRE(world.pedestrianState(person) == WalkerState::WaitToCross);
    world.placeCar(blocker, blockerHome, blockerHeading);
    const Vec2 nose{std::cos(world.carHeading(*car)), std::sin(world.carHeading(*car))};
    const Vec2 at = world.carPosition(*car);
    constexpr float kAhead = kCarHalfSize.x + 2.0F;
    world.placePlayer({at.x + (nose.x * kAhead), at.y + (nose.y * kAhead)});

    std::optional<float> crossedAfter; // seconds
    for (int i = 0; i < 30 * kSimHz && !crossedAfter; ++i) {
        step();
        if (world.pedestrianState(person) == WalkerState::Cross) {
            crossedAfter = static_cast<float>(i + 1) / kSimHz;
        }
    }
    REQUIRE(crossedAfter);
    MESSAGE("the pedestrian crosses after " << *crossedAfter << " s");
    CHECK(*crossedAfter < 18.0F);
    CHECK(frontOnStrip() < 0.0F);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a pedestrian waits while a stopped car stands on the crossing, and crosses after") {
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    // The first person who stops at a crossing, as in the test above.
    std::optional<std::size_t> waiting;
    for (int step = 0; step < 30 * kSimHz && !waiting; ++step) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        for (const std::size_t i : activePeople(world)) {
            if (world.pedestrianState(i) == WalkerState::WaitToCross) {
                waiting = i;
                break;
            }
        }
    }
    REQUIRE(waiting);
    const std::size_t person = *waiting;
    sendOthersAway(world, person);
    const std::optional<std::size_t> link = crossingNear(network, world.pedestrianPosition(person));
    REQUIRE(link);
    const WalkLink& crossing = network.links()[*link];
    const Vec2 center = lerp(crossing.points.front(), crossing.points.back(), 0.5F);
    const Vec2 junction{std::round(center.x / kBlock) * kBlock,
                        std::round(center.y / kBlock) * kBlock};
    const float armLength = distanceBetween(junction, center);
    REQUIRE(armLength > 1.0F);
    const Vec2 away{(center.x - junction.x) / armLength, (center.y - junction.y) / armLength};
    const Vec2 right{-away.y, away.x}; // right of a car that drives to the junction
    constexpr float kLane = 1.5F;      // meters right of the center line

    // The car stands still in its lane, across the middle of the strip. It
    // is not coming, so only the "a car stands on it" rule keeps the
    // person at the curb.
    world.placeCar(car, {center.x + (right.x * kLane), center.y + (right.y * kLane)},
                   std::atan2(-away.y, -away.x), {});
    for (int step = 0; step < 3 * kSimHz; ++step) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        REQUIRE(carSpeed(world, car) < 0.1F);
        REQUIRE(world.pedestrianState(person) == WalkerState::WaitToCross);
    }

    // The car goes 40 m down the road, away from the junction. The
    // crossing is clear, and the person crosses.
    constexpr float kGone = 40.0F;
    world.placeCar(car,
                   {center.x + (away.x * kGone) + (right.x * kLane),
                    center.y + (away.y * kGone) + (right.y * kLane)},
                   std::atan2(-away.y, -away.x), {});
    bool crossed = false;
    for (int step = 0; step < kSimHz && !crossed; ++step) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        crossed = world.pedestrianState(person) == WalkerState::Cross;
    }
    CHECK(crossed);
}

TEST_CASE("with no car near, pedestrians cross after the shortest wait") {
    World world(gridCity());
    // No AI car drives, and the parked cars stand away from the junctions.
    // Count the steps each person waits at a crossing.
    std::vector<int> waited(world.pedestrianCount(), 0);
    std::vector<int> waits; // one entry for each finished wait
    for (int step = 0; step < 30 * kSimHz; ++step) {
        REQUIRE(stepQuiet(world, InputState{}).empty());
        for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
            if (world.pedestrianActive(i) && world.pedestrianState(i) == WalkerState::WaitToCross) {
                ++waited[i];
            } else if (waited[i] > 0) {
                CHECK(world.pedestrianState(i) == WalkerState::Cross);
                waits.push_back(waited[i]);
                waited[i] = 0;
            }
        }
    }
    REQUIRE(waits.size() >= 10);
    // kMinWaitSeconds is 30 steps. A float sum of 30 steps can fall a hair
    // short of 0.5 s, so allow one step more.
    constexpr int kMostSteps = static_cast<int>(kMinWaitSeconds * kSimHz) + 1;
    for (const int wait : waits) {
        CHECK(wait <= kMostSteps);
    }
    // Nobody is still waiting longer than that.
    CHECK(*std::ranges::max_element(waited) <= kMostSteps);
}

TEST_CASE("the player's car drives at a pedestrian at 15 m/s: they jump clear, or die") {
    World world(gridCity());
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    const std::optional<std::size_t> pick = midBlockWalker(world);
    REQUIRE(pick);
    const std::size_t person = *pick;
    sendOthersAway(world, person); // the car hits nobody else
    // The car comes head on, along the person's sidewalk, from 25 m ahead.
    const Vec2 at = world.pedestrianPosition(person);
    const Vec2 ahead = facingOf(world, person);
    aimCar(world, car, {at.x + (ahead.x * 25.0F), at.y + (ahead.y * 25.0F)}, {-ahead.x, -ahead.y},
           15.0F);

    bool stepped = false;
    bool touched = false;
    float fastest = 0.0F;
    for (int step = 0; step < 3 * kSimHz && world.kills() == 0; ++step) {
        // The car keeps 15 m/s until it is 5 m past the person, then brakes.
        const Vec2 toPerson{world.pedestrianPosition(person).x - world.carPosition(car).x,
                            world.pedestrianPosition(person).y - world.carPosition(car).y};
        const bool past = (toPerson.x * -ahead.x) + (toPerson.y * -ahead.y) < -5.0F;
        REQUIRE(stepQuiet(world, past ? brakes() : holdSpeed(world, 15.0F)).empty());
        fastest = std::max(fastest, carSpeed(world, car));
        const Vec2 now = world.pedestrianPosition(person);
        stepped = stepped || world.pedestrianState(person) == WalkerState::Dodge;
        touched = touched || gapToCar(world, car, now) <= kPedestrianRadius + kKnockTouchMargin;
    }
    CHECK(fastest > 14.5F);
    if (world.kills() > 0) {
        MESSAGE("the car killed the person");
        CHECK(world.fallen().size() == 1);
    } else {
        MESSAGE("the person jumped clear");
        CHECK(stepped);
        CHECK_FALSE(touched);
    }
}

TEST_CASE("a car at 9 m/s that a person cannot escape knocks them down, and they get up") {
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    const std::optional<std::size_t> pick = midBlockWalker(world);
    REQUIRE(pick);
    const std::size_t person = *pick;
    sendOthersAway(world, person); // the car hits nobody else
    // Head on, with the front bumper 1 m from the person. A step aside
    // takes longer than the 0.11 s the car needs.
    const Vec2 at = world.pedestrianPosition(person);
    const Vec2 ahead = facingOf(world, person);
    const float from = kCarHalfSize.x + kPedestrianRadius + 1.0F;
    aimCar(world, car, {at.x + (ahead.x * from), at.y + (ahead.y * from)}, {-ahead.x, -ahead.y},
           9.0F);
    const std::uint64_t before = world.knockdowns();
    for (int step = 0; step < kSimHz && world.pedestrianState(person) != WalkerState::Down;
         ++step) {
        REQUIRE(stepQuiet(world, holdSpeed(world, 9.0F)).empty());
    }
    REQUIRE(world.pedestrianState(person) == WalkerState::Down);
    CHECK(world.knockdowns() == before + 1);
    checkFallAndGetUp(world, network, person);
    CHECK(world.pedestrianHealth(person).points == kMaxHealth); // unhurt
    CHECK(world.kills() == 0);
}

TEST_CASE("a car that keeps pushing a person knocks them down only once") {
    World world(gridCity());
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    const std::optional<std::size_t> pick = midBlockWalker(world);
    REQUIRE(pick);
    const std::size_t person = *pick;
    sendOthersAway(world, person); // the car hits nobody else
    // Head on at 4 m/s, a little over kKnockSpeed, from 0.5 m. The car
    // knocks the person down, then keeps pushing them along while they lie
    // down and while they get up.
    const Vec2 at = world.pedestrianPosition(person);
    const Vec2 ahead = facingOf(world, person);
    const float from = kCarHalfSize.x + kPedestrianRadius + 0.5F;
    aimCar(world, car, {at.x + (ahead.x * from), at.y + (ahead.y * from)}, {-ahead.x, -ahead.y},
           4.0F);
    bool pushedWhileUp = false;
    for (int step = 0; step < 5 * kSimHz; ++step) {
        REQUIRE(stepQuiet(world, holdSpeed(world, 4.0F)).empty());
        const bool touching = gapToCar(world, car, world.pedestrianPosition(person)) <=
                              kPedestrianRadius + kKnockTouchMargin;
        pushedWhileUp =
            pushedWhileUp || (touching && world.pedestrianState(person) == WalkerState::GetUp);
    }
    // The car moved the person along at its own speed. So when they got
    // up, it was not hitting them any more, only pushing.
    CHECK(pushedWhileUp);
    CHECK(world.knockdowns() == 1);
}

TEST_CASE("a second fast hit on a person who lies down does not count") {
    World world(gridCity());
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    const std::optional<std::size_t> pick = midBlockWalker(world);
    REQUIRE(pick);
    const std::size_t person = *pick;
    sendOthersAway(world, person); // the car hits nobody else
    const Vec2 ahead = facingOf(world, person);
    const float from = kCarHalfSize.x + kPedestrianRadius + 1.0F;
    // The car comes at the person at `speed`, from 1 m in front of them, along
    // `ahead`. They cannot step aside in time.
    const auto hit = [&](float speed) {
        const Vec2 at = world.pedestrianPosition(person);
        aimCar(world, car, {at.x + (ahead.x * from), at.y + (ahead.y * from)}, {-ahead.x, -ahead.y},
               speed);
    };
    hit(9.0F);
    for (int step = 0; step < kSimHz && world.pedestrianState(person) != WalkerState::Down;
         ++step) {
        REQUIRE(stepQuiet(world, holdSpeed(world, 9.0F)).empty());
    }
    REQUIRE(world.pedestrianState(person) == WalkerState::Down);
    const std::uint64_t first = world.knockdowns();
    // 2.5 s after the fall, past the 2 s limit, the car hits them again,
    // while they still lie down.
    int downSteps = 1;
    for (; downSteps < 5 * kSimHz / 2; ++downSteps) {
        REQUIRE(stepQuiet(world, brakes()).empty());
    }
    REQUIRE(world.pedestrianState(person) == WalkerState::Down);
    SUBCASE("a hit faster than kCarKillSpeed kills them as they lie there") {
        hit(12.0F);
        for (int step = 0; step < kSimHz / 4 && world.kills() == 0; ++step) {
            REQUIRE(stepQuiet(world, holdSpeed(world, 12.0F)).empty());
        }
        CHECK(world.kills() == 1);
        CHECK(world.knockdowns() == first);
        // They lay flat already, so they do not fall again.
        REQUIRE(world.fallen().size() == 1);
        CHECK(downAmount(world.fallen().front()) == 1.0F);
        return;
    }
    hit(9.0F);
    bool touched = false;
    for (int step = 0; step < kSimHz / 4 && !touched; ++step, ++downSteps) {
        REQUIRE(stepQuiet(world, holdSpeed(world, 9.0F)).empty());
        touched = gapToCar(world, car, world.pedestrianPosition(person)) <=
                  kPedestrianRadius + kKnockTouchMargin;
        if (touched) {
            CHECK(carSpeed(world, car) > 2.0F * kKnockSpeed);
        }
    }
    REQUIRE(touched);
    REQUIRE(world.pedestrianState(person) == WalkerState::Down);
    // The second hit only pushes them. They get up on time, and only the
    // first hit counts.
    while (world.pedestrianState(person) == WalkerState::Down && downSteps < 10 * kSimHz) {
        REQUIRE(stepQuiet(world, brakes()).empty());
        ++downSteps;
    }
    CHECK(std::abs(downSteps - static_cast<int>(kDownSeconds * kSimHz)) <= 2);
    CHECK(world.pedestrianState(person) == WalkerState::GetUp);
    CHECK(world.knockdowns() == first);
}

TEST_CASE("a car that touches a pedestrian at 1 m/s only pushes them") {
    World world(gridCity());
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    const std::optional<std::size_t> pick = midBlockWalker(world);
    REQUIRE(pick);
    const std::size_t person = *pick;
    sendOthersAway(world, person); // the car touches nobody else
    // The car creeps at them, head on, from 1.5 m. They walk into it.
    const Vec2 at = world.pedestrianPosition(person);
    const Vec2 ahead = facingOf(world, person);
    const float from = kCarHalfSize.x + kPedestrianRadius + 1.5F;
    aimCar(world, car, {at.x + (ahead.x * from), at.y + (ahead.y * from)}, {-ahead.x, -ahead.y},
           1.0F);
    bool touched = false;
    for (int step = 0; step < 4 * kSimHz; ++step) {
        REQUIRE(stepQuiet(world, holdSpeed(world, 1.0F)).empty());
        CHECK(carSpeed(world, car) < 1.5F);
        touched = touched || gapToCar(world, car, world.pedestrianPosition(person)) <=
                                 kPedestrianRadius + kKnockTouchMargin;
        // 1 m/s is no threat, so they do not step aside, and no knock.
        REQUIRE(world.pedestrianState(person) != WalkerState::Dodge);
        REQUIRE(world.pedestrianState(person) != WalkerState::Down);
    }
    CHECK(touched);
    CHECK(world.knockdowns() == 0);
}

TEST_CASE("the player never gets out of a car on top of a pedestrian") {
    World world(gridCity());
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const std::size_t car = getInParkedCar(world);
    clearTraffic(world);
    // A person stands right on the spot beside the driver's door.
    const Vec2 door = exitSpots({world.carPosition(car), kCarHalfSize, world.carHeading(car)},
                                kSpawnClearance)[0];
    const std::size_t person = activePeople(world).front();
    world.placePedestrian(person, door);
    InputState pressE;
    pressE.enterExit = true;
    REQUIRE(stepQuiet(world, pressE).empty());
    REQUIRE_FALSE(world.playerCar());
    // The player got out at a spot clear of where the person stood.
    CHECK(distanceBetween(world.playerPosition(), door) > kSpawnClearance + kPedestrianRadius);
}

TEST_CASE("the player's car excuses a person it touches for kPlayerHitExcuseSteps steps") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    stepAlone(people, physics, {0.0F, 0.0F});
    const std::vector<std::size_t> active = [&people] {
        std::vector<std::size_t> list;
        for (std::size_t i = 0; i < people.count(); ++i) {
            if (people.active(i)) {
                list.push_back(i);
            }
        }
        return list;
    }();
    REQUIRE(active.size() >= 2);
    const std::size_t person = active.front();
    const Vec2 at = people.position(person);
    // A car's box, facing east, with its north side `gap` meters south of
    // the person's edge.
    const auto carBelow = [at](float gap) {
        return Pedestrians::PlayerCar{
            .box = {{at.x, at.y - kPedestrianRadius - kCarHalfSize.y - gap}, kCarHalfSize, 0.0F}};
    };
    CHECK_FALSE(people.hitByPlayer(person));
    // The player on foot, or a car 10 cm away: no touch.
    people.notePlayerCar(physics, std::nullopt);
    people.notePlayerCar(physics, carBelow(0.1F));
    CHECK_FALSE(people.hitByPlayer(person));
    // 4 cm away is within kKnockTouchMargin, so it counts as a touch.
    people.notePlayerCar(physics, carBelow(0.04F));
    CHECK(people.hitByPlayer(person));
    // The excuse lasts kPlayerHitExcuseSteps steps, the step of the touch
    // included. Then it ends.
    for (int step = 1; step < kPlayerHitExcuseSteps; ++step) {
        people.notePlayerCar(physics, std::nullopt);
        REQUIRE(people.hitByPlayer(person));
    }
    people.notePlayerCar(physics, std::nullopt);
    CHECK_FALSE(people.hitByPlayer(person));
    // A touch excuses only the people the car touches, not those far away.
    people.notePlayerCar(physics, carBelow(0.0F));
    CHECK(people.hitByPlayer(person));
    for (const std::size_t other : active) {
        if (distanceBetween(people.position(other), at) > 10.0F) {
            CHECK_FALSE(people.hitByPlayer(other));
        }
    }
}

namespace {

// --- A pile-up that the player's car starts (#228) --------------------------------

// The edge of the grid city's road graph from the junction at `from` to the
// one at `to`.
std::size_t gridEdge(const CityMap& map, Vec2 from, Vec2 to) {
    for (std::size_t e = 0; e < map.graph.edges.size(); ++e) {
        const RoadEdge& edge = map.graph.edges[e];
        if (distanceBetween(map.graph.nodes[edge.from], from) < 0.1F &&
            distanceBetween(map.graph.nodes[edge.to], to) < 0.1F) {
            return e;
        }
    }
    FAIL("no such edge");
    return 0;
}

// The scene of a pile-up test. The player drives parked car `car`. AI car
// `ai` drives north on the street x = 0, from the junction at y = 100.
// Every other AI car is gone, and so is every person but `person`.
struct PileUp {
    std::size_t car = 0;
    std::size_t ai = 0;
    std::size_t person = 0;
};

// One step of a pile-up scene. After it, every AI car but the scene's is
// turned off, as clearTraffic() does. Returns the broken rules.
std::vector<std::string> stepPileUp(World& world, const PileUp& scene, const InputState& input) {
    world.update(input);
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsTraffic(i) && world.carActive(i) && i != scene.ai) {
            world.deactivateCar(i);
        }
    }
    return world.checkInvariants();
}

// Sets up a pile-up scene. It ends when the AI car drives at 6.8 m/s, as
// in the run of #228.
PileUp startPileUp(World& world, const CityMap& map) {
    REQUIRE(stepQuiet(world, InputState{}).empty());
    PileUp scene;
    scene.car = getInParkedCar(world);
    clearTraffic(world);
    scene.person = activePeople(world).front();
    sendOthersAway(world, scene.person);
    const std::optional<std::size_t> ai =
        world.startTrafficCar(gridEdge(map, {0.0F, 100.0F}, {0.0F, 200.0F}), 10.0F, 7);
    REQUIRE(ai);
    scene.ai = *ai;
    // The player's car waits beside the AI car's start, off the street:
    // between its edge at x = -3 and the building at x = -12. So the camera,
    // which follows the player, stays near the AI car.
    world.placeCar(scene.car, {-8.0F, world.carPosition(scene.ai).y}, world.carHeading(scene.ai));
    for (int step = 0; carSpeed(world, scene.ai) < 6.8F; ++step) {
        REQUIRE(step < 6 * kSimHz);
        REQUIRE(stepPileUp(world, scene, InputState{}).empty());
    }
    return scene;
}

// The unit vector to the left of car `i`.
Vec2 leftOf(const World& world, std::size_t i) {
    const float heading = world.carHeading(i);
    return {-std::sin(heading), std::cos(heading)};
}

// The point `distance` meters left of the center of car `i`.
Vec2 besideCar(const World& world, std::size_t i, float distance) {
    const Vec2 center = world.carPosition(i);
    const Vec2 left = leftOf(world, i);
    return {center.x + (left.x * distance), center.y + (left.y * distance)};
}

// How deep person `person` reaches into car `i`, as World::checkInvariants()
// measures it.
float depthInto(const World& world, std::size_t i, std::size_t person) {
    const TurnedBox box{world.carPosition(i), kCarHalfSize, world.carHeading(i)};
    return kPedestrianRadius - signedDistanceToBox(world.pedestrianPosition(person), box);
}

} // namespace

TEST_CASE("the player's car pushes a person into an AI car: that fails no rule") {
    // The run of #228: the player's car hit a person at 11 m/s and pushed
    // them against the side of an AI car that drove on at 6.8 m/s. A person
    // is light, so they sank into the AI car deeper than
    // kCarOverlapTolerance. The player started that pile-up, so it must not
    // fail the run.
    // `gap` is how far from the AI car's left side the person stands. At
    // 2 cm the player's car squeezes them against it at once. At 0.4 m it
    // first pushes them across the gap. `hit` is the player's car's speed. It
    // stays under kCarKillSpeed: a dead person is gone at once.
    for (int run = 0; run < 4; ++run) {
        const float gap = run < 2 ? 0.02F : 0.4F;
        const float hit = run % 2 == 0 ? 8.0F : 8.5F;
        CAPTURE(gap);
        CAPTURE(hit);
        const CityMap map = gridCity();
        World world(map);
        const PileUp scene = startPileUp(world, map);
        const std::uint64_t knocksBefore = world.knockdowns();
        // The person stands beside the middle of the AI car's left side.
        // The player's car comes at them from the left, square to the AI
        // car's side, with its bumper 0.3 m from them.
        const Vec2 at = besideCar(world, scene.ai, kCarHalfSize.y + kPedestrianRadius + gap);
        world.placePedestrian(scene.person, at);
        const Vec2 left = leftOf(world, scene.ai);
        const float back = kPedestrianRadius + 0.3F + kCarHalfSize.x;
        aimCar(world, scene.car, {at.x + (left.x * back), at.y + (left.y * back)},
               {-left.x, -left.y}, hit);
        float aiDepth = 0.0F;
        float playerDepth = 0.0F;
        for (int step = 0; step < 2 * kSimHz; ++step) {
            const std::vector<std::string> broken = stepPileUp(world, scene, holdSpeed(world, hit));
            CAPTURE(step);
            CAPTURE(broken);
            REQUIRE(broken.empty());
            aiDepth = std::max(aiDepth, depthInto(world, scene.ai, scene.person));
            playerDepth = std::max(playerDepth, depthInto(world, scene.car, scene.person));
        }
        MESSAGE("deepest into the AI car: " << aiDepth << " m, into the player's car: "
                                            << playerDepth << " m");
        // The hit was fast, and the person really sank into the AI car,
        // deeper than the rule allows a car on its own.
        CHECK(world.knockdowns() > knocksBefore);
        CHECK(world.kills() == 0);
        CHECK(aiDepth > kCarOverlapTolerance);
        // The rule still holds for the player's car, and it kept to it.
        CHECK(playerDepth <= kCarOverlapTolerance);
    }
}

TEST_CASE("a person dies while the player's car pushes them into an AI car: no rule fails") {
    // The hit of the test above, at 9 m/s. The person dies in the step in
    // which they are deepest in the AI car's side, as if a bullet hit them.
    const CityMap map = gridCity();
    World world(map);
    const PileUp scene = startPileUp(world, map);
    const Vec2 at = besideCar(world, scene.ai, kCarHalfSize.y + kPedestrianRadius + 0.02F);
    world.placePedestrian(scene.person, at);
    const Vec2 left = leftOf(world, scene.ai);
    const float back = kPedestrianRadius + 0.3F + kCarHalfSize.x;
    aimCar(world, scene.car, {at.x + (left.x * back), at.y + (left.y * back)}, {-left.x, -left.y},
           9.0F);
    int step = 0;
    while (depthInto(world, scene.ai, scene.person) <= kCarOverlapTolerance) {
        REQUIRE(step < 2 * kSimHz);
        REQUIRE(stepPileUp(world, scene, holdSpeed(world, 9.0F)).empty());
        ++step;
    }
    const float down = world.pedestrianDown(scene.person);
    REQUIRE(down > 0.0F); // the hit also knocked them down
    world.setPedestrianHealth(scene.person, Health{.points = 0.0F});
    REQUIRE(stepPileUp(world, scene, holdSpeed(world, 9.0F)).empty());
    CHECK_FALSE(world.pedestrianActive(scene.person));
    CHECK(world.kills() == 1);
    REQUIRE(world.fallen().size() == 1);
    // They were falling already. They fall on from there, and not from the
    // start again.
    CHECK(downAmount(world.fallen().front()) > down);
    for (step = 0; step < 2 * kSimHz; ++step) {
        const std::vector<std::string> broken = stepPileUp(world, scene, holdSpeed(world, 9.0F));
        CAPTURE(step);
        CAPTURE(broken);
        REQUIRE(broken.empty());
    }
}

TEST_CASE("the player's car kills a person beside an AI car at top speed: no rule fails") {
    // The same place as above, but the hit itself kills. Then nobody stands
    // between the player's car and the AI car, and it rams the AI car's side.
    // The player started all of it, so for the next 5 s nothing may fail:
    // no overlap, no lane rule and no crash.
    for (const float gap : {0.02F, 1.0F}) {
        for (const float hit : {11.0F, 20.0F, kCarTopSpeed}) {
            for (const bool brake : {false, true}) {
                CAPTURE(gap);
                CAPTURE(hit);
                CAPTURE(brake);
                const CityMap map = gridCity();
                World world(map);
                const PileUp scene = startPileUp(world, map);
                const Vec2 at =
                    besideCar(world, scene.ai, kCarHalfSize.y + kPedestrianRadius + gap);
                world.placePedestrian(scene.person, at);
                const Vec2 left = leftOf(world, scene.ai);
                const float back = kPedestrianRadius + 0.3F + kCarHalfSize.x;
                aimCar(world, scene.car, {at.x + (left.x * back), at.y + (left.y * back)},
                       {-left.x, -left.y}, hit);
                const float laneX = world.carPosition(scene.ai).x; // it drives north
                float shoved = 0.0F;
                for (int step = 0; step < 5 * kSimHz; ++step) {
                    // The player keeps the speed, or brakes after the hit.
                    const bool stop = brake && world.kills() > 0;
                    const std::vector<std::string> broken =
                        stepPileUp(world, scene, stop ? brakes() : holdSpeed(world, hit));
                    CAPTURE(step);
                    CAPTURE(broken);
                    REQUIRE(broken.empty());
                    shoved = std::max(shoved, std::abs(world.carPosition(scene.ai).x - laneX));
                }
                CHECK(world.kills() == 1);
                CHECK(world.killsByAiCars() == 0);
                CHECK(world.knockdowns() == 0);
                CHECK(shoved > 0.5F); // the player's car really rammed the AI car
            }
        }
    }
}

TEST_CASE("a car kills at 12 m/s, knocks down at 8 and pushes at 2, whoever drives it") {
    for (const bool byAi : {false, true}) {
        for (const float speed : {12.0F, 8.0F, 2.0F}) {
            CAPTURE(byAi);
            CAPTURE(speed);
            const CityMap map = gridCity();
            World world(map);
            const PileUp scene = startPileUp(world, map);
            // The person stands 2 cm ahead of the car's front bumper. So even
            // an AI car that brakes for them still touches them.
            const std::size_t car = byAi ? scene.ai : scene.car;
            const Vec2 from = world.carPosition(car);
            const float heading = world.carHeading(car);
            const Vec2 way{std::cos(heading), std::sin(heading)};
            const float reach = kCarHalfSize.x + kPedestrianRadius + 0.02F;
            const Vec2 at{from.x + (way.x * reach), from.y + (way.y * reach)};
            world.placePedestrian(scene.person, at);
            aimCar(world, car, from, way, speed);

            std::vector<std::string> broken = stepPileUp(world, scene, InputState{});
            CAPTURE(broken);
            REQUIRE(broken.empty());
            const bool dies = speed > kCarKillSpeed;
            const bool falls = !dies && speed > kKnockSpeed;
            CHECK(world.kills() == (dies ? 1 : 0));
            CHECK(world.killsByAiCars() == (dies && byAi ? 1 : 0));
            CHECK(world.killsByPlayer() == (dies && !byAi ? 1 : 0));
            CHECK(world.knockdowns() == (falls ? 1 : 0));
            CHECK(world.pedestrianActive(scene.person) == !dies);
            // Each dead person falls and drops cash, whoever hit them.
            REQUIRE(world.fallen().size() == (dies ? 1 : 0));
            REQUIRE(world.cashDrops().size() == (dies ? 1 : 0));
            if (dies) {
                CHECK(distanceBetween(world.fallen().front().position, at) < 0.3F);
                // The cash lies next to the feet, clear of the legs (#394).
                CHECK(distanceBetween(world.cashDrops().front().position,
                                      world.fallen().front().position) ==
                      doctest::Approx(kCashAside));
                CHECK(world.cashDrops().front().amount >= kMinDrop);
            } else {
                CHECK(world.pedestrianHealth(scene.person).points == kMaxHealth);
                CHECK(distanceBetween(world.pedestrianPosition(scene.person), at) > 0.005F);
            }
            // The rules hold for the next 5 s too, also for the AI car.
            for (int step = 0; step < 5 * kSimHz; ++step) {
                broken = stepPileUp(world, scene, brakes());
                CAPTURE(step);
                REQUIRE(broken.empty());
                if (step == 0) {
                    const bool down = world.pedestrianState(scene.person) == WalkerState::Down;
                    CHECK((!dies && down) == falls);
                }
            }
            CHECK(world.kills() == (dies ? 1 : 0));
        }
    }
}

TEST_CASE("a hit kills only above 10 m/s, and the dead stay until the end of the step") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    stepAlone(people, physics, {0.0F, 0.0F});
    std::size_t person = 0;
    while (!people.active(person)) {
        ++person;
    }
    // A car drives east into the person's west side.
    const auto hitAt = [&](float speed, HarmedBy driver) {
        const Vec2 at = people.position(person);
        const CarView car{
            .box = {{at.x - kPedestrianRadius - kCarHalfSize.x, at.y}, kCarHalfSize, 0.0F},
            .velocity = {speed, 0.0F},
            .driver = driver};
        people.place(physics, person, at); // they stand still
        people.afterStep(physics, std::array{car}, kStep);
    };
    hitAt(9.9F, HarmedBy::AiCar);
    CHECK(people.knockdowns() == 1);
    CHECK(people.health(person).points == kMaxHealth);

    // A person who was just knocked down can still be killed.
    hitAt(10.1F, HarmedBy::AiCar);
    CHECK(isOut(people.health(person)));
    CHECK(people.knockdowns() == 1);
    // The traffic must still see them in this step.
    CHECK(people.active(person));
    CHECK(people.kills() == 0);
    CHECK(people.killsByAiCars() == 0);
    people.kill(physics, person);
    CHECK_FALSE(people.active(person));
    CHECK(people.kills() == 1);
    CHECK(people.killsByAiCars() == 1);

    // The next person in the slot dies of something else.
    while (!people.active(person)) {
        stepAlone(people, physics, {0.0F, 0.0F});
    }
    people.kill(physics, person);
    CHECK(people.kills() == 2);
    CHECK(people.killsByAiCars() == 1);
}

namespace {

// A car that drives east at `speed` into the west side of a person at `at`.
CarView carInto(Vec2 at, float speed, HarmedBy driver) {
    return CarView{.box = {{at.x - kPedestrianRadius - kCarHalfSize.x, at.y}, kCarHalfSize, 0.0F},
                   .velocity = {speed, 0.0F},
                   .driver = driver};
}

} // namespace

TEST_CASE("each death has one cause: the first thing that took all the health") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    stepAlone(people, physics, {0.0F, 0.0F});
    REQUIRE(people.active(0));
    const auto carKills = [&](HarmedBy driver) {
        people.afterStep(physics, std::array{carInto(people.position(0), 12.0F, driver)}, kStep);
        REQUIRE(isOut(people.health(0)));
    };
    // Checks the cause, removes the person, and checks that only that cause
    // counted one more death.
    const auto dieOf = [&](HarmedBy cause) {
        CHECK(people.killedBy(0) == cause);
        people.kill(physics, 0);
        CHECK(people.killedBy(0) == HarmedBy::Nobody); // the slot is free
        CHECK(people.kills() == 1);
        for (std::size_t k = 0; k < kHarmedByCount; ++k) {
            const auto other = static_cast<HarmedBy>(k);
            CAPTURE(k);
            CHECK(people.killsBy(other) == (other == cause ? 1 : 0));
        }
        CHECK(people.killsByPlayer() == (cause == HarmedBy::Player ? 1 : 0));
        CHECK(people.killsByAiCars() == (cause == HarmedBy::AiCar ? 1 : 0));
    };
    CHECK(people.killedBy(0) == HarmedBy::Nobody);

    SUBCASE("a car, whoever drives it") {
        HarmedBy driver = HarmedBy::Nobody;
        SUBCASE("the player") {
            driver = HarmedBy::Player;
        }
        SUBCASE("an AI driver") {
            driver = HarmedBy::AiCar;
        }
        SUBCASE("the police") {
            driver = HarmedBy::PoliceCar;
        }
        SUBCASE("nobody: a shoved parked car") {
            driver = HarmedBy::LooseCar;
        }
        carKills(driver);
        dieOf(driver);
    }
    SUBCASE("the player's bullets: only the last one kills") {
        people.harm(0, kBulletDamage, HarmedBy::Player);
        people.harm(0, kBulletDamage, HarmedBy::Player);
        CHECK(people.killedBy(0) == HarmedBy::Nobody); // hurt, but alive
        people.harm(0, kBulletDamage, HarmedBy::Player);
        dieOf(HarmedBy::Player);
    }
    SUBCASE("an AI car kills them, and a bullet hits them in the same step") {
        carKills(HarmedBy::AiCar);
        people.harm(0, kBulletDamage, HarmedBy::Player);
        dieOf(HarmedBy::AiCar);
    }
    SUBCASE("two bullets hurt them, and then an AI car kills them") {
        people.harm(0, kBulletDamage, HarmedBy::Player);
        people.harm(0, kBulletDamage, HarmedBy::Player);
        carKills(HarmedBy::AiCar);
        dieOf(HarmedBy::AiCar);
    }
    SUBCASE("nothing: a test took them out") {
        dieOf(HarmedBy::Nobody);
    }
}

TEST_CASE("knockedByPlayer lists whom the player's car knocked down in the last step") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    stepAlone(people, physics, {0.0F, 0.0F});
    // Three people in a row, 20 m apart, so each car hits one of them.
    // Everyone else is far away.
    for (std::size_t i = 0; i < people.count(); ++i) {
        people.place(physics, i,
                     i < 3 ? Vec2{20.0F * static_cast<float>(i), 0.0F} : Vec2{0.0F, 100.0F});
    }
    const std::array cars{carInto(people.position(0), 8.0F, HarmedBy::AiCar),
                          carInto(people.position(1), 8.0F, HarmedBy::Player),
                          carInto(people.position(2), 12.0F, HarmedBy::Player)};
    const auto listed = [&people] {
        const std::span<const std::size_t> list = people.knockedByPlayer();
        return std::vector<std::size_t>(list.begin(), list.end());
    };
    CHECK(listed().empty());
    people.afterStep(physics, cars, kStep);
    // The AI car knocked down person 0, and person 2 died. Neither is listed.
    CHECK(people.knockdowns() == 2);
    CHECK(people.killedBy(2) == HarmedBy::Player);
    CHECK(listed() == std::vector<std::size_t>{1});
    // The same cars still push. That is no new knockdown.
    people.afterStep(physics, cars, kStep);
    CHECK(listed().empty());
}

TEST_CASE("every person gets an id of their own, also in a slot that is used again") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    for (std::size_t i = 0; i < people.count(); ++i) {
        CHECK(people.id(i) == 0); // nobody is there yet
    }
    std::vector<std::uint32_t> seen;                      // the id of everyone so far
    std::vector<std::uint32_t> before(people.count(), 0); // each slot's id one step ago
    const auto stepAndLook = [&](Vec2 center) {
        stepAlone(people, physics, center);
        for (std::size_t i = 0; i < people.count(); ++i) {
            const std::uint32_t id = people.id(i);
            REQUIRE((id != 0) == people.active(i));
            if (id != 0 && id != before[i]) { // someone new
                REQUIRE(std::ranges::find(seen, id) == seen.end());
                seen.push_back(id);
            }
            before[i] = id;
        }
    };
    stepAndLook({0.0F, 0.0F});
    REQUIRE(seen.size() == kMaxPedestrians);
    // A person keeps their id while they live.
    const std::uint32_t kept = people.id(1);
    for (int n = 0; n < 5; ++n) {
        const std::uint32_t old = people.id(0);
        people.harm(0, kMaxHealth, HarmedBy::Player);
        CHECK(people.id(0) == old); // the dead keep it until kill()
        people.kill(physics, 0);
        CHECK(people.id(0) == 0);
        for (int step = 0; step < 60 && !people.active(0); ++step) {
            stepAndLook({0.0F, 0.0F});
        }
        REQUIRE(people.active(0));
        CHECK(people.id(0) > old);
    }
    CHECK(people.id(1) == kept);
    // The view jumps away: everyone leaves, and new people come.
    for (int step = 0; step < kSimHz; ++step) {
        stepAndLook({300.0F, 0.0F});
    }
    CHECK(people.id(1) != kept);
    CHECK(seen.size() >= 2 * kMaxPedestrians);
    // The ids count up by one, with no gaps.
    CHECK(std::ranges::max(seen) == seen.size());
}

TEST_CASE("the player is not to blame for a car that they shove into a person") {
    const CityMap map = gridCity();
    World world(map);
    const PileUp scene = startPileUp(world, map);
    std::size_t shoved = 0;
    HarmedBy cause = HarmedBy::Nobody;
    SUBCASE("a parked car") {
        while (world.carIsTraffic(shoved) || shoved == scene.car) {
            ++shoved;
        }
        cause = HarmedBy::LooseCar;
    }
    SUBCASE("an AI car") {
        shoved = scene.ai;
        cause = HarmedBy::AiCar;
    }
    // Off the street, in a row to the north: the player's car at top speed,
    // the other car, which stands still, and the person. The gap before the
    // person gives the shoved car a step to get going.
    const Vec2 north{0.0F, 1.0F};
    const Vec2 spot = world.carPosition(scene.car);
    const float carLength = 2.0F * kCarHalfSize.x;
    const Vec2 other{spot.x, spot.y + carLength + 0.1F};
    aimCar(world, shoved, other, north, 0.0F);
    aimCar(world, scene.car, spot, north, kCarTopSpeed);
    world.placePedestrian(scene.person,
                          {spot.x, other.y + kCarHalfSize.x + kPedestrianRadius + 0.4F});
    for (int step = 0; step < kSimHz / 2 && world.kills() == 0; ++step) {
        const std::vector<std::string> broken = stepPileUp(world, scene, InputState{});
        CAPTURE(step);
        CAPTURE(broken);
        REQUIRE(broken.empty());
    }
    REQUIRE(world.kills() == 1);
    CHECK(world.killsBy(cause) == 1);
    CHECK(world.killsByPlayer() == 0);
}

TEST_CASE("the player's car throws a person into another car inside one step: no rule fails") {
    // A fast car can throw a person farther than kKnockTouchMargin away, all
    // inside one step (#283). They land deep in the car next to them, and
    // the player's car no longer touches them. Only Box2D's push shows that
    // the player started it.
    const CityMap map = gridCity();
    World world(map);
    const PileUp scene = startPileUp(world, map);
    const std::string rule = "a car sinks into pedestrian " + std::to_string(scene.person);
    // Off the street, everyone in a row to the north: the player's car, the
    // person 12 mm from its front right corner, and a parked car 5 cm past
    // the person.
    const Vec2 spot = world.carPosition(scene.car);
    constexpr float kPastCorner = 0.1F; // the person's center is this far to the right of it
    const float reach =
        kCarHalfSize.x +
        std::sqrt((kPedestrianRadius * kPedestrianRadius) - (kPastCorner * kPastCorner)) + 0.012F;
    const Vec2 person{spot.x + kCarHalfSize.y + kPastCorner, spot.y + reach};
    std::optional<std::size_t> parked;
    for (std::size_t i = 0; i < world.carCount() && !parked; ++i) {
        if (!world.carIsTraffic(i) && i != scene.car) {
            parked = i;
        }
    }
    REQUIRE(parked);
    const Vec2 north{0.0F, 1.0F};
    aimCar(world, *parked, {person.x, person.y + kPedestrianRadius + 0.05F + kCarHalfSize.x}, north,
           0.0F);
    world.placePedestrian(scene.person, person);

    bool byPlayer = false;
    SUBCASE("the player's car hits them at 28 m/s") {
        aimCar(world, scene.car, spot, north, 28.0F);
        byPlayer = true;
    }
    SUBCASE("a car that the player does not drive hits them") {
        // The same hit by the AI car, and the player's car is out of the way.
        aimCar(world, scene.ai, spot, north, 28.0F);
        world.placeCar(scene.car, {spot.x, spot.y - 20.0F}, 0.0F);
    }
    const std::vector<std::string> broken = stepPileUp(world, scene, InputState{});
    CAPTURE(broken);
    const std::size_t hitter = byPlayer ? scene.car : scene.ai;
    REQUIRE(depthInto(world, hitter, scene.person) < -kKnockTouchMargin);
    REQUIRE(depthInto(world, *parked, scene.person) > kCarOverlapTolerance);
    CHECK((std::ranges::find(broken, rule) != broken.end()) == !byPlayer);
}

TEST_CASE("an AI car that sinks into a person on its own is still reported") {
    const CityMap map = gridCity();
    World world(map);
    const PileUp scene = startPileUp(world, map);
    const std::string rule = "a car sinks into pedestrian " + std::to_string(scene.person);
    // Puts the person 10 cm into the left side of car `i`, twice the
    // tolerance, and checks the rules at once. True if the rule is broken.
    const auto sinkInto = [&](std::size_t i) {
        const float inside = kCarHalfSize.y + kPedestrianRadius - (2.0F * kCarOverlapTolerance);
        world.placePedestrian(scene.person, besideCar(world, i, inside));
        const std::vector<std::string> broken = world.checkInvariants();
        return std::ranges::find(broken, rule) != broken.end();
    };

    SUBCASE("the player's car never touched them") {
        CHECK(sinkInto(scene.ai));
    }
    SUBCASE("the player's car stands still: no excuse") {
        // The person stands 2 cm off the left side of the player's car. That
        // is close enough to count as a touch, but the car pushed nobody.
        world.placePedestrian(
            scene.person, besideCar(world, scene.car, kCarHalfSize.y + kPedestrianRadius + 0.02F));
        (void)stepPileUp(world, scene, InputState{});
        CHECK(sinkInto(scene.ai));
    }
    SUBCASE("the excuse after a touch of the moving player's car lasts 0.5 s") {
        // The person stands 2 cm ahead of the player's car, which rolls into
        // them at 1 m/s for one step. Then it stops again.
        const Vec2 spot = world.carPosition(scene.car);
        const float heading = world.carHeading(scene.car);
        const Vec2 ahead{std::cos(heading), std::sin(heading)};
        const float reach = kCarHalfSize.x + kPedestrianRadius + 0.02F;
        world.placePedestrian(scene.person,
                              {spot.x + (ahead.x * reach), spot.y + (ahead.y * reach)});
        aimCar(world, scene.car, spot, ahead, 1.0F);
        (void)stepPileUp(world, scene, InputState{});
        world.placeCar(scene.car, spot, heading);
        // From then on the person stands across the street, clear of every
        // car: 13 m right of the player's car, at x = 5.
        const Vec2 clear = besideCar(world, scene.car, -13.0F);
        for (int step = 1; step < kPlayerHitExcuseSteps; ++step) {
            world.placePedestrian(scene.person, clear);
            (void)stepPileUp(world, scene, InputState{});
        }
        // In the last step of the excuse, the AI car may sink into them. The
        // player's car may not.
        CHECK_FALSE(sinkInto(scene.ai));
        CHECK(sinkInto(scene.car));
        // One step later the excuse is over.
        world.placePedestrian(scene.person, clear);
        (void)stepPileUp(world, scene, InputState{});
        CHECK(sinkInto(scene.ai));
    }
}

TEST_CASE("an AI car that presses a knocked-down person into a parked car is reported") {
    // The player's car knocks a person down, so they lie on the road for
    // kDownSeconds (3 s). The excuse ends long before they get up. An AI car
    // that presses them into a parked car after that is the AI car's fault.
    const CityMap map = gridCity();
    World world(map);
    const PileUp scene = startPileUp(world, map);
    const std::string rule = "a car sinks into pedestrian " + std::to_string(scene.person);

    // The player's car waits off the street, facing north. The person stands
    // 0.3 m ahead of it, and it hits them at 9 m/s. Once they are down, the
    // car goes back 20 m and stops, so it touches them no more.
    const Vec2 spot = world.carPosition(scene.car);
    const float heading = world.carHeading(scene.car);
    const Vec2 ahead{std::cos(heading), std::sin(heading)};
    const float reach = kCarHalfSize.x + kPedestrianRadius + 0.3F;
    world.placePedestrian(scene.person, {spot.x + (ahead.x * reach), spot.y + (ahead.y * reach)});
    aimCar(world, scene.car, spot, ahead, 9.0F);
    int sinceHit = 0; // steps
    while (world.pedestrianState(scene.person) != WalkerState::Down) {
        REQUIRE(sinceHit < kSimHz / 2);
        REQUIRE(stepPileUp(world, scene, InputState{}).empty());
        ++sinceHit;
    }
    world.placeCar(scene.car, {spot.x - (ahead.x * 20.0F), spot.y - (ahead.y * 20.0F)}, heading);
    // They lie there for 1 s: twice as long as the excuse lasts, and well
    // within kDownSeconds.
    for (int step = 0; step < kSimHz; ++step) {
        REQUIRE(stepPileUp(world, scene, InputState{}).empty());
        ++sinceHit;
    }
    REQUIRE(world.pedestrianState(scene.person) == WalkerState::Down);

    // The person now lies on the AI car's lane, 0.3 m ahead of its front
    // bumper. A parked car stands across the lane just past them. The AI
    // car cannot stop in 0.3 m, so it presses them into the parked car.
    std::optional<std::size_t> parked;
    for (std::size_t i = 0; i < world.carCount() && !parked; ++i) {
        if (!world.carIsTraffic(i) && i != scene.car &&
            distanceBetween(world.carPosition(i), world.carPosition(scene.ai)) > 50.0F) {
            parked = i;
        }
    }
    REQUIRE(parked);
    const Vec2 front = world.carPosition(scene.ai);
    const float aiHeading = world.carHeading(scene.ai);
    const Vec2 way{std::cos(aiHeading), std::sin(aiHeading)};
    const float toPerson = kCarHalfSize.x + 0.3F + kPedestrianRadius;
    const Vec2 lying{front.x + (way.x * toPerson), front.y + (way.y * toPerson)};
    world.placePedestrian(scene.person, lying);
    const float toParked = kPedestrianRadius + 0.02F + kCarHalfSize.y;
    world.placeCar(*parked, {lying.x + (way.x * toParked), lying.y + (way.y * toParked)},
                   aiHeading + (std::numbers::pi_v<float> / 2.0F));
    const float speed = carSpeed(world, scene.ai);
    MESSAGE("the AI car comes at " << speed << " m/s, " << sinceHit << " steps after the hit");
    bool reported = false;
    float deepest = 0.0F;
    for (int step = 0; step < kSimHz / 2 && !reported; ++step) {
        const std::vector<std::string> broken = stepPileUp(world, scene, InputState{});
        reported = std::ranges::find(broken, rule) != broken.end();
        deepest = std::max({deepest, depthInto(world, scene.ai, scene.person),
                            depthInto(world, *parked, scene.person)});
    }
    MESSAGE("deepest sink: " << deepest << " m");
    CHECK(speed > 5.0F);
    CHECK(reported);
}

namespace {

// A person who walks north or south along a sidewalk, mid-block. Every
// north-south street is a narrow one, with no parked cars.
std::optional<std::size_t> northSouthWalker(const World& world) {
    for (const std::size_t i : activePeople(world)) {
        const float fromStreet = std::abs(std::remainder(world.pedestrianPosition(i).y, kBlock));
        if (world.pedestrianState(i) == WalkerState::Walk && fromStreet > 20.0F &&
            fromStreet < 40.0F && std::abs(facingOf(world, i).y) > 0.999F) {
            return i;
        }
    }
    return std::nullopt;
}

} // namespace

TEST_CASE("the player on foot cannot move a car through a person, nor a person through them") {
    // #239. A person, a line or a crowd cannot push a car (#237). The player
    // was not part of that rule. So the player who walked into the back of a
    // person at a car's nose pushed the car along, and so did a person who
    // walked into the player at a car's nose. This runs the whole world, so
    // it also checks that World puts the player into the people's limit.
    for (const bool playerPushes : {true, false}) {
        CAPTURE(playerPushes);
        World world(gridCity());
        REQUIRE(stepQuiet(world, InputState{}).empty());
        const std::optional<std::size_t> pick = northSouthWalker(world);
        REQUIRE(pick);
        const std::size_t person = *pick;
        sendOthersAway(world, person);
        const Vec2 at = world.pedestrianPosition(person);
        const Vec2 way = facingOf(world, person);
        // A parked car stands on their sidewalk, nose toward them, with its
        // bumper 3 m ahead of them.
        std::optional<std::size_t> car;
        for (std::size_t i = 0; i < world.carCount() && !car; ++i) {
            if (!world.carIsTraffic(i)) {
                car = i;
            }
        }
        REQUIRE(car);
        const float toCar = kPedestrianRadius + 3.0F + kCarHalfSize.x;
        const Vec2 carAt{at.x + (way.x * toCar), at.y + (way.y * toCar)};
        world.placeCar(*car, carAt, std::atan2(-way.y, -way.x));
        REQUIRE_FALSE(world.carTouchesSolid({carAt, kCarHalfSize, world.carHeading(*car)}));
        InputState input;
        if (playerPushes) {
            // The player walks after the person, into their back. At 40 %
            // of a walk (2.8 m/s), the player is no threat (kPlayerThreatSpeed),
            // so the person does not step aside.
            world.placePlayer({at.x - (way.x * 1.2F), at.y - (way.y * 1.2F)});
            input.move = {way.x * 0.4F, way.y * 0.4F};
        } else {
            // The player stands still at the car's nose, so the person walks
            // into the player's back.
            const float toPlayer = toCar - kCarHalfSize.x - kPlayerRadius - 0.002F;
            world.placePlayer({at.x + (way.x * toPlayer), at.y + (way.y * toPlayer)});
        }
        // Both press on the car at once: one touches it, and the other
        // touches them. Box2D keeps two touching bodies a hair apart. 1 cm
        // is a touch.
        const auto touchesCar = [&](Vec2 center, float radius) {
            return gapToCar(world, *car, center) <= radius + 0.01F;
        };
        const auto touch = [](Vec2 a, float ra, Vec2 b, float rb) {
            return distanceBetween(a, b) <= ra + rb + 0.01F;
        };
        int pressSteps = 0;
        for (int step = 0; step < 5 * kSimHz; ++step) {
            const std::vector<std::string> broken = stepQuiet(world, input);
            CAPTURE(step);
            CAPTURE(broken);
            REQUIRE(broken.empty());
            const Vec2 them = world.pedestrianPosition(person);
            const Vec2 player = world.playerPosition();
            const bool touching = touch(them, kPedestrianRadius, player, kPlayerRadius);
            const bool pressed = playerPushes ? touchesCar(them, kPedestrianRadius)
                                              : touchesCar(player, kPlayerRadius);
            if (touching && pressed) {
                ++pressSteps;
            }
        }
        // They press for nearly 3 s. Then the person gives up and turns
        // back (kStuckSeconds). Before the fix for #239, the car moved 4.1 m
        // with the player behind, and 0.47 m with the person behind.
        const float moved = distanceBetween(carAt, world.carPosition(*car));
        MESSAGE("pressed for " << pressSteps << " steps, the car moved " << moved << " m");
        CHECK(pressSteps > 5 * kSimHz / 2);
        CHECK(moved < 0.01F);
    }
}

TEST_CASE("people within 30 m of the shooter or 10 m of the hit hear a shot, and nobody else") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Pedestrians people(physics, gridNetwork(map), map.city.boundsMin);
    const Vec2 shooter{0.0F, 0.0F};
    stepAlone(people, physics, shooter);
    REQUIRE(people.activeCount() == kMaxPedestrians);
    // Six people in a row to the east of the shooter, and everyone else far
    // away. A shot hits something 45 m away.
    const Vec2 hit{45.0F, 0.0F};
    const std::array<float, 6> distances{5.0F, 29.9F, 30.1F, 34.9F, 35.1F, 54.9F};
    for (std::size_t i = 0; i < people.count(); ++i) {
        people.place(physics, i,
                     i < distances.size() ? Vec2{distances.at(i), 0.0F} : Vec2{0.0F, 56.0F});
    }
    const auto whoFlees = [&people] {
        std::vector<std::size_t> list;
        for (std::size_t i = 0; i < people.count(); ++i) {
            if (people.flees(i)) {
                list.push_back(i);
            }
        }
        return list;
    };
    SUBCASE("a shot that hit something") {
        people.hearShot(shooter, hit);
        CHECK(whoFlees().empty()); // the brains hear of it in the next step
        stepAlone(people, physics, shooter);
        CHECK(whoFlees() == std::vector<std::size_t>{0, 1, 4, 5});
        // The person at 35.1 m stands between the shooter and the hit. They
        // run away from the shooter, past the place of the hit.
        for (int step = 0; step < 8 * kSimHz; ++step) {
            people.hearShot(shooter, hit);
            stepAlone(people, physics, shooter);
        }
        CHECK(people.position(4).x > hit.x);
    }
    SUBCASE("a shot that hit nothing") {
        people.hearShot(shooter, std::nullopt);
        stepAlone(people, physics, shooter);
        CHECK(whoFlees() == std::vector<std::size_t>{0, 1});
        // They heard it once. So they calm down after kFleeSeconds.
        for (int step = 0; step <= static_cast<int>(kFleeSeconds * kSimHz); ++step) {
            stepAlone(people, physics, shooter);
        }
        CHECK(whoFlees().empty());
    }
    SUBCASE("a new person in the slot of someone who heard a shot and died") {
        people.hearShot(shooter, std::nullopt);
        stepAlone(people, physics, shooter);
        REQUIRE(people.flees(0));
        people.hearShot(shooter, std::nullopt); // and one more, which the brain never hears
        people.harm(0, kMaxHealth, HarmedBy::Player);
        people.kill(physics, 0);
        CHECK(people.kills() == 1);
        CHECK_FALSE(people.flees(0)); // the slot is free, so nobody runs
        people.kill(physics, 0);      // the slot is free already: nothing happens
        CHECK(people.kills() == 1);
        for (int step = 0; step < 10 && !people.active(0); ++step) {
            stepAlone(people, physics, shooter);
        }
        REQUIRE(people.active(0));
        CHECK_FALSE(people.flees(0));
        CHECK(people.health(0).points == kMaxHealth);
    }
    SUBCASE("no shot") {
        stepAlone(people, physics, shooter);
        CHECK(whoFlees().empty());
    }
}

TEST_CASE("in a world, a hit 38 m away scares the people next to it, and a miss does not") {
    bool hits = false;
    SUBCASE("a car stops the shot") {
        hits = true;
    }
    SUBCASE("the shot flies its whole range") {
    }
    World world(gridCity());
    world.giveWeapon(kAmmoPack);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    // The player shoots north along the street x = 0. A car stands across it,
    // or beside it.
    const std::size_t person = activePeople(world).front();
    sendOthersAway(world, person);
    const Vec2 player{0.0F, 50.0F};
    world.placePlayer(player);
    std::size_t car = 0;
    while (world.carIsTraffic(car)) {
        ++car;
    }
    world.placeCar(car, {hits ? 0.0F : 8.0F, player.y + 38.0F + kCarHalfSize.y}, 0.0F);
    const Vec2 beside{-5.0F, player.y + 38.0F};
    InputState fire;
    fire.fire = true;
    fire.aimPoint = Vec2{0.0F, player.y + 30.0F};
    for (int step = 0; step < 30 && world.shotsFired() == 0; ++step) {
        world.placePedestrian(person, beside);
        REQUIRE_FALSE(world.pedestrianFlees(person));
        world.update(fire);
    }
    REQUIRE(world.shotsFired() == 1);
    REQUIRE(world.shots().back().target == (hits ? ShotTarget::Car : ShotTarget::Nothing));
    world.update(InputState{});
    CHECK(world.pedestrianFlees(person) == hits);
}

TEST_CASE("the player shoots for 10 s: people near run away, with clean invariants") {
    const CityMap map = gridCity();
    World world(map);
    world.giveWeapon(kMaxAmmo);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const Vec2 shooter = world.playerPosition();
    std::vector<std::size_t> near;
    for (const std::size_t i : activePeople(world)) {
        if (distanceBetween(world.pedestrianPosition(i), shooter) < 20.0F) {
            near.push_back(i);
        }
    }
    REQUIRE_FALSE(near.empty());
    InputState fire;
    fire.fire = true; // the way the player faces: along the street, to the east
    float fastest = 0.0F;
    for (int step = 0; step < 10 * kSimHz; ++step) {
        const std::vector<std::string> broken = stepQuiet(world, fire);
        CAPTURE(step);
        CAPTURE(broken);
        REQUIRE(broken.empty());
        for (const std::size_t i : activePeople(world)) {
            if (world.pedestrianFlees(i)) {
                fastest = std::max(fastest, distanceBetween(world.previousPedestrianPosition(i),
                                                            world.pedestrianPosition(i)) /
                                                kStep);
            }
        }
    }
    CHECK(world.shotsFired() == 100);
    CHECK(fastest > kFleeSpeed - 0.1F);
    for (const std::size_t i : near) {
        CAPTURE(i);
        CHECK(distanceBetween(world.pedestrianPosition(i), shooter) > 30.0F);
    }
}

TEST_CASE("shots that nobody hears do not change what the people and the traffic do") {
    const CityMap map = gridCity();
    World quiet(map);
    World loud(map);
    loud.giveWeapon(kMaxAmmo);
    // The middle of the empty block. The closest sidewalk is 46 m away.
    const Vec2 middle{kEmptyBlock.x + (kBlock / 2.0F), kEmptyBlock.y + (kBlock / 2.0F)};
    quiet.placePlayer(middle);
    loud.placePlayer(middle);
    InputState fire;
    fire.fire = true;
    fire.aimPoint = Vec2{middle.x + 10.0F, middle.y + 10.0F}; // toward a far corner of the block
    for (int i = 0; i < 5 * kSimHz; ++i) {
        quiet.update({});
        loud.update(fire);
    }
    CHECK(loud.shotsFired() > 40);
    REQUIRE(quiet.activePedestrianCount() > 0);
    REQUIRE(quiet.activeTrafficCount() > 0);
    // Exact == on purpose: the same numbers, bit for bit.
    for (std::size_t i = 0; i < quiet.pedestrianCount(); ++i) {
        CAPTURE(i);
        CHECK(quiet.pedestrianActive(i) == loud.pedestrianActive(i));
        CHECK(quiet.pedestrianPosition(i).x == loud.pedestrianPosition(i).x);
        CHECK(quiet.pedestrianPosition(i).y == loud.pedestrianPosition(i).y);
    }
    for (std::size_t i = 0; i < quiet.carCount(); ++i) {
        CAPTURE(i);
        CHECK(quiet.carActive(i) == loud.carActive(i));
        CHECK(quiet.carPosition(i).x == loud.carPosition(i).x);
        CHECK(quiet.carPosition(i).y == loud.carPosition(i).y);
    }
}

TEST_CASE("after 30 deaths the list of the fallen is full, and new people appear out of view") {
    const CityMap map = gridCity();
    World world(map);
    REQUIRE(stepQuiet(world, InputState{}).empty());
    const SpawnRing ring = pedestrianRing(world.cameraDistance());
    const Vec2 camera = world.cameraFocus();
    std::vector<bool> wasActive(world.pedestrianCount(), true);
    // One step. The invariants also count the bodies. Then look where the new
    // people stand.
    const auto stepAndLook = [&] {
        for (std::size_t i = 0; i < wasActive.size(); ++i) {
            wasActive[i] = world.pedestrianActive(i);
        }
        const std::vector<std::string> broken = stepQuiet(world, InputState{});
        CAPTURE(broken);
        REQUIRE(broken.empty());
        for (const std::size_t i : activePeople(world)) {
            if (!wasActive[i]) {
                const float distance = distanceBetween(world.pedestrianPosition(i), camera);
                CHECK(distance >= ring.inner - 0.5F);
                CHECK(distance <= ring.outer + 0.5F);
                CHECK(world.pedestrianHealth(i).points == kMaxHealth);
                CHECK_FALSE(world.pedestrianFlees(i));
            }
        }
    };
    for (int n = 0; n < 10; ++n) {
        // Three people at once, on the open street north of the player.
        const std::vector<std::size_t> people = activePeople(world);
        for (std::size_t k = 0; k < 3; ++k) {
            world.placePedestrian(
                people[k], {static_cast<float>(2 * k) - 2.0F, 8.0F + static_cast<float>(2 * n)});
            world.setPedestrianHealth(people[k], Health{.points = 0.0F});
        }
        stepAndLook();
        for (std::size_t k = 0; k < 3; ++k) {
            CHECK_FALSE(world.pedestrianActive(people[k]));
        }
    }
    CHECK(world.kills() == 30);
    CHECK(world.fallen().size() == kMaxFallen);
    for (int step = 0; step < kSimHz; ++step) {
        stepAndLook();
    }
    CHECK(world.activePedestrianCount() == kMaxPedestrians); // the pool is full again
    CHECK(world.fallen().size() == kMaxFallen);

    // Nobody sees them any more once the player is far away.
    world.placePlayer({300.0F, 0.0F});
    REQUIRE(stepQuiet(world, InputState{}).empty());
    CHECK(world.fallen().empty());
    CHECK(world.kills() == 30);
}
