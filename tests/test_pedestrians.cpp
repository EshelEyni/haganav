#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/spawn_ring.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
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

// One step of a Pedestrians pool on its own, with nothing else in the way.
void stepAlone(Pedestrians& people, PhysicsWorld& physics, Vec2 center) {
    people.beforeStep(
        physics, SpawnView{center, kCameraStartDistance},
        [](Vec2 /*center*/, float /*radius*/) { return false; },
        [](std::span<const Vec2> /*centers*/, std::span<Vec2> /*velocities*/) {}, kStep);
    physics.step(kStep);
    people.afterStep(physics, kStep);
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
    CHECK(runChecked(world, InputState{}, 20 * kSimHz).empty());
    CHECK(world.activePedestrianCount() == kMaxPedestrians);
    for (const std::size_t i : activePeople(world)) {
        CAPTURE(i);
        // An AI car keeps a gap to what is ahead of it (#197). So it may
        // stand still on a crossing: in a queue, or in a jam at a junction,
        // until AI cars take turns there (#199). People do not look out for
        // cars yet (#198), so a person who crosses there walks into its side
        // and stays.
        if (world.pedestrianState(i) == WalkerState::Cross &&
            world.touchesCar(world.pedestrianPosition(i), kPedestrianRadius + 0.05F)) {
            continue;
        }
        // Everyone else is on the move: their legs swing, and they moved one
        // step's worth of walking (1.3 to 1.9 m/s, a little more on bends).
        CHECK(world.pedestrianWalk(i).stride > 0.0F);
        const float moved =
            distanceBetween(world.previousPedestrianPosition(i), world.pedestrianPosition(i));
        CHECK(moved > 1.0F * kStep);
        CHECK(moved < kPedestrianRunSpeed * kStep);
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

TEST_CASE("the player pushes a pedestrian off the sidewalk, and they walk back") {
    const CityMap map = gridCity();
    const WalkNetwork network = gridNetwork(map);
    World world(map);
    world.update(InputState{});
    // A person on a straight sidewalk, well away from the junctions.
    const auto midBlock = [](float v) {
        const float fromStreet = std::abs(std::remainder(v, kBlock));
        return fromStreet > 20.0F && fromStreet < 40.0F;
    };
    std::optional<std::size_t> pick;
    for (const std::size_t i : activePeople(world)) {
        const Vec2 at = world.pedestrianPosition(i);
        if (world.pedestrianState(i) == WalkerState::Walk && (midBlock(at.x) || midBlock(at.y))) {
            pick = i;
            break;
        }
    }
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

    // The player runs into the person and keeps after them, until they are
    // 1.5 m off the line. The person walks on along their line all the
    // while, so the player aims at their center in every step.
    float farthest = 0.0F;
    for (int step = 0; step < 2 * kSimHz && farthest < 1.5F; ++step) {
        const Vec2 now = world.pedestrianPosition(person);
        const Vec2 player = world.playerPosition();
        const Vec2 aim{now.x - player.x, now.y - player.y};
        const float length = std::hypot(aim.x, aim.y);
        InputState shove;
        shove.move = {aim.x / length, aim.y / length};
        shove.run = true;
        world.update(shove);
        REQUIRE(world.checkInvariants().empty());
        farthest = std::max(farthest, offNetwork(network, world.pedestrianPosition(person)));
    }
    CHECK(farthest >= 1.5F);

    // The player goes back the way it came, out of the person's way. The
    // person walks back to the network, and on along it.
    InputState back;
    back.move = {-out.x, -out.y};
    REQUIRE(runChecked(world, back, kSimHz / 2).empty());
    CHECK(runChecked(world, InputState{}, 6 * kSimHz).empty());
    CHECK(world.pedestrianActive(person));
    CHECK(world.pedestrianState(person) == WalkerState::Walk);
    CHECK(offNetwork(network, world.pedestrianPosition(person)) <= kKeepRight + 0.05F);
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

TEST_CASE("the player's car hits a group of pedestrians at 30 m/s with no overlap") {
    World world(gridCity());
    world.update(InputState{});
    // The parked car closest to the start stands on the primary road at
    // y = 0. The player gets in.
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

    // The car drives east at top speed, in the lane south of the center
    // line. Five people stand 15 m ahead of it in a tight group.
    world.placeCar(*car, {-40.0F, -2.0F}, 0.0F, {kCarTopSpeed, 0.0F});
    const std::vector<std::size_t> people = activePeople(world);
    REQUIRE(people.size() >= 5);
    const std::vector<Vec2> group{
        {-25.0F, -2.0F}, {-25.0F, -2.7F}, {-25.0F, -1.3F}, {-24.3F, -2.35F}, {-24.3F, -1.65F}};
    for (std::size_t k = 0; k < group.size(); ++k) {
        world.placePedestrian(people[k], group[k]);
    }

    // Full throttle for 2 s: the car hits the group and pushes on into it.
    InputState gas;
    gas.drive.throttle = 1.0F;
    CHECK(runChecked(world, gas, 2 * kSimHz).empty());
    // The car really hit them: it pushed on into the spot where they stood.
    // It slows down hard on the way. Each person's brain sets their
    // velocity again in every step, so a person soaks up the car's push.
    // #198 changes what a hit does.
    CHECK(world.carPosition(*car).x > group.front().x);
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
