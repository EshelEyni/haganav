// The two patrols that drive near the player, and what they see (#423). What a
// patrol does in the traffic is tested in test_traffic_police.cpp.

#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/headless.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/physics_world.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/police/orders.hpp"
#include "core/police/police_cars.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/traffic.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

using Messages = std::vector<std::string>;

// The test city: streets every 100 m, from -200 to 200 both ways, with a
// building in each block. The block from (100, 100) to (200, 200) is empty. The
// street at y = 0 is wide, so cars park there.
constexpr float kBlock = 100.0F;
constexpr int kLines = 5;
constexpr float kHalf = 200.0F;
constexpr float kSetback = 12.0F; // from a street's center line to a building
constexpr Vec2 kInEmptyBlock{150.0F, 150.0F};

// A place on a sidewalk, west of the building from (12, -88) to (88, -12).
constexpr Vec2 kWestOfHouse{5.0F, -50.0F};
// Both are on the next street, about 50 m away. From the first one, the way to
// kWestOfHouse is free. The corner of the building is in front of the second.
constexpr Vec2 kFreeView{5.0F, -100.0F};
constexpr Vec2 kAroundCorner{30.0F, -98.5F};

// A cap for policeSee() that is farther than any police car sees.
constexpr float kNoCap = 1000.0F;

float lineAt(int k) {
    return -kHalf + (static_cast<float>(k) * kBlock);
}

CityMap gridCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kHalf - 50.0F, -kHalf - 50.0F};
    map.city.boundsMax = {kHalf + 50.0F, kHalf + 50.0F};
    const auto node = [](int i, int j) { return static_cast<std::size_t>((i * kLines) + j); };
    for (int i = 0; i < kLines; ++i) {
        for (int j = 0; j < kLines; ++j) {
            map.graph.nodes.push_back({lineAt(i), lineAt(j)});
        }
    }
    // Street k runs east-west, and then street k runs north-south.
    for (const bool eastWest : {true, false}) {
        for (int k = 0; k < kLines; ++k) {
            const bool wide = eastWest && lineAt(k) == 0.0F;
            Road road;
            road.kind = wide ? "primary" : "residential";
            road.drivable = true;
            road.width = wide ? 12.0F : 6.0F;
            for (int n = 0; n < kLines; ++n) {
                const std::size_t here = eastWest ? node(n, k) : node(k, n);
                road.points.push_back(map.graph.nodes[here]);
                if (n > 0) {
                    const std::size_t before = eastWest ? node(n - 1, k) : node(k, n - 1);
                    map.graph.edges.push_back({before, here, kBlock, map.roads.size()});
                    map.graph.edges.push_back({here, before, kBlock, map.roads.size()});
                }
            }
            map.roads.push_back(std::move(road));
        }
    }
    for (int i = 0; i + 1 < kLines; ++i) {
        for (int j = 0; j + 1 < kLines; ++j) {
            if (i + 2 == kLines && j + 2 == kLines) {
                continue; // the empty block
            }
            MapBuilding house;
            house.height = 9.0F;
            const Vec2 low{lineAt(i) + kSetback, lineAt(j) + kSetback};
            const Vec2 high{lineAt(i + 1) - kSetback, lineAt(j + 1) - kSetback};
            house.footprint = {low, {high.x, low.y}, high, {low.x, high.y}};
            map.buildings.push_back(std::move(house));
        }
    }
    return map;
}

// Runs `count` steps and checks every rule after each one.
void step(World& world, int count = 1, const InputState& input = {}) {
    for (int i = 0; i < count; ++i) {
        world.update(input);
        REQUIRE(world.checkInvariants() == Messages{});
    }
}

// The police cars, active or not. The last one is never a patrol in these tests:
// a new patrol takes the first free slot.
std::vector<std::size_t> policeCars(const World& world) {
    std::vector<std::size_t> cars;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsPolice(i)) {
            cars.push_back(i);
        }
    }
    return cars;
}

std::vector<std::size_t> patrols(const World& world) {
    std::vector<std::size_t> cars = policeCars(world);
    std::erase_if(cars, [&world](std::size_t i) { return !world.carActive(i); });
    return cars;
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

TurnedBox carBox(const World& world, std::size_t i) {
    return {world.carPosition(i), kCarHalfSize, world.carHeading(i)};
}

// Steps until both patrols are there.
void waitForPatrols(World& world) {
    for (int i = 0; world.activePoliceCount() < kPolicePatrols; ++i) {
        REQUIRE(i < 5 * kSimHz);
        step(world);
    }
}

// Every rule for the place of a patrol that came in the last step.
void checkNewPatrol(const World& world, std::size_t patrol) {
    // Everybody moved a little in that step.
    constexpr float kOneStep = 0.3F;
    const Vec2 at = world.carPosition(patrol);
    const float distance = distanceBetween(at, world.cameraFocus());
    const SpawnRing ring = trafficRing(world.cameraDistance());
    CHECK(distance > viewRadius(world.cameraDistance()) + (2.0F * kCarHalfSize.x));
    CHECK(distance > ring.inner - kOneStep);
    CHECK(distance < ring.outer + kOneStep);
    CHECK_FALSE(world.carTouchesSolid(carBox(world, patrol)));
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        if (world.pedestrianActive(i)) {
            CHECK(distanceBetween(at, world.pedestrianPosition(i)) >
                  kTrafficSpawnPersonGap - kOneStep);
        }
    }
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (i == patrol || !world.carActive(i)) {
            continue;
        }
        CHECK_FALSE(boxTouchesBox(carBox(world, patrol), carBox(world, i)));
        if (!world.carIsParked(i)) {
            CHECK(distanceBetween(at, world.carPosition(i)) > kTrafficSpawnCarGap - kOneStep);
        }
    }
}

InputState pressFire() {
    InputState input;
    input.fire = true; // with no aim, the gun fires the way the player faces
    return input;
}

} // namespace

// --- When patrols come and go -------------------------------------------------------

TEST_CASE("two patrols drive near the player, and each one appears where a new AI car may") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    int appeared = 0;
    for (int round = 0; round < 60; ++round) {
        CAPTURE(round);
        std::vector<std::size_t> before = patrols(world);
        for (int i = 0; world.activePoliceCount() < kPolicePatrols; ++i) {
            REQUIRE(i < 5 * kSimHz);
            step(world);
            const std::vector<std::size_t> now = patrols(world);
            for (const std::size_t patrol : now) {
                if (std::ranges::find(before, patrol) == before.end()) {
                    checkNewPatrol(world, patrol);
                    ++appeared;
                }
            }
            before = now;
        }
        // There are never more than two. They leave, and two new ones come.
        step(world, 10);
        CHECK(world.activePoliceCount() == kPolicePatrols);
        for (const std::size_t patrol : patrols(world)) {
            world.deactivateCar(patrol);
        }
    }
    CHECK(appeared == 120);
}

TEST_CASE("patrols drive on, and follow the player when they get too far away") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    waitForPatrols(world);
    const std::size_t patrol = patrols(world).front();
    const Vec2 start = world.carPosition(patrol);
    float farthest = 0.0F;
    for (int i = 0; i < 10 * kSimHz && world.carActive(patrol); ++i) {
        step(world);
        farthest = std::max(farthest, distanceBetween(start, world.carPosition(patrol)));
    }
    CHECK(farthest > 20.0F);

    const Vec2 farAway{-190.0F, -150.0F};
    world.placePlayer(farAway);
    step(world); // the old ones leave at once
    waitForPatrols(world);
    for (const std::size_t i : patrols(world)) {
        CHECK(distanceBetween(world.carPosition(i), farAway) <
              trafficRing(world.cameraDistance()).despawn + 1.0F);
    }
}

TEST_CASE("a new patrol comes only while nobody looks for the player") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    world.startWanted(1);
    step(world, 2 * kSimHz);
    REQUIRE(world.wanted().phase == ChasePhase::Search);
    CHECK(world.activePoliceCount() == 0);
    world.setWanted({});
    world.setCrimeLog({});
    waitForPatrols(world);
}

TEST_CASE("the test scene has no police") {
    World world;
    step(world, kSimHz);
    CHECK(world.activePoliceCount() == 0);
    CHECK_FALSE(world.policeSee(world.playerPosition(), 1000.0F));
}

TEST_CASE("a new patrol takes no random number from the traffic") {
    const CityMap map = gridCity();
    // The places of the AI cars after the first fill, with `tries` patrols that
    // came and went before it.
    const auto firstFill = [&map](int tries) {
        PhysicsWorld physics;
        Cars cars;
        cars.addTrafficPool(physics, kMaxTrafficCars, map.city.boundsMin);
        Traffic traffic(map, std::vector<ParkedCar>{}, cars.trafficCars());
        cars.addPolicePool(physics, 1, map.city.boundsMin);
        traffic.addPoliceSlots(cars.policeCars());
        const std::size_t police = cars.policeCars().front();
        const SpawnView view{.center = kInEmptyBlock, .cameraDistance = 45.0F};
        TrafficSurroundings around;
        around.player.position = kInEmptyBlock;
        const auto noSolids = [](const TurnedBox&) { return false; };
        Mulberry32 random{kPoliceCarSeed};
        for (int i = 0; i < tries; ++i) {
            REQUIRE(traffic.addPatrol(physics, cars, police, view, around, noSolids, random));
            CHECK(traffic.drives(police));
            // It is there already, so it cannot come again.
            CHECK_FALSE(traffic.addPatrol(physics, cars, police, view, around, noSolids, random));
            cars.deactivate(physics, police);
        }
        // An AI car's slot is not for a patrol.
        CHECK_FALSE(traffic.addPatrol(physics, cars, 0, view, around, noSolids, random));
        std::vector<Cars::Driver> drivers;
        traffic.beforeStep(physics, cars, view, around, noSolids, drivers);
        std::vector<float> places;
        for (const std::size_t car : cars.trafficCars()) {
            REQUIRE(cars.active(car));
            places.push_back(cars.position(car).x);
            places.push_back(cars.position(car).y);
        }
        return places;
    };
    CHECK(firstFill(3) == firstFill(0));
}

TEST_CASE("a new patrol never stands on a person, a car or a solid") {
    const CityMap map = gridCity();
    PhysicsWorld physics;
    Cars cars;
    // In the lanes of the street at y = 100, a car that nobody drives stands
    // every 15 m.
    std::vector<ParkedCar> loose;
    for (float x = 0.0F; x <= kHalf; x += 15.0F) {
        loose.push_back({.center = {x, 98.5F}});
        loose.push_back({.center = {x, 101.5F}});
    }
    cars.add(physics, loose);
    cars.addTrafficPool(physics, 1, map.city.boundsMin);
    // The lanes do not know of the cars. Only the test for a new car does.
    Traffic traffic(map, std::vector<ParkedCar>{}, cars.trafficCars());
    cars.addPolicePool(physics, 1, map.city.boundsMin);
    traffic.addPoliceSlots(cars.policeCars());
    const std::size_t police = cars.policeCars().front();
    TrafficSurroundings around;
    around.player.position = kInEmptyBlock;
    // On the street at x = 100, a person stands every 20 m.
    for (float y = 0.0F; y <= kHalf; y += 20.0F) {
        around.pedestrians.push_back({.position = {100.0F, y}});
    }
    // Everything south of y = 40 is solid.
    const auto solid = [](const TurnedBox& box) { return box.center.y < 40.0F; };
    const SpawnView view{.center = kInEmptyBlock, .cameraDistance = 45.0F};
    Mulberry32 random{kPoliceCarSeed};
    int amongCars = 0;
    int amongPeople = 0;
    for (int i = 0; i < 3000; ++i) {
        if (!traffic.addPatrol(physics, cars, police, view, around, solid, random)) {
            continue;
        }
        const Vec2 at = cars.position(police);
        const TurnedBox box{at, kCarHalfSize, cars.heading(police)};
        CHECK_FALSE(solid(box));
        for (std::size_t k = 0; k < loose.size(); ++k) {
            CHECK_FALSE(boxTouchesBox(box, {cars.position(k), kCarHalfSize, cars.heading(k)}));
        }
        for (const TrafficPerson& person : around.pedestrians) {
            CHECK(distanceBetween(at, person.position) > kTrafficSpawnPersonGap);
        }
        amongCars += std::abs(at.y - 100.0F) < 3.0F ? 1 : 0;
        amongPeople += std::abs(at.x - 100.0F) < 3.0F ? 1 : 0;
        cars.deactivate(physics, police);
    }
    // It did find the free places between them.
    CHECK(amongCars > 0);
    CHECK(amongPeople > 0);
}

// --- The checks hold for a patrol -----------------------------------------------------

TEST_CASE("the checks for AI cars also report a patrol") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    waitForPatrols(world);
    const std::size_t patrol = patrols(world).front();
    const std::string name = "AI car " + std::to_string(patrol);
    const Vec2 at = world.carPosition(patrol);
    const float heading = world.carHeading(patrol);

    SUBCASE("off its lane") {
        // 2 m to the left, into the other lane.
        world.placeCar(patrol,
                       {at.x - (2.0F * std::sin(heading)), at.y + (2.0F * std::cos(heading))},
                       heading);
        world.update({});
        const Messages broken = world.checkInvariants();
        CHECK(std::ranges::find(broken, name + " left its lane") != broken.end());
    }
    SUBCASE("too far away") {
        world.placeCar(patrol, {-200.0F, -200.0F}, 0.0F);
        CHECK(world.checkInvariants() == Messages{name + " is past the despawn ring"});
        step(world); // it leaves, as an AI car does
        CHECK_FALSE(world.carActive(patrol));
    }
    SUBCASE("in a crash") {
        // An AI car right behind it, so close that the two touch.
        std::size_t other = 0;
        while (!world.carIsTraffic(other) || !world.carActive(other)) {
            ++other;
        }
        const float behind = (2.0F * kCarHalfSize.x) + 0.004F;
        world.placeCar(patrol, at, heading);
        world.placeCar(other,
                       {at.x - (behind * std::cos(heading)), at.y - (behind * std::sin(heading))},
                       heading);
        world.update({});
        const Messages broken = world.checkInvariants();
        CHECK(std::ranges::find(broken, "AI cars " + std::to_string(other) + " and " +
                                            std::to_string(patrol) + " crashed") != broken.end());
    }
    SUBCASE("a police car that no agent drives has no lane and no ring") {
        world.activateCar(policeCars(world).back(), {-200.0F, -200.0F}, 0.0F, 0);
        step(world, 10);
        CHECK(world.activePoliceCount() == kPolicePatrols + 1);
    }
}

// --- What the police see --------------------------------------------------------------

TEST_CASE("a police car sees 60 m far, not through a wall, and not past the cap") {
    World world(gridCity());
    const std::size_t police = policeCars(world).back();
    CHECK_FALSE(world.policeSee(kInEmptyBlock, kNoCap)); // the car is not in the streets
    const auto seesFrom = [&](Vec2 place, Vec2 point, float cap = kNoCap) {
        world.activateCar(police, place, 0.0F, 0);
        return world.policeSee(point, cap);
    };
    CHECK(seesFrom({kInEmptyBlock.x - 59.0F, kInEmptyBlock.y}, kInEmptyBlock));
    CHECK_FALSE(seesFrom({kInEmptyBlock.x - 61.0F, kInEmptyBlock.y}, kInEmptyBlock));
    CHECK(seesFrom({kInEmptyBlock.x - 14.0F, kInEmptyBlock.y}, kInEmptyBlock, 15.0F));
    CHECK_FALSE(seesFrom({kInEmptyBlock.x - 16.0F, kInEmptyBlock.y}, kInEmptyBlock, 15.0F));
    CHECK(seesFrom(kFreeView, kWestOfHouse));
    CHECK_FALSE(seesFrom(kAroundCorner, kWestOfHouse));
}

TEST_CASE("a shot in front of a police car gives level 1 in the same step") {
    World world(gridCity());
    world.placePlayer(kWestOfHouse);
    world.giveWeapon(kAmmoPack);
    bool seen = false;
    SUBCASE("in front of it") {
        seen = true;
    }
    SUBCASE("around the corner") {
    }
    world.activateCar(policeCars(world).back(), seen ? kFreeView : kAroundCorner, 0.0F, 0);
    step(world, 1, pressFire());
    REQUIRE(world.shotsFired() == 1);
    CHECK(world.wanted().level() == (seen ? 1 : 0));
    // They still see the player, so it is a chase at once.
    CHECK(world.wanted().phase == (seen ? ChasePhase::Chase : ChasePhase::None));
    CHECK(world.crimeLog().count(CrimeFate::Seen) == (seen ? 1 : 0));
    CHECK(world.calls().all().empty() == seen); // people saw it in both cases
}

TEST_CASE("a theft counts only in front of a police car") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    std::optional<Vec2> police;
    SUBCASE("in front of it") {
        police = Vec2{kInEmptyBlock.x - 20.0F, kInEmptyBlock.y};
    }
    SUBCASE("with nobody there") {
    }
    REQUIRE(world.parkedCarCount() > 0);
    world.placeCar(0, {kInEmptyBlock.x + 2.0F, kInEmptyBlock.y}, 0.0F);
    if (police) {
        world.activateCar(policeCars(world).back(), *police, 0.0F, 0);
    }
    InputState pressE;
    pressE.enterExit = true;
    step(world, 1, pressE);
    REQUIRE(world.playerCar() == 0U);
    REQUIRE(world.crimeLog().count(CrimeKind::StealCar) == 1);
    CHECK(world.wanted().level() == (police ? 1 : 0));
}

TEST_CASE("police near the last seen place start the hiding time, also behind a wall") {
    World world(gridCity());
    world.placePlayer(kWestOfHouse);
    bool near = false;
    // Both are inside or behind the building's corner, so neither sees the player.
    Vec2 place{35.0F, -98.5F}; // 57 m away
    SUBCASE("39 m away") {
        // North of the building, on the street at y = 0.
        near = true;
        place = {33.0F, 1.5F};
        world.placePlayer({5.0F, -24.0F});
    }
    SUBCASE("too far away") {
    }
    REQUIRE((distanceBetween(place, world.playerPosition()) < kSceneReach) == near);
    REQUIRE_FALSE(world.policeSee(world.playerPosition(), 1000.0F));
    world.startWanted(1);
    world.activateCar(policeCars(world).back(), place, 0.0F, 0);
    step(world);
    CHECK(world.wanted().policeArrived == near);
    CHECK(world.wanted().phase == ChasePhase::Search);
    step(world, 11 * kSimHz); // level 1 needs 10 s of hiding
    CHECK(world.chasesEscaped() == (near ? 1 : 0));
}

TEST_CASE("a shot that police see counts, though the call about the one before was stopped") {
    World world(gridCity());
    world.placePlayer(kWestOfHouse);
    world.giveWeapon(kAmmoPack);
    step(world, 1, pressFire());
    REQUIRE(world.calls().all().size() == 1);
    // Everybody on the phone dies.
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        world.setPedestrianHealth(i, {.points = 0.0F});
    }
    step(world);
    REQUIRE(world.calls().stopped() == 1);
    REQUIRE(world.wanted().level() == 0);
    world.activateCar(policeCars(world).back(), kFreeView, 0.0F, 0);
    while (world.shotsFired() < 2) {
        step(world, 1, pressFire());
    }
    REQUIRE(world.tick() < 5 * kSimHz); // inside the old repeat time
    CHECK(world.wanted().level() == 1);
}

// --- Waking up, and the counts ----------------------------------------------------------

TEST_CASE("after waking up, no police car from before is left") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    waitForPatrols(world);
    // One more stands right where the player wakes up.
    const std::size_t extra = policeCars(world).back();
    bool clinic = false;
    SUBCASE("at the clinic") {
        clinic = true;
    }
    SUBCASE("at the station") {
    }
    const Vec2 wakeSpot = clinic ? world.clinicSpots().front() : world.stationSpots().front();
    world.activateCar(extra, {wakeSpot.x + 6.0F, wakeSpot.y}, 0.0F, 0);
    if (clinic) {
        world.setPlayerHealth({.points = 0.0F});
        step(world);
        REQUIRE(world.playerDown());
    } else {
        world.arrestPlayer();
    }
    while (world.playerOut()) {
        CHECK(world.carActive(extra));
        step(world);
    }
    REQUIRE(world.lastWakeVisit());
    CHECK_FALSE(world.carActive(extra));
    // A new patrol may come in this very step. Then it is out of view.
    for (const std::size_t patrol : patrols(world)) {
        checkNewPatrol(world, patrol);
    }
    waitForPatrols(world);
}

TEST_CASE("the headless report counts the police cars and the people they kill") {
    World world(gridCity());
    world.placePlayer(kInEmptyBlock);
    step(world);
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    // A police car at 15 m/s hits somebody. That is not the player's crime.
    world.placePedestrian(person, {130.0F, 130.0F});
    world.activateCar(policeCars(world).back(), {126.0F, 130.0F}, 0.0F, 0);
    world.placeCar(policeCars(world).back(), {126.0F, 130.0F}, 0.0F, {15.0F, 0.0F});
    step(world, kSimHz);
    CHECK(world.killsBy(HarmedBy::PoliceCar) == 1);
    CHECK(world.crimeLog().total() == 0);

    World counted(gridCity());
    const HeadlessReport report = runHeadless(counted, kSimHz, {}, false);
    CHECK(report.ok);
    CHECK(report.policeCars == kPolicePatrols);
    CHECK(report.peakPoliceCars == kPolicePatrols);
    CHECK(
        toJson(report).find(R"("police_cars":2,"peak_police_cars":2,"kills_by_police_cars":0,)") !=
        std::string::npos);
}
