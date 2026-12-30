// The officers on foot as bodies in the world (#419). What an officer decides is
// tested in test_officer.cpp.

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/cash_spot.hpp"
#include "core/combat/fallen.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/headless.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/police/officer.hpp"
#include "core/police/officers.hpp"
#include "core/police/orders.hpp"
#include "core/police/wanted.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

using Messages = std::vector<std::string>;

constexpr float kNorth = std::numbers::pi_v<float> / 2.0F;

// Open ground in the middle of the ring city, far from every street.
constexpr Vec2 kYard{0.0F, 100.0F};
// The middle of its only building.
constexpr Vec2 kInHouse{-60.0F, 100.0F};

// The slot that most tests use. It is not the first one, so a mixed up index
// shows.
constexpr std::size_t kCop = 5;

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// Four streets in a ring, 400 m by 200 m, with lanes both ways for AI cars. One
// building stands in the middle.
CityMap ringCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-250.0F, -50.0F};
    map.city.boundsMax = {250.0F, 250.0F};
    map.graph.nodes = {{-200.0F, 0.0F}, {200.0F, 0.0F}, {200.0F, 200.0F}, {-200.0F, 200.0F}};
    for (std::size_t a = 0; a < map.graph.nodes.size(); ++a) {
        const std::size_t b = (a + 1) % map.graph.nodes.size();
        Road road;
        road.kind = "residential";
        road.drivable = true;
        road.width = 8.6F;
        road.points = {map.graph.nodes[a], map.graph.nodes[b]};
        const float length = distanceBetween(road.points[0], road.points[1]);
        map.graph.edges.push_back({a, b, length, map.roads.size()});
        map.graph.edges.push_back({b, a, length, map.roads.size()});
        map.roads.push_back(std::move(road));
    }
    MapBuilding house;
    house.height = 9.0F;
    house.footprint = {{-70.0F, 90.0F}, {-50.0F, 90.0F}, {-50.0F, 110.0F}, {-70.0F, 110.0F}};
    map.buildings.push_back(std::move(house));
    return map;
}

// Runs `count` steps and checks every rule after each one.
void step(World& world, int count = 1, const InputState& input = {}) {
    for (int i = 0; i < count; ++i) {
        world.update(input);
        REQUIRE(world.checkInvariants() == Messages{});
    }
}

InputState walk(Vec2 way, bool run = false) {
    InputState input;
    input.move = way;
    input.run = run;
    return input;
}

// Both pedals: the car stops and stays put.
InputState brakes() {
    InputState input;
    input.drive = DriveInput{.throttle = 1.0F, .brake = 1.0F};
    return input;
}

InputState fireAt(Vec2 point) {
    InputState input;
    input.fire = true;
    input.aimPoint = point;
    return input;
}

Vec2 officerAt(const World& world, std::size_t slot = kCop) {
    REQUIRE(world.officers());
    return world.officers()->position(slot);
}

// Fires one shot at `point`.
void shootOnce(World& world, Vec2 point) {
    const std::uint64_t before = world.shotsFired();
    for (int i = 0; world.shotsFired() == before; ++i) {
        REQUIRE(i < kSimHz);
        step(world, 1, fireAt(point));
    }
}

OfficerState stateOf(const World& world, std::size_t slot = kCop) {
    REQUIRE(world.officers());
    return world.officers()->state(slot);
}

// The police know where the player is, for the next step. No police can see
// anyone yet, so a test that needs a longer chase calls this in every step.
void keepChasing(World& world) {
    if (world.wanted().phase == ChasePhase::None) {
        world.startWanted(1);
    }
    Wanted wanted = world.wanted();
    wanted.phase = ChasePhase::Chase;
    wanted.unseenSteps = 0;
    world.setWanted(wanted);
}

// Puts parked car `car` at `at` with the player at the wheel.
void drive(World& world, std::size_t car, Vec2 at, float heading) {
    world.placeCar(car, at, heading);
    const float away = kCarHalfSize.y + 1.0F;
    world.placePlayer({at.x - (away * std::sin(heading)), at.y + (away * std::cos(heading))});
    InputState pressE;
    pressE.enterExit = true;
    step(world, 1, pressE);
    REQUIRE(world.playerCar() == car);
}

float speedOf(const World& world, std::size_t car) {
    return distanceBetween(world.previousCarPosition(car), world.carPosition(car)) *
           static_cast<float>(kSimHz);
}

// How deep an officer reaches into car `car`, in meters.
float depthInto(const World& world, std::size_t car, std::size_t slot = kCop) {
    const TurnedBox box{world.carPosition(car), kCarHalfSize, world.carHeading(car)};
    return kPedestrianRadius - signedDistanceToBox(officerAt(world, slot), box);
}

} // namespace

// --- The pool ---------------------------------------------------------------------------

TEST_CASE("every officer starts in the car, with no body on the street") {
    PhysicsWorld physics;
    Officers officers(physics, {1.0F, 2.0F});
    REQUIRE(officers.count() == kMaxOfficers);
    CHECK(kMaxOfficers == 32);
    CHECK(officers.activeCount() == 0);
    for (std::size_t i = 0; i < officers.count(); ++i) {
        CHECK(officers.state(i) == OfficerState::InCar);
        CHECK_FALSE(physics.enabled(officers.body(i)));
        CHECK_FALSE(officers.bodyProblem(physics, i).has_value());
    }
    CHECK_FALSE(officers.touches({1.0F, 2.0F}, 1.0F));

    officers.place(physics, kCop, {10.0F, 20.0F});
    CHECK(officers.activeCount() == 1);
    CHECK(officers.active(kCop));
    CHECK(physics.enabled(officers.body(kCop)));
    CHECK(officers.indexOf(officers.body(kCop)) == kCop);
    CHECK(officers.touches({10.5F, 20.0F}, 0.3F));
    CHECK_FALSE(officers.touches({10.5F, 20.0F}, 0.1F));
    CHECK(officers.bodyPlaces(physics).size() == 1);

    officers.removeAll(physics);
    CHECK(officers.activeCount() == 0);
    CHECK_FALSE(physics.enabled(officers.body(kCop)));
    CHECK_FALSE(officers.touches({10.0F, 20.0F}, 1.0F));
    CHECK_THROWS_AS((void)officers.position(kMaxOfficers), std::out_of_range);
}

TEST_CASE("the player's car excuses an officer for 0.5 s after it touched them") {
    PhysicsWorld physics;
    Officers officers(physics, {});
    const Vec2 at{10.0F, 20.0F};
    officers.place(physics, kCop, at);
    officers.place(physics, kCop + 1, {30.0F, 20.0F});
    const auto carBelow = [at](float gap) {
        return Pedestrians::PlayerCar{
            .box = {{at.x, at.y - kPedestrianRadius - kCarHalfSize.y - gap}, kCarHalfSize, 0.0F}};
    };
    officers.notePlayerCar(physics, carBelow(0.1F)); // too far away
    CHECK_FALSE(officers.hitByPlayer(kCop));
    officers.notePlayerCar(physics, carBelow(0.01F));
    CHECK_FALSE(officers.hitByPlayer(kCop + 1));
    for (int i = 1; i < kPlayerHitExcuseSteps; ++i) {
        officers.notePlayerCar(physics, std::nullopt);
        REQUIRE(officers.hitByPlayer(kCop));
    }
    officers.notePlayerCar(physics, std::nullopt);
    CHECK_FALSE(officers.hitByPlayer(kCop));
}

TEST_CASE("an officer who runs away from a car softens the hit") {
    // They run at 8.5 m/s, and the car comes from behind.
    struct Hit {
        float speed = 0.0F;
        bool falls = false;
        bool dies = false;
    };
    for (const Hit& hit : {Hit{.speed = 11.0F}, Hit{.speed = 12.0F, .falls = true},
                           Hit{.speed = 19.0F, .dies = true}}) {
        CAPTURE(hit.speed);
        PhysicsWorld physics;
        Officers officers(physics, {});
        officers.place(physics, kCop, {10.0F, 20.0F});
        const auto run = [&](const std::vector<CarView>& cars) {
            officers.setControl(physics, kCop, {kOfficerRunSpeed, 0.0F});
            physics.step(static_cast<float>(kSimStepSeconds));
            officers.afterStep(physics, cars, static_cast<float>(kSimStepSeconds));
        };
        run({});
        const float behind = kPedestrianRadius + kCarHalfSize.x;
        // The officer gets 14 cm ahead in the step. The car is there too.
        const float x = officers.position(kCop).x +
                        (kOfficerRunSpeed * static_cast<float>(kSimStepSeconds)) - behind;
        run({{.box = {{x, 20.0F}, kCarHalfSize, 0.0F},
              .velocity = {hit.speed, 0.0F},
              .driver = HarmedBy::AiCar}});
        CHECK(officers.knockdowns() == (hit.falls ? 1 : 0));
        CHECK(officers.knockedByPlayer() == 0);
        CHECK(isOut(officers.health(kCop)) == hit.dies);
        CHECK(officers.killedBy(kCop) == (hit.dies ? HarmedBy::AiCar : HarmedBy::Nobody));
    }
}

TEST_CASE("whoever takes the last health of an officer killed them") {
    PhysicsWorld physics;
    Officers officers(physics, {});
    officers.place(physics, kCop, {10.0F, 20.0F});
    officers.harm(kCop, 60.0F, HarmedBy::Player);
    CHECK(officers.killedBy(kCop) == HarmedBy::Nobody);
    officers.harm(kCop, 60.0F, HarmedBy::PoliceCar);
    officers.harm(kCop, 60.0F, HarmedBy::Player); // it only hits a dead officer
    CHECK(officers.killedBy(kCop) == HarmedBy::PoliceCar);
    CHECK(officers.active(kCop)); // until kill()
    officers.kill(physics, kCop);
    officers.kill(physics, kCop); // nobody is there any more
    CHECK_FALSE(officers.active(kCop));
    CHECK_FALSE(physics.enabled(officers.body(kCop)));
    CHECK(officers.kills() == 1);
    CHECK(officers.killsBy(HarmedBy::PoliceCar) == 1);
    CHECK(officers.killsBy(HarmedBy::Player) == 0);
}

TEST_CASE("an officer who runs stops at a wall") {
    // A step of the run is 14 cm long. Without the sweep (kPlayerSafetyFactor),
    // Box2D would let some of these officers end a step deep in the wall.
    PhysicsWorld physics;
    physics.addStaticBox({0.0F, 0.0F}, {0.1F, 50.0F});
    Officers officers(physics, {-60.0F, 0.0F});
    for (std::size_t i = 0; i < officers.count(); ++i) {
        const auto n = static_cast<float>(i);
        officers.place(physics, i, {-1.0F - (0.005F * n), n - 16.0F});
    }
    for (int i = 0; i < kSimHz / 2; ++i) {
        for (std::size_t k = 0; k < officers.count(); ++k) {
            officers.setControl(physics, k, {kOfficerRunSpeed, 0.0F});
        }
        physics.step(static_cast<float>(kSimStepSeconds));
        officers.afterStep(physics, {}, static_cast<float>(kSimStepSeconds));
        for (std::size_t k = 0; k < officers.count(); ++k) {
            REQUIRE(officers.position(k).x < -0.1F - kPedestrianRadius + kSolidOverlapTolerance);
        }
    }
    CHECK(officers.position(0).x > -0.1F - kPedestrianRadius - 0.03F); // it got there
}

TEST_CASE("the test scene has no officers") {
    World world;
    CHECK_FALSE(world.officers().has_value());
    CHECK(world.activeOfficerCount() == 0);
    CHECK_THROWS_AS(world.placeOfficer(0, {}), std::out_of_range);
    CHECK_THROWS_AS(world.setOfficerHealth(0, {}), std::out_of_range);
    world.startWanted(5);
    world.giveWeapon(kAmmoPack);
    step(world, kSimHz, fireAt({30.0F, 0.0F}));
    CHECK(world.shotsFired() > 5);
    CHECK(world.officersKilled() == 0);
}

TEST_CASE("a city has kMaxOfficers officers, and theirs are the last bodies") {
    World world(ringCity());
    REQUIRE(world.officers());
    CHECK(world.officers()->count() == kMaxOfficers);
    // Box2D numbers its bodies 1, 2, 3 and so on. The city's one static body
    // comes first. So a pool that is made last changes no other number.
    const std::size_t older = 1 + world.carCount() + 1 + world.pedestrianCount();
    for (std::size_t i = 0; i < kMaxOfficers; ++i) {
        CAPTURE(i);
        CHECK(static_cast<std::size_t>(world.officers()->body(i).index1) == older + i + 1);
    }
    step(world, kSimHz);
    CHECK(world.activeOfficerCount() == 0);
}

// --- On the street ----------------------------------------------------------------------

TEST_CASE("an officer who is placed anew did not run there") {
    // The AI cars and the renderer look at the place one step ago. An old one
    // would be a run across the map in a single step.
    World world(ringCity());
    world.placePlayer(kYard);
    world.placeOfficer(kCop, {kYard.x - 25.0F, kYard.y});
    for (int i = 0; i < kSimHz; ++i) {
        keepChasing(world);
        step(world);
    }
    const Officers& officers = *world.officers();
    const WalkState before = officers.walk(kCop);
    REQUIRE(before.stride > 0.0F);
    keepChasing(world);
    step(world);
    CHECK(officers.previousWalk(kCop).phase == before.phase);
    CHECK(officers.walk(kCop).phase != before.phase);
    const Vec2 there{kYard.x + 30.0F, kYard.y};
    world.placeOfficer(kCop, there);
    CHECK(distanceBetween(officers.position(kCop), there) < 0.001F);
    CHECK(distanceBetween(officers.previousPosition(kCop), there) < 0.001F);
    CHECK(officers.previousFacing(kCop) == officers.facing(kCop));
    CHECK(officers.walk(kCop).stride == 0.0F);
    CHECK(officers.previousWalk(kCop).stride == 0.0F);
}

TEST_CASE("an officer runs to a player the police see, and stands still after the chase") {
    World world(ringCity());
    world.placePlayer(kYard);
    world.placeOfficer(kCop, {kYard.x - 25.0F, kYard.y});
    step(world, kSimHz / 2);
    CHECK(distanceBetween(officerAt(world), {kYard.x - 25.0F, kYard.y}) < 0.001F);

    float fastest = 0.0F;
    for (int i = 0; i < 4 * kSimHz; ++i) {
        keepChasing(world);
        step(world);
        const Officers& officers = *world.officers();
        fastest = std::max(
            fastest, distanceBetween(officers.previousPosition(kCop), officers.position(kCop)) *
                         static_cast<float>(kSimHz));
        if (i == kSimHz) {
            CHECK(stateOf(world) == OfficerState::Chase);
            CHECK(std::abs(officers.facing(kCop)) < 0.01F); // east
            CHECK(officers.walk(kCop).stride > 0.0F);
        }
    }
    CHECK(fastest == doctest::Approx(kOfficerRunSpeed).epsilon(0.01));
    const float gap = distanceBetween(officerAt(world), world.playerPosition());
    CHECK(gap <= kOfficerStopDistance);
    CHECK(gap > kPlayerRadius + kPedestrianRadius);
    CHECK(distanceBetween(world.playerPosition(), kYard) < 0.001F); // nobody pushed them

    // A search leads to the place where the player was last seen, and no
    // farther. The player walks away meanwhile.
    Wanted wanted = world.wanted();
    wanted.phase = ChasePhase::Search;
    world.setWanted(wanted);
    step(world, 3 * kSimHz, walk({0.0F, 1.0F}));
    CHECK(distanceBetween(officerAt(world), world.wanted().lastSeen) <= kOfficerStopDistance);
    CHECK(distanceBetween(officerAt(world), world.playerPosition()) > 15.0F);
}

TEST_CASE("an officer runs around a parked car, and does not move it") {
    World world(ringCity());
    world.placePlayer(kYard);
    // The car stands across the straight way.
    world.placeCar(0, {kYard.x - 6.0F, kYard.y}, kNorth);
    world.placeOfficer(kCop, {kYard.x - 12.0F, kYard.y});
    for (int i = 0; i < 4 * kSimHz; ++i) {
        keepChasing(world);
        step(world);
    }
    CHECK(distanceBetween(officerAt(world), world.playerPosition()) <= kOfficerStopDistance);
    CHECK(distanceBetween(world.carPosition(0), {kYard.x - 6.0F, kYard.y}) < 0.001F);
}

TEST_CASE("officers cannot push a car, not even four of them") {
    // The player sits in the car with no pedal down, so nothing holds it. The
    // officers want to get to the player, and run against the car's side.
    World world(ringCity());
    drive(world, 0, kYard, kNorth);
    for (std::size_t k = 0; k < 4; ++k) {
        const auto n = static_cast<float>(k);
        // Two at the side, and two behind them.
        world.placeOfficer(kCop + k, {kYard.x - 2.0F - (k < 2 ? 0.0F : 1.0F),
                                      kYard.y - 0.5F + (k % 2 == 0 ? 0.0F : 1.0F) + (0.01F * n)});
    }
    int pressed = 0;
    for (int i = 0; i < 3 * kSimHz; ++i) {
        keepChasing(world);
        step(world);
        pressed += depthInto(world, 0) > -0.02F ? 1 : 0;
    }
    CHECK(pressed > kSimHz);
    CHECK(distanceBetween(world.carPosition(0), kYard) < 0.01F);
}

TEST_CASE("the player's limit at a car holds with officers around") {
    World world(ringCity());
    const Vec2 car{kYard.x + 5.0F, kYard.y};
    world.placeCar(0, car, kNorth);
    SUBCASE("the player walks into the car, and an officer stands beside them") {
        world.placePlayer(kYard);
        world.placeOfficer(kCop, {kYard.x, kYard.y - 5.0F});
        step(world, 3 * kSimHz, walk({1.0F, 0.0F}));
        // The officer stands still. If World took their limit for the player's,
        // the player would not walk.
        const float side = car.x - kCarHalfSize.y - kPlayerRadius;
        CHECK(world.playerPosition().x == doctest::Approx(side).epsilon(0.01));
    }
    SUBCASE("the player pushes an officer against the car") {
        world.placeOfficer(kCop, {car.x - kCarHalfSize.y - kPedestrianRadius - 0.002F, car.y});
        world.placePlayer({kYard.x + 1.0F, kYard.y});
        step(world, 3 * kSimHz, walk({1.0F, 0.0F}));
    }
    SUBCASE("an officer pushes the player against the car") {
        // The officer searches a place inside the car. The player stands
        // between the two, and leans on the car.
        world.placePlayer({car.x - kCarHalfSize.y - kPlayerRadius - 0.002F, car.y});
        world.startWanted(1);
        Wanted wanted = world.wanted();
        wanted.lastSeen = car;
        world.setWanted(wanted);
        step(world); // the orders reach an officer one step later
        world.placeOfficer(kCop, kYard);
        step(world, 2 * kSimHz);
        CHECK(distanceBetween(officerAt(world), world.playerPosition()) <
              kPlayerRadius + kPedestrianRadius + 0.05F);
    }
    CHECK(distanceBetween(world.carPosition(0), car) < 0.01F);
}

TEST_CASE("a wall does not lead an officer into a car") {
    // The player's car leans toward the house. The officer wants to get to the
    // player, and runs into the gap that closes up between the two. Box2D slides
    // them along the wall. Without the solids in World::limitPeople(), that slide
    // takes them 1 cm into the car here, and 7 cm in a run through Rosh HaAyin.
    World world(ringCity());
    const float heading = 1.7F; // almost north
    const Vec2 eastFace{kInHouse.x + 10.0F, kInHouse.y};
    const float half = (kCarHalfSize.x * std::abs(std::cos(heading))) +
                       (kCarHalfSize.y * std::abs(std::sin(heading)));
    drive(world, 0, {eastFace.x + half + 0.1F, eastFace.y}, heading - (2.0F * kNorth));
    world.placeCar(0, world.carPosition(0), heading);
    float deepest = -1.0F;
    for (int k = 0; k < 5; ++k) {
        CAPTURE(k);
        const float n = 0.01F * static_cast<float>(k);
        world.placeOfficer(kCop, {eastFace.x + 0.35F + n, eastFace.y - 3.0F - n});
        for (int i = 0; i < 5 * kSimHz / 2; ++i) {
            keepChasing(world);
            step(world);
            deepest = std::max(deepest, depthInto(world, 0));
        }
    }
    CHECK(deepest > -0.03F); // they got to the car
    CAPTURE(deepest);
    CHECK(deepest < 0.005F);
}

TEST_CASE("an AI car brakes for an officer") {
    World world(ringCity());
    world.placePlayer(kYard);
    step(world);
    const std::optional<std::size_t> car = world.startTrafficCar(0, 100.0F, 1);
    REQUIRE(car);
    step(world, 4 * kSimHz); // it picks up speed
    REQUIRE(speedOf(world, *car) > 5.0F);
    const Vec2 from = world.carPosition(*car);
    const float heading = world.carHeading(*car);
    const Vec2 spot{from.x + (25.0F * std::cos(heading)), from.y + (25.0F * std::sin(heading))};
    world.placeOfficer(kCop, spot);
    step(world, 6 * kSimHz);
    REQUIRE(world.carActive(*car));
    CHECK(speedOf(world, *car) < 0.01F);
    CHECK(distanceBetween(world.carPosition(*car), from) > 10.0F);
    CHECK(depthInto(world, *car) < -0.5F);                  // it stopped short of them
    CHECK(distanceBetween(officerAt(world), spot) < 0.01F); // and never touched them
}

TEST_CASE("a car stops at an officer's side, at any speed") {
    // The officer runs at the car. The fast one kills them, but it stops there too.
    for (const float speed : {2.0F, 9.0F, 25.0F}) {
        for (int k = 0; k < 12; ++k) {
            const float gap = 0.03F * static_cast<float>(k);
            CAPTURE(speed);
            CAPTURE(gap);
            World world(ringCity());
            drive(world, 0, kYard, 0.0F);
            const float ahead = kCarHalfSize.x + kPedestrianRadius + gap;
            world.placeOfficer(kCop, {kYard.x + ahead, kYard.y});
            keepChasing(world);
            step(world); // now the officer has orders
            world.placeOfficer(kCop, {kYard.x + ahead, kYard.y});
            world.placeCar(0, kYard, 0.0F, {speed, 0.0F});
            for (int i = 0; i < kSimHz / 2; ++i) {
                keepChasing(world);
                // This checks that the car sinks into nobody who lives. A dead
                // officer's place stays where they fell.
                step(world);
                if (world.officersKilled() > 0) {
                    CHECK(depthInto(world, 0) <= kCarOverlapTolerance);
                    break;
                }
            }
            CHECK(world.officersKilled() == (speed > kCarKillSpeed ? 1 : 0));
            if (speed < kCarKillSpeed) {
                CHECK(officerAt(world).x > kYard.x + ahead); // the hit moved them
            }
        }
    }
}

TEST_CASE("a car stops at an officer whom another car shoved into its way") {
    // Box2D's sweep misses these hits (see Cars::stopAtPeople()). In a scratch
    // program with random cars, a car sank 15 cm and more into an officer in
    // these three scenes, as long as World did not name the officers there.
    // The cars are slower than kCarKillSpeed: a dead officer is gone at once.
    struct Moving {
        Vec2 from;
        float heading;
        float speed;
    };
    struct Scene {
        Vec2 first;
        Vec2 second;
        Moving a;
        Moving b;
    };
    const std::vector<Scene> scenes{
        {.first = {-0.40F, 100.20F},
         .second = {0.49F, 99.71F},
         .a = {.from = {-3.09F, 98.69F}, .heading = 0.44F, .speed = 7.5F},
         .b = {.from = {2.86F, 102.18F}, .heading = 3.82F, .speed = 8.8F}},
        {.first = {-0.22F, 99.53F},
         .second = {0.88F, 99.22F},
         .a = {.from = {-2.98F, 98.56F}, .heading = 0.61F, .speed = 9.4F},
         .b = {.from = {3.73F, 100.94F}, .heading = 3.20F, .speed = 9.2F}},
        {.first = {-0.73F, 99.55F},
         .second = {0.57F, 101.00F},
         .a = {.from = {-1.06F, 103.59F}, .heading = 4.89F, .speed = 9.9F},
         .b = {.from = {-0.48F, 96.12F}, .heading = 1.65F, .speed = 8.4F}},
    };
    for (std::size_t k = 0; k < scenes.size(); ++k) {
        CAPTURE(k);
        World world(ringCity());
        world.placePlayer({0.0F, 140.0F}); // the officers run north
        keepChasing(world);
        step(world);
        const std::size_t police = world.carCount() - kMaxPoliceCars;
        const auto start = [&world](std::size_t car, const Moving& how) {
            const Vec2 way{std::cos(how.heading), std::sin(how.heading)};
            world.activateCar(car, how.from, how.heading, 0);
            world.placeCar(car, how.from, how.heading, {way.x * how.speed, way.y * how.speed});
        };
        world.placeOfficer(kCop, scenes[k].first);
        world.placeOfficer(kCop + 1, scenes[k].second);
        start(police, scenes[k].a);
        start(police + 1, scenes[k].b);
        for (int i = 0; i < 40; ++i) {
            keepChasing(world);
            step(world); // it checks that no car sinks into them
        }
        CHECK(world.officersKilled() == 0);
    }
}

TEST_CASE("the player's car throws an officer into another car: no rule fails") {
    // The scene of #228, with an officer. Two parked cars, side to nose. The hit
    // must not kill them, or nobody is left to throw.
    float deepest = 0.0F;
    for (const float speed : {8.0F, 8.7F, 9.4F}) {
        CAPTURE(speed);
        World world(ringCity());
        const Vec2 other{kYard.x + 8.0F, kYard.y};
        world.placeCar(1, other, kNorth);
        const Vec2 between{other.x - kCarHalfSize.y - kPedestrianRadius - 0.02F, kYard.y};
        drive(world, 0, {between.x - kPedestrianRadius - 0.3F - kCarHalfSize.x, kYard.y}, 0.0F);
        world.placeOfficer(kCop, between);
        world.placeCar(0, world.carPosition(0), 0.0F, {speed, 0.0F});
        for (int i = 0; i < 2 * kSimHz; ++i) {
            step(world, 1, brakes());
            deepest = std::max(deepest, depthInto(world, 1));
            CHECK(depthInto(world, 0) <= kCarOverlapTolerance); // the excuse is not for this car
        }
        CHECK(world.officersKilled() == 0);
    }
    CHECK(deepest > kCarOverlapTolerance); // so it needed the excuse
}

TEST_CASE("the player's car throws an officer into an AI car: that excuses its next crash") {
    // The same rule as for a pedestrian (see kCrashExcuseSteps). The officer
    // stands between the AI car and the player's car, so those two never touch.
    // Then a second AI car stands against the first one's nose.
    const auto crashed = [](bool withOfficer) {
        World world(ringCity());
        world.placePlayer(kYard);
        step(world);
        const std::optional<std::size_t> car = world.startTrafficCar(0, 100.0F, 1);
        REQUIRE(car);
        const Vec2 ai = world.carPosition(*car);
        drive(world, 0, {ai.x, ai.y - 20.0F}, kNorth);
        const Vec2 now = world.carPosition(*car);
        const float cop = now.y - kCarHalfSize.y - kPedestrianRadius - 0.01F;
        if (withOfficer) {
            world.placeOfficer(kCop, {now.x, cop});
        }
        world.placeCar(0, {now.x, cop - kPedestrianRadius - 0.01F - kCarHalfSize.x}, kNorth,
                       {0.0F, 1.0F});
        step(world);
        CHECK(world.officers()->hitByPlayer(kCop) == withOfficer);
        const float driven = world.carPosition(*car).x - ai.x; // this lane leads east
        REQUIRE(world.startTrafficCar(0, 100.0F + driven + (2.0F * kCarHalfSize.x), 2));
        world.update({});
        const Messages broken = world.checkInvariants();
        return std::ranges::any_of(
            broken, [](const std::string& rule) { return rule.ends_with("crashed"); });
    };
    CHECK(crashed(false));
    CHECK_FALSE(crashed(true));
}

// --- Nobody lands on an officer ---------------------------------------------------------

TEST_CASE("a new pedestrian never appears on an officer") {
    // Where people appear in the first step, with nobody in the way.
    std::vector<Vec2> spots;
    {
        World world(ringCity());
        world.placePlayer({0.0F, 20.0F});
        step(world);
        for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
            if (world.pedestrianActive(i)) {
                spots.push_back(world.pedestrianPosition(i));
            }
        }
    }
    REQUIRE(spots.size() >= 20);
    // Now officers stand on those very spots.
    World world(ringCity());
    world.placePlayer({0.0F, 20.0F});
    const std::size_t cops = std::min(spots.size(), kMaxOfficers);
    for (std::size_t k = 0; k < cops; ++k) {
        world.placeOfficer(k, spots[k]);
    }
    step(world);
    REQUIRE(world.activePedestrianCount() > 0);
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        for (std::size_t k = 0; world.pedestrianActive(i) && k < cops; ++k) {
            CHECK(distanceBetween(world.pedestrianPosition(i), officerAt(world, k)) >
                  kPedestrianRadius + 0.5F);
        }
    }
}

TEST_CASE("the player never gets out of a car on top of an officer") {
    World world(ringCity());
    drive(world, 0, kYard, 0.0F);
    // An officer stands at the driver's door, on the left.
    world.placeOfficer(kCop, {kYard.x + kFrontSeatForward, kYard.y + kCarHalfSize.y + 0.6F});
    InputState pressE;
    pressE.enterExit = true;
    step(world, 1, pressE);
    REQUIRE_FALSE(world.playerCar().has_value());
    CHECK(world.playerPosition().y < kYard.y); // the other door
}

TEST_CASE("a wake-up at the clinic is not on top of an officer, and all of them are gone") {
    World world(ringCity());
    const Vec2 spot = world.clinicSpots().front();
    world.placePlayer({spot.x + 30.0F, spot.y});
    world.startWanted(3);
    world.setPlayerHealth({.points = 0.0F});
    step(world, 1 + kPlayerDownSteps);
    world.placeOfficer(kCop, spot);
    world.placeOfficer(kCop + 1, {spot.x + 60.0F, spot.y});
    CHECK(world.activeOfficerCount() == 2);
    step(world);
    REQUIRE(world.clinicVisits() == 1);
    CHECK(distanceBetween(world.playerPosition(), spot) > kPlayerRadius + kPedestrianRadius);
    CHECK(distanceBetween(world.playerPosition(), spot) < 5.0F);
    CHECK(world.activeOfficerCount() == 0);
    step(world, kSimHz);
}

TEST_CASE("an officer blocks a line of fire, but not one that ends at them") {
    World world(ringCity());
    world.placePlayer(kYard);
    const Vec2 cop{kYard.x + 10.0F, kYard.y};
    const Vec2 behind{kYard.x + 20.0F, kYard.y};
    CHECK(world.lineIsFree(kYard, behind));
    world.placeOfficer(kCop, cop);
    CHECK_FALSE(world.lineIsFree(kYard, behind));
    CHECK(world.lineIsFree(kYard, cop));
}

TEST_CASE("an officer who bumps into the player is a push, not a broken rule") {
    // The officer searches a place behind the player, who stands in the way.
    World world(ringCity());
    world.placePlayer(kYard);
    world.startWanted(1);
    Wanted wanted = world.wanted();
    wanted.lastSeen = {kYard.x + 20.0F, kYard.y};
    world.setWanted(wanted);
    step(world); // the orders reach an officer one step later
    world.placeOfficer(kCop, {kYard.x - 5.0F, kYard.y});
    float allowance = 0.0F;
    for (int i = 0; i < 2 * kSimHz; ++i) {
        step(world);
        allowance = std::max(allowance, world.playerPushAllowance());
    }
    CHECK(allowance > 5.0F);
    CHECK(world.playerPosition().x > kYard.x + 1.0F);
}

// --- Hurt and killed ----------------------------------------------------------------------

TEST_CASE("three bullets kill a lone officer behind a house: level 3 in the same step") {
    World world(ringCity());
    // East of the house, 28 m from the player, stands the only person near. The
    // house is between them, so nobody sees or calls anything.
    const Vec2 west{kInHouse.x - 14.0F, kInHouse.y};
    world.giveWeapon(kAmmoPack);
    world.placePlayer(west);
    step(world);
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    world.placePedestrian(person, {west.x + 28.0F, west.y});
    const Vec2 at{west.x - 4.0F, west.y};
    world.placeOfficer(kCop, at);

    for (int bullet = 1; bullet <= 2; ++bullet) {
        CAPTURE(bullet);
        shootOnce(world, at);
        CHECK(world.shots().back().target == ShotTarget::Person);
        CHECK(world.officers()->health(kCop).points ==
              kMaxHealth - (static_cast<float>(bullet) * kBulletDamage));
        // The first bullet is the crime. The second one adds nothing.
        CHECK(world.crimeLog().count(CrimeKind::HurtOfficer) == 1);
        CHECK(world.wanted().level() == 2);
    }
    CHECK(world.activeOfficerCount() == 1);
    CHECK(world.kills() == 0);

    shootOnce(world, at);
    CHECK(world.crimes().back().kind == CrimeKind::KillOfficer);
    CHECK(world.wanted().level() == 3);
    CHECK(world.wanted().points == 160);
    CHECK(world.wanted().phase == ChasePhase::Search);
    CHECK(distanceBetween(world.wanted().lastSeen, west) < 0.001F);
    // Nobody saw the shots, and nobody called.
    CHECK(world.crimeLog().count(CrimeFate::Unseen) == 3);
    CHECK(world.calls().all().empty());

    CHECK(world.officersKilled() == 1);
    CHECK(world.kills() == 1);
    CHECK(world.killsByPlayer() == 1);
    CHECK(world.peopleHit() == 3);
    // They lie there in their uniform, next to some cash. The body is off, so
    // the next shot flies over the spot.
    REQUIRE(world.fallen().size() == 1);
    const FallenPerson fallen = world.fallen().front();
    CHECK(fallen.outfit == Outfit::Police);
    CHECK(distanceBetween(fallen.position, at) < 0.001F);
    CHECK(fallen.facing == world.officers()->facing(kCop));
    CHECK(fallen.age == 0);
    REQUIRE(world.cashDrops().size() == 1);
    CHECK(world.cashDrops().front().amount >= kMinDrop);
    CHECK(world.cashDrops().front().amount <= kMaxDrop);
    CHECK(distanceBetween(world.cashDrops().front().position, at) == doctest::Approx(kCashAside));
    CHECK(world.activeOfficerCount() == 0);
    CHECK(isOut(world.officers()->health(kCop))); // the seat stays empty
    shootOnce(world, at);
    CHECK(world.shots().back().target != ShotTarget::Person);
    CHECK(world.wanted().points == 160);

    // The next officer of this slot is a new one, with full health.
    world.placeOfficer(kCop, at);
    CHECK(world.officers()->health(kCop).points == kMaxHealth);
    CHECK(world.officers()->killedBy(kCop) == HarmedBy::Nobody);
    step(world);
    CHECK(world.officersKilled() == 1);
}

TEST_CASE("the second dead officer means level 4, and the third one level 5") {
    World world(ringCity());
    world.giveWeapon(kAmmoPack);
    world.placePlayer(kYard);
    const Vec2 at{kYard.x + 4.0F, kYard.y};
    for (std::size_t k = 0; k < 3; ++k) {
        CAPTURE(k);
        world.placeOfficer(kCop + k, at);
        for (int bullet = 0; bullet < 3; ++bullet) {
            shootOnce(world, at);
        }
        CHECK(world.officersKilled() == k + 1);
        CHECK(world.wanted().level() == static_cast<int>(k) + 3);
    }
}

TEST_CASE("officers who are run over in one hit count only for their death") {
    // 120 points each, and no bullet or knockdown before that. So the third one
    // is still level 4, which starts at 240. Level 5 starts at 400.
    World world(ringCity());
    drive(world, 0, kYard, 0.0F);
    const float ahead = kCarHalfSize.x + kPedestrianRadius + 0.02F;
    for (const int level : {3, 4, 4, 5}) {
        CAPTURE(level);
        world.placeOfficer(kCop, {kYard.x + ahead, kYard.y});
        world.placeCar(0, kYard, 0.0F, {12.0F, 0.0F});
        step(world);
        CHECK(world.wanted().level() == level);
    }
    CHECK(world.officersKilled() == 4);
}

TEST_CASE("the player's car pushes an officer, knocks them down or kills them") {
    struct Hit {
        float speed = 0.0F;
        std::vector<CrimeKind> crimes;
        int level = 0;
    };
    const std::vector<Hit> hits{
        {.speed = 2.0F, .crimes = {}, .level = 0},
        {.speed = 8.0F, .crimes = {CrimeKind::HurtOfficer}, .level = 2},
        {.speed = 12.0F, .crimes = {CrimeKind::KillOfficer}, .level = 3},
    };
    for (const Hit& hit : hits) {
        CAPTURE(hit.speed);
        World world(ringCity());
        drive(world, 0, kYard, 0.0F);
        const float ahead = kCarHalfSize.x + kPedestrianRadius + 0.02F;
        world.placeOfficer(kCop, {kYard.x + ahead, kYard.y});
        world.placeCar(0, kYard, 0.0F, {hit.speed, 0.0F});
        step(world);
        std::vector<CrimeKind> crimes;
        for (const Crime& crime : world.crimes()) {
            crimes.push_back(crime.kind);
        }
        CHECK(crimes == hit.crimes);
        CHECK(world.wanted().level() == hit.level);
        CHECK(world.knockdowns() == (hit.level == 2 ? 1 : 0));
        CHECK(world.officersKilled() == (hit.level == 3 ? 1 : 0));
        CHECK(world.killsByPlayer() == world.officersKilled());

        const std::uint64_t before = world.crimeLog().total();
        step(world, kSimHz, brakes());
        CHECK(world.crimeLog().total() == before); // one hit counts once
        if (hit.level == 2) {
            CHECK(stateOf(world) == OfficerState::Down);
            CHECK(world.officers()->down(kCop) == 1.0F);
            CHECK(world.officers()->health(kCop).points == kMaxHealth);
            step(world, 3 * kSimHz, brakes());
            CHECK(stateOf(world) != OfficerState::Down);
            CHECK(world.officers()->down(kCop) == 0.0F);
        }
    }
}

TEST_CASE("a car that hits an officer who lies down: only a very fast one counts") {
    for (const float speed : {8.0F, 12.0F}) {
        CAPTURE(speed);
        World world(ringCity());
        drive(world, 0, kYard, 0.0F);
        const auto hit = [&world](float hitSpeed) {
            const Vec2 at = officerAt(world);
            const float back = kCarHalfSize.x + kPedestrianRadius + 0.02F;
            world.placeCar(0, {at.x - back, at.y}, 0.0F, {hitSpeed, 0.0F});
            step(world);
        };
        world.placeOfficer(kCop, {kYard.x + 10.0F, kYard.y});
        for (int i = 0; i < 10; ++i) {
            keepChasing(world); // they turn toward the player
            step(world, 1, brakes());
        }
        hit(8.0F);
        step(world, kSimHz, brakes());
        REQUIRE(stateOf(world) == OfficerState::Down);
        const float facing = world.officers()->facing(kCop);
        REQUIRE(std::abs(facing) > 0.5F);
        hit(speed);
        CHECK(world.knockdowns() == 1);
        CHECK(world.crimeLog().count(CrimeKind::HurtOfficer) == 1);
        CHECK(world.officersKilled() == (speed > kCarKillSpeed ? 1 : 0));
        if (speed > kCarKillSpeed) {
            REQUIRE(world.fallen().size() == 1);
            CHECK(downAmount(world.fallen().front()) == 1.0F); // they do not fall again
            CHECK(world.fallen().front().facing == facing);
        }
    }
}

TEST_CASE("one car can hit two officers in one step: two crimes") {
    for (const float speed : {8.0F, 12.0F}) {
        CAPTURE(speed);
        World world(ringCity());
        drive(world, 0, kYard, 0.0F);
        const float ahead = kCarHalfSize.x + kPedestrianRadius + 0.02F;
        world.placeOfficer(kCop, {kYard.x + ahead, kYard.y - 0.4F});
        world.placeOfficer(kCop + 1, {kYard.x + ahead, kYard.y + 0.4F});
        world.placeCar(0, kYard, 0.0F, {speed, 0.0F});
        step(world);
        const bool dies = speed > kCarKillSpeed;
        CHECK(world.crimeLog().count(dies ? CrimeKind::KillOfficer : CrimeKind::HurtOfficer) == 2);
        CHECK(world.crimeLog().total() == 3); // with the theft of the car
        CHECK(world.wanted().level() == (dies ? 4 : 2));
    }
}

TEST_CASE("an officer whom another car hits is not the player's crime") {
    for (const float speed : {8.0F, 12.0F}) {
        for (const HarmedBy by : {HarmedBy::AiCar, HarmedBy::PoliceCar, HarmedBy::LooseCar}) {
            CAPTURE(speed);
            CAPTURE(static_cast<int>(by));
            World world(ringCity());
            world.placePlayer({kYard.x, kYard.y + 20.0F});
            step(world);
            std::size_t car = 0; // a parked car: nobody drives it
            if (by == HarmedBy::PoliceCar) {
                car = world.carCount() - kMaxPoliceCars;
            } else if (by == HarmedBy::AiCar) {
                car = world.carCount() - kMaxPoliceCars - 1; // the last one of the traffic
                REQUIRE(world.carIsTraffic(car));
                REQUIRE_FALSE(world.carActive(car));
            }
            world.activateCar(car, kYard, 0.0F, 0); // it does nothing to a parked car
            const float ahead = kCarHalfSize.x + kPedestrianRadius + 0.02F;
            world.placeOfficer(kCop, {kYard.x + ahead, kYard.y});
            // The parking brake takes some speed before the hit.
            const float brake = kCarParkingBrake / static_cast<float>(kSimHz);
            world.placeCar(car, kYard, 0.0F, {speed + brake, 0.0F});
            step(world, kSimHz / 2);
            const bool dies = speed > kCarKillSpeed;
            CHECK(world.officersKilled() == (dies ? 1 : 0));
            CHECK(world.killsBy(by) == (dies ? 1 : 0));
            CHECK(world.knockdowns() == (dies ? 0 : 1));
            CHECK(world.crimeLog().total() == 0);
            CHECK(world.wanted().phase == ChasePhase::None);
            // They lie there and drop cash all the same.
            REQUIRE(world.fallen().size() == (dies ? 1 : 0));
            CHECK(world.cashDrops().size() == (dies ? 1 : 0));
            if (dies) {
                CHECK(world.fallen().front().outfit == Outfit::Police);
            }
        }
    }
}

TEST_CASE("a dead pedestrian lies there as a civilian") {
    World world(ringCity());
    world.placePlayer({0.0F, 20.0F});
    step(world);
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    world.setPedestrianHealth(person, {.points = 0.0F});
    step(world);
    REQUIRE(world.fallen().size() == 1);
    CHECK(world.fallen().front().outfit == Outfit::Civilian);
    CHECK(world.kills() == 1);
    CHECK(world.officersKilled() == 0);
}

// --- The checks -------------------------------------------------------------------------

TEST_CASE("the officer rules catch a broken officer") {
    World world(ringCity());
    world.placePlayer(kYard);
    step(world);
    const Vec2 clear{kYard.x + 5.0F, kYard.y};
    world.placeOfficer(kCop, clear);
    REQUIRE(world.checkInvariants() == Messages{});
    const std::string officer = "officer " + std::to_string(kCop);

    SUBCASE("inside a solid") {
        world.placeOfficer(kCop, kInHouse);
        const Messages rule{officer + " is inside a solid"};
        CHECK(world.checkInvariants() == rule);
        // Box2D may let them rest a little in the wall, but not 10 cm deep.
        const float eastFace = kInHouse.x + 10.0F;
        world.placeOfficer(kCop, {eastFace + kPedestrianRadius - 0.03F, kInHouse.y});
        CHECK(world.checkInvariants() == Messages{});
        world.placeOfficer(kCop, {eastFace + kPedestrianRadius - 0.1F, kInHouse.y});
        CHECK(world.checkInvariants() == rule);
    }
    SUBCASE("outside the area") {
        world.placeOfficer(kCop, {world.areaMax().x + 5.0F, 0.0F});
        CHECK(world.checkInvariants() == Messages{officer + " is outside the area or not finite"});
    }
    SUBCASE("too fast") {
        world.setOfficerControl(kCop, {0.0F, kOfficerRunSpeed});
        CHECK(world.checkInvariants() == Messages{});
        const Messages rule{officer + " controls ask for more than a run"};
        world.setOfficerControl(kCop, {0.0F, kOfficerRunSpeed + 0.1F});
        CHECK(world.checkInvariants() == rule);
    }
    SUBCASE("a body for an officer in the car") {
        world.setOfficerBodyOn(kCop + 1, true);
        CHECK(world.checkInvariants() ==
              Messages{"officer " + std::to_string(kCop + 1) + " has a body in the car"});
    }
    SUBCASE("no body for an officer on the street") {
        world.setOfficerBodyOn(kCop, false);
        CHECK(world.checkInvariants() ==
              Messages{officer + " is on the street, but its body is turned off"});
    }
    SUBCASE("no health left, or too much of it") {
        for (const float points : {0.0F, -1.0F, kMaxHealth + 1.0F, std::nanf("")}) {
            CAPTURE(points);
            world.setOfficerHealth(kCop, {.points = points});
            CHECK(world.checkInvariants() == Messages{officer + " is dead but still walks"});
        }
    }
    SUBCASE("a death that the player did not cause") {
        // A pedestrian whom the player killed does not make up for it.
        std::size_t person = 0;
        while (!world.pedestrianActive(person)) {
            ++person;
        }
        world.giveWeapon(kAmmoPack);
        world.placePedestrian(person, {kYard.x, kYard.y + 4.0F});
        for (int bullet = 0; bullet < 3; ++bullet) {
            shootOnce(world, world.pedestrianPosition(person));
        }
        REQUIRE(world.killsByPlayer() == 1);
        CrimeLog log = world.crimeLog();
        log.note(CrimeKind::KillOfficer);
        log.settle(CrimeKind::KillOfficer, CrimeFate::Unseen);
        world.setCrimeLog(log);
        CHECK(world.checkInvariants() ==
              Messages{"the player is blamed for a death they did not cause"});
    }
    SUBCASE("a car sinks into them") {
        const Vec2 car{kYard.x + 20.0F, kYard.y};
        world.placeCar(0, car, 0.0F);
        const float side = kCarHalfSize.y + kPedestrianRadius;
        world.placeOfficer(kCop, {car.x, car.y + side - (kCarOverlapTolerance / 2.0F)});
        CHECK(world.checkInvariants() == Messages{});
        world.placeOfficer(kCop, {car.x, car.y + side - (2.0F * kCarOverlapTolerance)});
        CHECK(world.checkInvariants() == Messages{"a car sinks into " + officer});
    }
}

TEST_CASE("the headless report counts the officers on foot") {
    World world(ringCity());
    world.placeOfficer(0, kYard);
    world.placeOfficer(1, {kYard.x + 3.0F, kYard.y});
    HeadlessReport report = runHeadless(world, 10);
    CHECK(report.ok);
    CHECK(report.officers == 2);
    CHECK(report.peakOfficers == 2);
    report.officers = 1;
    report.officersKilled = 3;
    CHECK(toJson(report).find("\"officers\":1,\"peak_officers\":2,\"officers_killed\":3,") !=
          std::string::npos);
}

TEST_CASE("the headless report tells the most officers from the last count") {
    World world(ringCity());
    world.placeOfficer(0, kYard);
    world.placeOfficer(1, {kYard.x + 3.0F, kYard.y});
    world.placeOfficer(2, {kYard.x + 6.0F, kYard.y});
    SUBCASE("a car that nobody drives kills one") {
        const float ahead = kCarHalfSize.x + kPedestrianRadius + 0.02F;
        const Vec2 at = officerAt(world, 2);
        world.placeCar(0, {at.x, at.y - ahead}, kNorth, {0.0F, 13.0F});
        const HeadlessReport report = runHeadless(world, 10);
        CHECK(report.ok);
        CHECK(report.officers == 2);
        CHECK(report.officersKilled == 1);
        CHECK(report.kills == 1);
        CHECK(report.killsByPlayer == 0);
    }
    SUBCASE("all of them leave when the player wakes up at the clinic") {
        world.setPlayerHealth({.points = 0.0F});
        const HeadlessReport report =
            runHeadless(world, static_cast<std::uint64_t>(kPlayerDownSteps) + 10);
        CHECK(report.ok);
        CHECK(report.clinicVisits == 1);
        CHECK(report.officers == 0);
        CHECK(report.peakOfficers == 3);
        CHECK(report.officersKilled == 0);
    }
}
