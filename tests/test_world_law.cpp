// What the law does about the player's crimes (#416). The crimes themselves are
// tested in test_world_police.cpp.

#include "core/car.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/player.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/police/orders.hpp"
#include "core/police/wanted.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

using Messages = std::vector<std::string>;

// An open spot in the sample city, far from every sidewalk.
constexpr Vec2 kOpenSpot{60.0F, 40.0F};
// The sample city has a building from (10, 5) to (20, 15). These two spots are
// on its west and east side.
constexpr Vec2 kWestOfHouse{8.0F, 10.0F};
constexpr Vec2 kEastOfHouse{22.0F, 10.0F};

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// Runs `count` steps and checks every rule after each one.
void step(World& world, int count = 1, const InputState& input = {}) {
    for (int i = 0; i < count; ++i) {
        world.update(input);
        REQUIRE(world.checkInvariants() == Messages{});
    }
}

InputState walkEast() {
    InputState input;
    input.move = {1.0F, 0.0F};
    return input;
}

// Puts the player next to a car and presses E.
void getIn(World& world, std::size_t car) {
    const Vec2 at = world.carPosition(car);
    const float heading = world.carHeading(car);
    const float away = kCarHalfSize.y + 1.0F;
    world.placePlayer({at.x - (away * std::sin(heading)), at.y + (away * std::cos(heading))});
    InputState pressE;
    pressE.enterExit = true;
    step(world, 1, pressE);
    REQUIRE(world.playerCar() == car);
}

// The sample city. The player stands at `player`, with a gun in hand. One
// person stands at `person`, and everybody else is far away.
struct StreetScene {
    World world{sampleMap()};
    std::vector<std::size_t> people; // the slots. The first one is the person.

    StreetScene(Vec2 player, Vec2 person) {
        world.giveWeapon(kAmmoPack);
        world.placePlayer(player);
        step(world); // by now the streets are full
        for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
            if (!world.pedestrianActive(i)) {
                continue;
            }
            const auto n = static_cast<float>(people.size());
            world.placePedestrian(i, people.empty() ? person : Vec2{-90.0F + n, -70.0F});
            people.push_back(i);
        }
        REQUIRE(people.size() > 4);
    }

    // Fires one shot to the south, where nobody is.
    void shoot() {
        InputState fire;
        fire.fire = true;
        fire.aimPoint = Vec2{world.playerPosition().x, world.playerPosition().y - 30.0F};
        const std::uint64_t before = world.shotsFired();
        while (world.shotsFired() == before) {
            step(world, 1, fire);
        }
        REQUIRE(world.shots().back().target != ShotTarget::Person);
    }
};

// Changes the phase of a chase that runs already.
void setPhase(World& world, ChasePhase phase) {
    Wanted wanted = world.wanted();
    wanted.phase = phase;
    wanted.unseenSteps = 0;
    world.setWanted(wanted);
}

} // namespace

// --- Witnesses and calls ----------------------------------------------------------------

TEST_CASE("a person who sees a shot calls, and after exactly 4 s the player is wanted") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    scene.shoot();
    const std::uint64_t shotAt = world.crimes().front().tick;
    REQUIRE(world.calls().all().size() == 1);
    REQUIRE(world.callers().size() == 1);
    const Vec2 caller = world.pedestrianPosition(scene.people[0]);
    CHECK(world.callers()[0].position.x == caller.x);
    CHECK(world.callers()[0].position.y == caller.y);

    step(world, 239);
    CHECK(world.wanted().level() == 0);
    // The caller runs away meanwhile, and the place moves along.
    REQUIRE(world.callers().size() == 1);
    CHECK(world.callers()[0].position.x == world.pedestrianPosition(scene.people[0]).x);
    CHECK(world.callers()[0].previousPosition.x ==
          world.previousPedestrianPosition(scene.people[0]).x);

    step(world);
    CHECK(world.wanted().level() == 1);
    CHECK(world.wanted().phase == ChasePhase::Search);
    CHECK(world.wanted().lastSeen.x == kOpenSpot.x);
    CHECK(world.wanted().lastSeenTick == shotAt);
    CHECK(world.callers().empty());
    CHECK(world.crimeLog().callsLanded() == 1);
    // The police act on it in the next step.
    CHECK(world.policeOrders().level == 1);
    CHECK(world.policeOrders().phase == ChasePhase::Search);
    CHECK(world.policeOrders().place.x == kOpenSpot.x);
}

TEST_CASE("with a wall between them, a person sees nothing") {
    StreetScene scene(kWestOfHouse, kEastOfHouse);
    scene.shoot();
    CHECK(scene.world.calls().all().empty());
    CHECK(scene.world.crimeLog().count(CrimeFate::Unseen) == 1);
    step(scene.world, 300);
    CHECK(scene.world.wanted().level() == 0);
}

TEST_CASE("a person sees 30 m far") {
    for (const float distance : {29.5F, 30.5F}) {
        CAPTURE(distance);
        StreetScene scene(kOpenSpot, {kOpenSpot.x + distance, kOpenSpot.y});
        scene.shoot();
        // They may walk a little while the player turns, but not half a meter.
        CHECK(scene.world.calls().all().size() == (distance < 30.0F ? 1 : 0));
    }
}

TEST_CASE("only three of four people call") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    for (std::size_t n = 1; n < 4; ++n) {
        scene.world.placePedestrian(
            scene.people[n], {kOpenSpot.x + 10.0F, kOpenSpot.y + (3.0F * static_cast<float>(n))});
    }
    scene.shoot();
    CHECK(scene.world.callers().size() == 3);
}

TEST_CASE("a person who saw two crimes is one caller") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    // The player shoots at them: that is a shot and a hurt person.
    InputState fire;
    fire.fire = true;
    while (world.peopleHit() == 0) {
        fire.aimPoint = world.pedestrianPosition(scene.people[0]);
        step(world, 1, fire);
    }
    CHECK(world.calls().all().size() == 2);
    CHECK(world.callers().size() == 1);
}

TEST_CASE("the death of the only caller stops the call") {
    // Also in the last step before it lands.
    for (const int wait : {0, 100, 239}) {
        CAPTURE(wait);
        StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
        World& world = scene.world;
        scene.shoot();
        step(world, wait);
        REQUIRE(world.calls().all().size() == 1);
        world.setPedestrianHealth(scene.people[0], {.points = 0.0F});
        step(world);
        CHECK(world.calls().all().empty());
        CHECK(world.callers().empty());
        CHECK(world.calls().stopped() == 1);
        step(world, 300);
        CHECK(world.wanted().level() == 0);
    }
}

TEST_CASE("the call of a person who left the world still lands") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    scene.shoot();
    REQUIRE(world.callers().size() == 1);
    // The camera goes along with the player, and the caller is too far from it.
    world.placePlayer({-95.0F, -75.0F});
    world.placePedestrian(scene.people[0], {115.0F, 85.0F});
    step(world);
    CHECK(world.callers().empty());
    REQUIRE(world.calls().all().size() == 1);
    step(world, 239);
    CHECK(world.wanted().level() == 1);
    CHECK(world.wanted().lastSeen.x == kOpenSpot.x);
}

TEST_CASE("a theft that only people see gives nothing") {
    StreetScene scene(kOpenSpot, kOpenSpot);
    World& world = scene.world;
    constexpr std::size_t kCar = 0;
    world.placeCar(kCar, kOpenSpot, 0.0F);
    world.placePedestrian(scene.people[0], {kOpenSpot.x + 8.0F, kOpenSpot.y});
    getIn(world, kCar);
    REQUIRE(world.crimeLog().count(CrimeKind::StealCar) == 1);
    CHECK(world.crimeLog().count(CrimeFate::Unseen) == 1);
    CHECK(world.calls().all().empty());
    step(world, 300);
    CHECK(world.wanted().level() == 0);
}

TEST_CASE("a blow against a police car counts only while nobody looks for the player") {
    for (const bool wanted : {false, true}) {
        CAPTURE(wanted);
        StreetScene scene({30.0F, -20.0F}, kOpenSpot);
        World& world = scene.world;
        constexpr std::size_t kCar = 0;
        getIn(world, kCar);
        std::size_t police = 0;
        while (!world.carIsPolice(police)) {
            ++police;
        }
        if (wanted) {
            world.startWanted(1);
        }
        world.activateCar(police, kOpenSpot, 0.0F, 0);
        world.placeCar(kCar, {kOpenSpot.x - (2.0F * kCarHalfSize.x) - 0.1F, kOpenSpot.y}, 0.0F,
                       {15.0F, 0.0F});
        step(world, kSimHz / 2);
        CHECK(world.carPosition(police).x > kOpenSpot.x + 0.5F); // it did hit
        CHECK(world.crimeLog().count(CrimeKind::HitCar) == (wanted ? 0 : 1));
    }
}

// --- The chase --------------------------------------------------------------------------

TEST_CASE("startWanted() starts a search at the player's place") {
    World world;
    world.startWanted(0);
    CHECK(world.wanted().phase == ChasePhase::None);
    for (int level = 1; level <= kMaxLevel; ++level) {
        CAPTURE(level);
        world.placePlayer({static_cast<float>(level), 0.0F});
        world.startWanted(level);
        step(world);
        CHECK(world.wanted().level() == level);
        CHECK(world.wanted().phase == ChasePhase::Search);
        CHECK(world.wanted().lastSeen.x == static_cast<float>(level));
    }
}

TEST_CASE("a search ends by itself, though no police ever come") {
    // 30 s of waiting for the police, and then the hiding time of the level.
    constexpr std::array<int, 5> kHiding{600, 900, 1200, 1800, 2400};
    for (int level = 1; level <= kMaxLevel; ++level) {
        CAPTURE(level);
        World world;
        world.startWanted(level);
        // The last step of the wait is the first one of hiding.
        step(world, 1800 + kHiding.at(static_cast<std::size_t>(level - 1)) - 2);
        CHECK(world.wanted().level() == level);
        CHECK(world.chasesEscaped() == 0);
        step(world);
        CHECK(world.wanted().phase == ChasePhase::None);
        CHECK(world.wanted().level() == 0);
        CHECK(world.policeOrders().level == 0);
        CHECK(world.chasesEscaped() == 1);
        step(world, 10);
        CHECK(world.chasesEscaped() == 1);
    }
}

TEST_CASE("the clinic ends the chase and the calls, and no orders are left meanwhile") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    world.startWanted(3);
    setPhase(world, ChasePhase::Chase);
    scene.shoot();
    REQUIRE(world.policeOrders().phase == ChasePhase::Chase);
    REQUIRE(world.trail().newest().has_value());
    REQUIRE(world.calls().all().size() == 1);

    world.setPlayerHealth({.points = 0.0F});
    step(world);
    REQUIRE(world.playerDown());
    while (world.playerDown()) {
        CHECK(world.policeOrders().phase == ChasePhase::None);
        CHECK(world.policeOrders().level == 0);
        CHECK(world.wanted().level() == 3); // the police still know
        step(world);
    }
    CHECK(world.clinicVisits() == 1);
    CHECK(world.wanted().phase == ChasePhase::None);
    CHECK(world.wanted().level() == 0);
    CHECK(world.calls().all().empty());
    CHECK(world.calls().removed() == 1);
    CHECK_FALSE(world.trail().newest().has_value());
    CHECK(world.policeOrders().phase == ChasePhase::None);
    CHECK(world.chasesEscaped() == 0); // that was no escape
    step(world, 300);
    CHECK(world.wanted().level() == 0);
}

TEST_CASE("an arrest ends the chase and the calls too, and nothing goes on meanwhile") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    world.startWanted(3);
    setPhase(world, ChasePhase::Chase);
    scene.shoot();
    REQUIRE(world.policeOrders().phase == ChasePhase::Chase);
    REQUIRE(world.trail().newest().has_value());
    REQUIRE(world.calls().all().size() == 1);

    world.arrestPlayer();
    CHECK(world.policeOrders().phase == ChasePhase::None); // at once
    const int stepsLeft = world.calls().all().front().stepsLeft;
    for (int i = 0; i < kArrestedSteps; ++i) {
        step(world);
        REQUIRE(world.playerArrested());
        CHECK(world.policeOrders().phase == ChasePhase::None);
        CHECK(world.wanted().level() == 3); // the fine needs it
        CHECK(world.calls().all().front().stepsLeft == stepsLeft);
    }
    step(world);
    CHECK(world.arrests() == 1);
    CHECK(world.lastWakeVisit()->fee == 24); // 12% of 200
    CHECK(world.wanted().phase == ChasePhase::None);
    CHECK(world.wanted().level() == 0);
    CHECK(world.calls().all().empty());
    CHECK(world.calls().removed() == 1);
    CHECK_FALSE(world.trail().newest().has_value());
    CHECK(world.chasesEscaped() == 0); // that was no escape
    step(world, 300);
    CHECK(world.wanted().level() == 0);
}

TEST_CASE("a player who is still wanted after waking up is reported") {
    const std::string rule = "still wanted after waking up";
    const auto reported = [&rule](const World& world) {
        const Messages broken = world.checkInvariants();
        return std::ranges::find(broken, rule) != broken.end();
    };
    World world;
    step(world, 10);
    world.arrestPlayer();
    step(world, kArrestedSteps + 1);
    REQUIRE(world.lastWakeVisit());
    const std::uint64_t moved = world.lastWakeVisit()->tick;
    for (const bool old : {true, false}) {
        CAPTURE(old);
        // A crime in the step of the move is a new one, so it is allowed.
        const std::uint64_t tick = old ? moved - 1 : moved;
        world.setWanted({.points = 1, .phase = ChasePhase::Search, .lastSeenTick = tick});
        CHECK(reported(world) == old);
        world.setWanted({});
        Calls calls;
        calls.add({.kind = CrimeKind::HitCar, .tick = tick}, std::array{std::uint32_t{1}});
        world.setCalls(calls);
        CHECK(reported(world) == old);
        world.setCalls({});
    }
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the counts of the calls go on after the clinic") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    scene.shoot();
    world.setPedestrianHealth(scene.people[0], {.points = 0.0F});
    step(world);
    REQUIRE(world.calls().stopped() == 1);
    world.setPlayerHealth({.points = 0.0F});
    step(world, kPlayerDownSteps + 2);
    REQUIRE(world.clinicVisits() == 1);
    CHECK(world.calls().stopped() == 1);
}

TEST_CASE("after the clinic, a new shot counts at once") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    scene.shoot();
    const std::uint64_t firstShot = world.tick();
    world.setPlayerHealth({.points = 0.0F});
    step(world, kPlayerDownSteps + 2);
    REQUIRE(world.clinicVisits() == 1);
    REQUIRE(world.calls().all().empty());

    world.placePlayer(kOpenSpot);
    world.giveWeapon(kAmmoPack);
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    world.placePedestrian(person, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    scene.shoot();
    REQUIRE(world.tick() - firstShot < 5 * kSimHz); // inside the old repeat time
    CHECK(world.calls().all().size() == 1);
}

// --- The orders and the trail -----------------------------------------------------------

TEST_CASE("in a chase, the orders tell where the player is, how fast, and where to aim") {
    World world;
    world.startWanted(1);
    setPhase(world, ChasePhase::Chase);
    std::vector<Vec2> places;
    for (int i = 0; i < 40; ++i) {
        step(world, 1, walkEast());
        places.push_back(world.playerPosition());
        const PoliceOrders& orders = world.policeOrders();
        CHECK(orders.phase == ChasePhase::Chase);
        CHECK(orders.place.x == world.playerPosition().x);
        // Before it knows 15 steps, the aim is at the start.
        const Vec2 aim = places.size() > 15 ? places[places.size() - 16] : kTestPlayerStart;
        CHECK(orders.aim.x == aim.x);
    }
    CHECK(world.policeOrders().velocity.x == doctest::Approx(kWalkSpeed));

    // In a search, the police know only the last place.
    setPhase(world, ChasePhase::Search);
    const float lastSeen = world.playerPosition().x;
    step(world, 10, walkEast());
    CHECK(world.policeOrders().place.x == lastSeen);
    CHECK(world.policeOrders().velocity.x == 0.0F);
    CHECK(world.playerPosition().x > lastSeen + 1.0F);
}

TEST_CASE("a player who was moved is not aimed at in the old place") {
    World world;
    world.startWanted(1);
    setPhase(world, ChasePhase::Chase);
    step(world, 20);
    world.placePlayer({0.0F, 40.0F});
    step(world);
    CHECK(world.policeOrders().aim.y == 40.0F);
}

TEST_CASE("the police may shoot from level 3 on, and only while they see the player") {
    for (int level = 1; level <= kMaxLevel; ++level) {
        CAPTURE(level);
        World world;
        world.startWanted(level);
        Wanted wanted = world.wanted();
        wanted.phase = ChasePhase::Chase;
        // Nobody can see the player yet, so each step adds one unseen step.
        // After -1 comes 0, as in a step in which they do.
        wanted.unseenSteps = -1;
        world.setWanted(wanted);
        step(world);
        CHECK(world.policeOrders().mayShoot == (level >= 3));
        step(world);
        CHECK_FALSE(world.policeOrders().mayShoot);
    }
}

TEST_CASE("the trail grows only in a chase and on foot") {
    World world;
    world.startWanted(1);
    step(world, 30, walkEast());
    CHECK_FALSE(world.trail().newest().has_value()); // a search

    setPhase(world, ChasePhase::Chase);
    step(world, 60, walkEast());
    REQUIRE(world.trail().newest().has_value());
    const std::uint64_t newest = *world.trail().newest();
    CHECK(world.trail().at(newest - 4).has_value()); // 1 s at 7 m/s

    // The police lost the player. The officers still follow the old crumbs.
    setPhase(world, ChasePhase::Search);
    step(world, 5, walkEast());
    CHECK(world.trail().newest() == newest);

    SUBCASE("a chase that goes on starts a new trail") {
        // Less than a meter away, so Trail::add() sees no jump.
        setPhase(world, ChasePhase::Chase);
        step(world);
        CHECK_FALSE(world.trail().at(newest).has_value());
        const std::uint64_t first = world.trail().newest().value_or(0);
        REQUIRE(first > newest);
        CHECK(world.trail().at(first)->x == world.playerPosition().x);
        CHECK_FALSE(world.trail().at(first - 1).has_value());
    }
    SUBCASE("in a car it does not grow") {
        getIn(world, 0);
        setPhase(world, ChasePhase::Chase);
        InputState gas;
        gas.drive.throttle = 1.0F;
        step(world, 60, gas);
        CHECK(world.wanted().phase == ChasePhase::Chase);
        CHECK(world.trail().newest() == newest);
    }
    SUBCASE("the end of the chase clears it") {
        step(world, 600 + 1800);
        REQUIRE(world.wanted().phase == ChasePhase::None);
        CHECK_FALSE(world.trail().newest().has_value());
    }
}

// --- The checks -------------------------------------------------------------------------

TEST_CASE("a wanted level that does not fit the crimes is reported") {
    World world;
    world.startWanted(2);
    REQUIRE(world.checkInvariants().empty());
    const Wanted good = world.wanted();
    const Messages wrong{"the wanted level does not match the crimes"};

    Wanted wanted = good;
    wanted.points = 200;
    world.setWanted(wanted);
    CHECK(world.checkInvariants() == wrong);
    wanted = good;
    wanted.phase = ChasePhase::None; // the points are still there
    world.setWanted(wanted);
    CHECK(world.checkInvariants() == wrong);
    world.setWanted(good);
    CHECK(world.checkInvariants().empty());

    world.setCrimeLog({});
    CHECK(world.checkInvariants() == Messages{wrong.front(), "a chase with no crime"});
}

TEST_CASE("a crime that is lost is reported") {
    World world;
    CrimeLog log;
    log.note(CrimeKind::HitCar);
    world.setCrimeLog(log);
    const Messages wrong{"the crimes do not add up"};
    CHECK(world.checkInvariants() == wrong);
    log.settle(CrimeKind::HitCar, CrimeFate::Called);
    world.setCrimeLog(log);
    CHECK(world.checkInvariants() == wrong); // where is the call?
    log.callLanded(CrimeKind::HitCar);
    log.endChase();
    world.setCrimeLog(log);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("a broken call is reported") {
    // One good call, and three that break one rule each.
    struct Case {
        Crime crime;
        std::uint32_t caller = 1;
        bool ok = false;
    };
    // The world is in step 1, so step 0 has just ended.
    const std::array<Case, 4> cases{{
        {.crime = {.kind = CrimeKind::HitCar, .tick = 0}, .ok = true},
        {.crime = {.kind = CrimeKind::HitCar, .tick = 5}},
        {.crime = {.kind = CrimeKind::StealCar, .tick = 0}},
        {.crime = {.kind = CrimeKind::HitCar, .tick = 0}, .caller = 0},
    }};
    for (const Case& c : cases) {
        CAPTURE(static_cast<int>(c.crime.kind));
        CAPTURE(c.crime.tick);
        CAPTURE(c.caller);
        World world;
        step(world);
        CrimeLog log;
        log.note(c.crime.kind);
        log.settle(c.crime.kind, CrimeFate::Called);
        world.setCrimeLog(log);
        Calls calls;
        calls.add(c.crime, std::array{c.caller});
        world.setCalls(calls);
        CHECK(world.checkInvariants() == (c.ok ? Messages{} : Messages{"a call is broken"}));
    }
}

TEST_CASE("a search that never ends is reported") {
    World world;
    world.startWanted(1);
    for (int i = 0; i < kArrivalSteps + 600; ++i) {
        step(world);
        Wanted stuck = world.wanted();
        stuck.arrivalSteps = 0; // as if this clock stood still
        world.setWanted(stuck);
    }
    world.update({});
    CHECK(world.checkInvariants() == Messages{"the search takes too long"});
}

TEST_CASE("startWanted() in the middle of a search starts a full one") {
    World world;
    world.startWanted(1);
    step(world, 2000);
    world.startWanted(1);
    step(world, 1800 + 600 - 2); // it checks "the search takes too long" each time
    CHECK(world.wanted().phase == ChasePhase::Search);
    step(world);
    CHECK(world.chasesEscaped() == 1);
}

TEST_CASE("news of the player gives the search its full time again") {
    StreetScene scene(kOpenSpot, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    World& world = scene.world;
    world.startWanted(1);
    step(world, 2000);
    world.placePedestrian(scene.people[0], {kOpenSpot.x + 10.0F, kOpenSpot.y});
    scene.shoot();
    REQUIRE(world.calls().all().size() == 1);
    // step() checks every rule, so a search that counts as too long fails here.
    step(world, 240 + 2300);
    CHECK(world.wanted().phase == ChasePhase::Search);
    step(world, 100);
    CHECK(world.chasesEscaped() == 1);
}
