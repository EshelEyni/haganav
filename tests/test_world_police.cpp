#include "core/car.hpp"
#include "core/combat/clinic.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walker.hpp"
#include "core/player.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// Two parked cars. The player drives the first one.
constexpr std::size_t kMyCar = 0;
constexpr std::size_t kOtherCar = 1;

// A car with nobody in it has its parking brake on. In one step it loses this
// much speed before it can hit anything.
constexpr float kParkedLoss = kCarParkingBrake / static_cast<float>(kSimHz);

// An open spot in the sample city, far from every sidewalk.
constexpr Vec2 kOpenSpot{60.0F, 40.0F};

using Kinds = std::vector<CrimeKind>;

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// Runs one step, checks every rule, and gives the crimes of that step.
Kinds step(World& world, const InputState& input = {}) {
    const std::uint64_t tick = world.tick();
    world.update(input);
    REQUIRE(world.checkInvariants() == std::vector<std::string>{});
    Kinds kinds;
    for (const Crime& crime : world.crimes()) {
        // Every crime happened now, and where the player was.
        CHECK(crime.tick == tick);
        CHECK(crime.car == world.playerCar());
        kinds.push_back(crime.kind);
    }
    return kinds;
}

// Runs many steps, and gives the crimes of all of them.
Kinds play(World& world, int steps, const InputState& input = {}) {
    Kinds all;
    for (int i = 0; i < steps; ++i) {
        const Kinds now = step(world, input);
        all.insert(all.end(), now.begin(), now.end());
    }
    return all;
}

InputState pressE() {
    InputState input;
    input.enterExit = true;
    return input;
}

InputState fireAt(Vec2 point) {
    InputState input;
    input.fire = true;
    input.aimPoint = point;
    return input;
}

// Puts the player next to a car and presses E.
Kinds getIn(World& world, std::size_t car) {
    const Vec2 at = world.carPosition(car);
    const float heading = world.carHeading(car);
    const float away = kCarHalfSize.y + 1.0F;
    world.placePlayer({at.x - (away * std::sin(heading)), at.y + (away * std::cos(heading))});
    const Kinds crimes = step(world, pressE());
    REQUIRE(world.playerCar() == car);
    return crimes;
}

// The first car that `wanted` says yes to. The pool cars of a new world are
// not active yet.
template <typename Test>
std::size_t findCar(const World& world, Test wanted) {
    std::size_t car = 0;
    while (!wanted(car)) {
        ++car;
        REQUIRE(car < world.carCount());
    }
    return car;
}

// Turns on an AI car that stands at `at`. Nothing drives it.
std::size_t standingAiCar(World& world, Vec2 at, float heading) {
    const std::size_t car = findCar(world, [&](std::size_t i) { return world.carIsTraffic(i); });
    world.activateCar(car, at, heading, 0);
    REQUIRE(world.carActive(car));
    return car;
}

// The sample city with one person at kOpenSpot. The player sits in kMyCar,
// 10 m west of it, or stands there.
struct PersonScene {
    World world{sampleMap()};
    std::size_t person = 0;

    explicit PersonScene(bool inCar) {
        // The player goes there first. The camera follows them, and people far
        // from the camera leave.
        const Vec2 west{kOpenSpot.x - 10.0F, kOpenSpot.y};
        if (inCar) {
            world.placeCar(kMyCar, west, 0.0F);
            getIn(world, kMyCar);
        } else {
            world.placePlayer(west);
        }
        step(world); // by now the streets are full
        while (!world.pedestrianActive(person)) {
            ++person;
        }
        world.placePedestrian(person, kOpenSpot);
    }

    // Puts car `i` 2 cm west of the person, on its way east.
    void aimAtPerson(std::size_t i, float speed) {
        const float reach = kCarHalfSize.x + kPedestrianRadius + 0.02F;
        world.placeCar(i, {kOpenSpot.x - reach, kOpenSpot.y}, 0.0F, {speed, 0.0F});
    }
};

} // namespace

TEST_CASE("the crime log counts each kind and all of them") {
    CrimeLog log;
    CHECK(log.total() == 0);
    log.note(CrimeKind::Shooting);
    log.note(CrimeKind::Shooting);
    log.note(CrimeKind::KillOfficer); // the last kind
    CHECK(log.count(CrimeKind::Shooting) == 2);
    CHECK(log.count(CrimeKind::KillOfficer) == 1);
    CHECK(log.count(CrimeKind::KillPerson) == 0);
    CHECK(log.total() == 3);
}

TEST_CASE("the crime log adds up the points of a chase") {
    CrimeLog log;
    log.settle(CrimeKind::Shooting, CrimeFate::Unseen);
    log.settle(CrimeKind::Shooting, CrimeFate::Called);
    log.settle(CrimeKind::Shooting, CrimeFate::Repeated);
    CHECK(log.chasePoints() == 0); // the police know of none of them
    log.settle(CrimeKind::KillPerson, CrimeFate::Seen);
    CHECK(log.chasePoints() == 30);
    log.callLanded(CrimeKind::Shooting);
    CHECK(log.chasePoints() == 40);
    CHECK(log.callsLanded() == 1);
    for (const CrimeFate fate :
         {CrimeFate::Seen, CrimeFate::Called, CrimeFate::Unseen, CrimeFate::Repeated}) {
        CHECK(log.count(fate) == 1);
    }
    log.endChase();
    CHECK(log.chasePoints() == 0);
    CHECK(log.callsLanded() == 1); // the counts are about the whole game
    log.startChase(120);
    CHECK(log.chasePoints() == 120);
}

TEST_CASE("taking a parked car is a crime once for each car") {
    World world;
    CHECK(getIn(world, kMyCar) == Kinds{CrimeKind::StealCar});
    const Vec2 at = world.crimes().front().at;
    CHECK(distanceToBox(at, {world.carPosition(kMyCar), kCarHalfSize, world.carHeading(kMyCar)}) <=
          kEnterRange);
    CHECK(step(world).empty()); // each step starts with an empty list
    CHECK(step(world, pressE()).empty());
    REQUIRE_FALSE(world.playerCar());

    CHECK(getIn(world, kMyCar).empty()); // their own car by now
    CHECK(getIn(world, kOtherCar) == Kinds{CrimeKind::StealCar});
    CHECK(getIn(world, kMyCar).empty()); // also after another car
    CHECK(world.crimeLog().count(CrimeKind::StealCar) == 2);
    CHECK(world.crimeLog().total() == 2);
}

TEST_CASE("every shot is a crime, and so are the first bullet in a person and the death") {
    PersonScene scene(false);
    World& world = scene.world;
    world.giveWeapon(kAmmoPack);
    const auto shootOnce = [&world](Vec2 at) {
        Kinds crimes;
        while (crimes.empty()) {
            crimes = step(world, fireAt(at));
            REQUIRE(world.tick() < 10 * kSimHz);
        }
        std::ranges::sort(crimes); // the order within a step does not matter
        return crimes;
    };
    world.placePlayer({kOpenSpot.x - 3.0F, kOpenSpot.y});
    const auto person = [&] { return world.pedestrianPosition(scene.person); };

    CHECK(shootOnce(person()) == Kinds{CrimeKind::Shooting, CrimeKind::HurtPerson});
    CHECK(world.crimes().front().at.x == world.playerPosition().x);
    CHECK(world.crimes().front().at.y == world.playerPosition().y);
    CHECK(shootOnce(person()) == Kinds{CrimeKind::Shooting});
    CHECK(shootOnce(person()) == Kinds{CrimeKind::Shooting, CrimeKind::KillPerson});
    REQUIRE(world.kills() == 1);
    CHECK(shootOnce({kOpenSpot.x, kOpenSpot.y + 30.0F}) == Kinds{CrimeKind::Shooting});
    CHECK(world.crimeLog().count(CrimeKind::Shooting) == world.shotsFired());
    CHECK(world.crimeLog().total() == 6);
}

TEST_CASE("the player's car knocks a person down or kills them: a crime. A push is none") {
    struct Hit {
        float speed = 0.0F;
        Kinds crimes;
    };
    const std::array<Hit, 3> hits{{{.speed = 2.0F, .crimes = {}},
                                   {.speed = 8.0F, .crimes = {CrimeKind::HurtPerson}},
                                   {.speed = 12.0F, .crimes = {CrimeKind::KillPerson}}}};
    for (const Hit& hit : hits) {
        CAPTURE(hit.speed);
        PersonScene scene(true);
        scene.aimAtPerson(kMyCar, hit.speed);
        CHECK(step(scene.world) == hit.crimes);
        CHECK(play(scene.world, kSimHz / 2).empty()); // one hit counts once
    }
}

TEST_CASE("what other cars do to a person is not the player's crime") {
    for (const float speed : {8.0F, 12.0F}) {
        for (const bool byAi : {false, true}) {
            CAPTURE(speed);
            CAPTURE(byAi);
            PersonScene scene(false);
            // The parked car rolls with nobody in it, as after a shove.
            const std::size_t car = byAi ? standingAiCar(scene.world, {0.0F, 0.0F}, 0.0F) : kMyCar;
            scene.aimAtPerson(car, speed + kParkedLoss);
            CHECK(play(scene.world, kSimHz / 2).empty());
            const bool dies = speed > kCarKillSpeed;
            CHECK(scene.world.kills() == (dies ? 1 : 0));
            CHECK(scene.world.knockdowns() == (dies ? 0 : 1));
        }
    }
}

TEST_CASE("shoving a parked car into a person is only a crime against the car") {
    PersonScene scene(true);
    World& world = scene.world;
    // In a row to the east: the player's car, the parked car, the person. The
    // parked car gets about half of the speed, so it knocks them down.
    const float length = 2.0F * kCarHalfSize.x;
    const Vec2 parked{kOpenSpot.x - kCarHalfSize.x - kPedestrianRadius - 0.3F, kOpenSpot.y};
    world.placeCar(kOtherCar, parked, 0.0F);
    world.placeCar(kMyCar, {parked.x - length - 0.05F, parked.y}, 0.0F, {16.0F, 0.0F});
    CHECK(play(world, kSimHz / 2) == Kinds{CrimeKind::HitCar});
    CHECK(world.knockdowns() == 1);
}

TEST_CASE("driving into a standing car is a crime at 5 and 20 m/s, and not at 2 or 3.5") {
    // At 2 m/s the car is too slow for kCarBlowSpeed. At 3.5 m/s it is not, but
    // the blow is too soft for kCarBlowChange.
    for (const float speed : {2.0F, 3.5F, 5.0F, 20.0F}) {
        // The other car faces away, across the way, and toward the player.
        for (const float heading : {0.0F, kPi / 2.0F, kPi}) {
            for (const bool parked : {false, true}) {
                CAPTURE(speed);
                CAPTURE(heading);
                CAPTURE(parked);
                World world;
                getIn(world, kMyCar);
                if (parked) {
                    world.placeCar(kOtherCar, {0.0F, 0.0F}, heading);
                } else {
                    standingAiCar(world, {0.0F, 0.0F}, heading);
                }
                const float reach =
                    std::abs(std::sin(heading)) > 0.5F ? kCarHalfSize.y : kCarHalfSize.x;
                world.placeCar(kMyCar, {-kCarHalfSize.x - reach - 0.02F, 0.0F}, 0.0F,
                               {speed, 0.0F});
                const Kinds crimes = play(world, kSimHz / 2);
                CHECK(world.carPosition(kMyCar).x > -kCarHalfSize.x - reach); // it did hit
                CHECK(crimes == (speed > 4.0F ? Kinds{CrimeKind::HitCar} : Kinds{}));
            }
        }
    }
}

TEST_CASE("an AI car that hits the player's standing car is not the player's crime") {
    // The player's car faces away from the AI car, across its way, and toward it.
    for (const float heading : {0.0F, kPi / 2.0F, kPi}) {
        CAPTURE(heading);
        World world;
        getIn(world, kMyCar);
        world.placeCar(kMyCar, {0.0F, 0.0F}, heading);
        const Vec2 from{-(2.0F * kCarHalfSize.x) - 0.1F, 0.0F};
        const std::size_t ai = standingAiCar(world, from, 0.0F);
        world.placeCar(ai, from, 0.0F, {25.0F, 0.0F});
        CHECK(play(world, kSimHz / 2).empty());
        CHECK(world.carPosition(kMyCar).x > 1.0F);              // it was a hard hit
        CHECK(world.playerHealth().points < kMaxHealth - 5.0F); // for the player too
    }
}

TEST_CASE("an AI car that rams the player's moving car from behind is not the player's crime") {
    World world;
    getIn(world, kMyCar);
    const Vec2 from{-(2.0F * kCarHalfSize.x) - 0.1F, 0.0F};
    const std::size_t ai = standingAiCar(world, from, 0.0F);
    world.placeCar(kMyCar, {0.0F, 0.0F}, 0.0F, {10.0F, 0.0F});
    world.placeCar(ai, from, 0.0F, {28.0F, 0.0F});
    CHECK(play(world, kSimHz / 2).empty());
    // It rolled at 10 m/s, and it got faster. So the hit was hard.
    CHECK(world.carPosition(kMyCar).x > 6.0F);
}

TEST_CASE("driving into a wall is no crime, also with another car on the street") {
    World world;
    getIn(world, kMyCar);
    world.placeCar(kOtherCar, {kTestAreaHalfSize - 20.0F, 0.0F}, 0.0F, {3.0F, 0.0F}); // awake
    world.placeCar(kMyCar, {kTestAreaHalfSize - 4.0F, 0.0F}, 0.0F, {kCarTopSpeed, 0.0F});
    CHECK(play(world, kSimHz / 4).empty());
    CHECK(world.playerHealth().points < kMaxHealth - 50.0F);
}

// Takes the player out of the game, in one of the two ways.
void takeOut(World& world, WakeKind goesTo) {
    if (goesTo == WakeKind::Station) {
        world.arrestPlayer();
    } else {
        world.setPlayerHealth({.points = 0.0F});
    }
    CHECK(step(world).empty());
    REQUIRE(world.playerOut());
    REQUIRE(world.playerOut()->goesTo == goesTo);
}

TEST_CASE("a player who lies down or is under arrest commits no crime, whatever their car hits") {
    // A loop, not SUBCASEs: doctest does not combine two groups of SUBCASEs that
    // follow each other. So "under arrest" would never meet a person or a car.
    for (const WakeKind goesTo : {WakeKind::Clinic, WakeKind::Station}) {
        CAPTURE(goesTo == WakeKind::Station);
        for (const float speed : {9.0F, 20.0F}) {
            CAPTURE(speed);
            PersonScene scene(true);
            World& world = scene.world;
            takeOut(world, goesTo);
            scene.aimAtPerson(kMyCar, speed);
            CHECK(play(world, kSimHz / 2).empty());
            CHECK(world.killsByPlayer() + world.knockdowns() == 1);
        }
        World world;
        getIn(world, kMyCar);
        takeOut(world, goesTo);
        world.placeCar(kOtherCar, {0.0F, 0.0F}, 0.0F);
        world.placeCar(kMyCar, {-(2.0F * kCarHalfSize.x) - 0.1F, 0.0F}, 0.0F, {20.0F, 0.0F});
        CHECK(play(world, kSimHz / 2).empty());
        CHECK(world.carPosition(kOtherCar).x > 1.0F);
    }
}

TEST_CASE("a crash that knocks the player out is still their crime") {
    World world;
    getIn(world, kMyCar);
    world.setPlayerHealth({.points = 1.0F});
    world.placeCar(kOtherCar, {0.0F, 0.0F}, 0.0F);
    world.placeCar(kMyCar, {-(2.0F * kCarHalfSize.x) - 0.1F, 0.0F}, 0.0F, {25.0F, 0.0F});
    CHECK(play(world, kSimHz / 2) == Kinds{CrimeKind::HitCar});
    CHECK(world.playerDown());
}

TEST_CASE("crimes that did not happen are reported") {
    World world;
    REQUIRE(world.checkInvariants().empty());
    CrimeLog killing;
    killing.note(CrimeKind::KillPerson);
    killing.settle(CrimeKind::KillPerson, CrimeFate::Unseen);
    world.setCrimeLog(killing);
    CHECK(world.checkInvariants() ==
          std::vector<std::string>{"the player is blamed for a death they did not cause"});
    CrimeLog shooting;
    shooting.note(CrimeKind::Shooting);
    shooting.settle(CrimeKind::Shooting, CrimeFate::Unseen);
    world.setCrimeLog(shooting);
    CHECK(world.checkInvariants() == std::vector<std::string>{"more shootings than shots"});
    // The other way round is fine: a death may come while the player lies down.
    world.setCrimeLog({});
    world.giveWeapon(kAmmoPack);
    world.update(fireAt({30.0F, 0.0F}));
    REQUIRE(world.shotsFired() == 1);
    world.setCrimeLog({});
    CHECK(world.checkInvariants().empty());
}
