#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/weapon.hpp"
#include "core/headless.hpp"
#include "core/map/city_map.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/player.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// An empty city with no roads, so it has no parked cars. Its edge is solid.
CityMap emptyCity(float halfSize) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-halfSize, -halfSize};
    map.city.boundsMax = {halfSize, halfSize};
    return map;
}

// The car part of the script starts here: first the seek, then the drive,
// then the stop. The shoot part comes last (see kScriptShootStart).
constexpr std::uint64_t kSeekStart = kScriptOnFootFrames;
constexpr std::uint64_t kDriveStart = kSeekStart + kScriptSeekFrames;
constexpr std::uint64_t kStopStart = kDriveStart + kScriptDriveFrames;

// The test scene's car 0 stands about 7 m from the player's start.
constexpr std::size_t kNearCar = 0;

// A spot 1 m east of car 0's side: within kEnterRange, but not touching it.
// Car 0 faces south, so its side is half the car's width from its center.
Vec2 besideNearCar(const World& world) {
    const Vec2 car = world.carPosition(kNearCar);
    return {car.x + kCarHalfSize.y + 1.0F, car.y};
}

// Moves everyone to a far corner of the sample city, and returns the slots of
// the people. So a test can put the ones it needs where it wants them.
std::vector<std::size_t> sendEveryoneAway(World& world) {
    std::vector<std::size_t> people;
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        if (world.pedestrianActive(i)) {
            world.placePedestrian(i, {-90.0F + static_cast<float>(people.size()), -70.0F});
            people.push_back(i);
        }
    }
    return people;
}

} // namespace

TEST_CASE("a short headless run is ok and runs every frame") {
    World world;
    const HeadlessReport report = runHeadless(world, 600);
    CHECK(report.ok);
    CHECK(report.framesRun == 600);
    CHECK(report.violations.empty());
    CHECK(world.tick() == 600);
    CHECK(report.driveFrames == 0); // the first 22 s are all on foot
}

TEST_CASE("headless runs are deterministic") {
    World a;
    World b;
    // A full cycle, so the runs also drive and shoot.
    const HeadlessReport ra = runHeadless(a, kScriptCycleFrames);
    const HeadlessReport rb = runHeadless(b, kScriptCycleFrames);
    CHECK(ra.shotsFired > 0);
    // Exact float equality on purpose: the same inputs must give the same bits.
    REQUIRE(ra.finalCratePosition);
    REQUIRE(rb.finalCratePosition);
    CHECK(ra.finalCratePosition->x == rb.finalCratePosition->x);
    CHECK(ra.finalCratePosition->y == rb.finalCratePosition->y);
    CHECK(ra.finalCameraFocus.x == rb.finalCameraFocus.x);
    CHECK(ra.finalCameraFocus.y == rb.finalCameraFocus.y);
    CHECK(ra.finalPlayerPosition.x == rb.finalPlayerPosition.x);
    CHECK(ra.finalPlayerPosition.y == rb.finalPlayerPosition.y);
    CHECK(toJson(ra) == toJson(rb));
}

TEST_CASE("headless city runs are deterministic too") {
    const CityMap map = sampleMap();
    World a(map);
    World b(map);
    // A full cycle, so the runs also drive and shoot.
    const HeadlessReport ra = runHeadless(a, kScriptCycleFrames);
    const HeadlessReport rb = runHeadless(b, kScriptCycleFrames);
    CHECK(ra.shotsFired > 0);
    // Each shot is a crime. So the law had something to do in these runs.
    CHECK(ra.crimes >= ra.shotsFired);
    CHECK(ra.ok);
    CHECK(ra.finalPlayerPosition.x == rb.finalPlayerPosition.x);
    CHECK(ra.finalPlayerPosition.y == rb.finalPlayerPosition.y);
    CHECK(toJson(ra) == toJson(rb));
}

TEST_CASE("the JSON summary has the key fields") {
    World world;
    const std::string json = toJson(runHeadless(world, 10));
    CHECK(json.find("\"ok\":true") != std::string::npos);
    CHECK(json.find("\"frames_run\":10") != std::string::npos);
    CHECK(json.find("\"wall_contact_frames\":") != std::string::npos);
    CHECK(json.find("\"drive_frames\":0,") != std::string::npos);
    // The test scene has no pedestrians.
    CHECK(json.find("\"pedestrians\":0,\"peak_pedestrians\":0,") != std::string::npos);
    // Nor AI cars.
    CHECK(json.find("\"traffic_cars\":0,\"peak_traffic_cars\":0,") != std::string::npos);
    // Nor knockdowns.
    CHECK(json.find("\"knockdowns\":0,") != std::string::npos);
    // Nor shots: the script fires only in the last part of the cycle.
    CHECK(json.find("\"shots_fired\":0,\"people_hit\":0,\"kills\":0,\"kills_by_ai_cars\":0,"
                    "\"kills_by_player\":0,\"cash\":200,\"player_health\":100.000,\"armor\":0.000,"
                    "\"clinic_visits\":0,\"arrests\":0,\"fines\":0,\"crimes\":0,"
                    "\"crimes_seen\":0,\"crimes_reported\":0,"
                    "\"crimes_unseen\":0,\"calls_stopped\":0,\"wanted_level\":0,"
                    "\"peak_wanted_level\":0,\"chase_frames\":0,\"search_frames\":0,"
                    "\"chases_escaped\":0,") != std::string::npos);
    CHECK(json.find("\"camera\":[") != std::string::npos);
    CHECK(json.find("\"player\":[") != std::string::npos);
    CHECK(json.find("\"crate\":[") != std::string::npos);
    CHECK(json.front() == '{');
    CHECK(json.back() == '}');
}

TEST_CASE("the report counts the shots that the player fired") {
    World world;
    world.giveWeapon(kAmmoPack);
    InputState fire;
    fire.fire = true;
    world.update(fire);
    // The world's tick is one ahead now, so the report is not ok. The count
    // of the shots does not care.
    const HeadlessReport report = runHeadless(world, 10);
    CHECK(report.shotsFired == 1);
    CHECK(toJson(report).find("\"shots_fired\":1,") != std::string::npos);
    // Each shot is a crime of the player.
    CHECK(report.crimes == 1);
    CHECK(toJson(report).find("\"crimes\":1,") != std::string::npos);
}

TEST_CASE("the report counts the people who were hit and killed") {
    HeadlessReport report;
    report.peopleHit = 5;
    report.kills = 2;
    report.killsByAiCars = 1;
    report.killsByPlayer = 7;
    CHECK(toJson(report).find("\"people_hit\":5,\"kills\":2,\"kills_by_ai_cars\":1,"
                              "\"kills_by_player\":7,") != std::string::npos);

    World world(sampleMap());
    world.giveWeapon(kAmmoPack);
    world.update(InputState{});
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    // Two meters east of the player, on open ground. The player faces east.
    world.placePlayer({60.0F, 40.0F});
    world.placePedestrian(person, {62.0F, 40.0F});
    InputState fire;
    fire.fire = true;
    world.update(fire);
    REQUIRE(world.shots().back().target == ShotTarget::Person);
    world.setPedestrianHealth(person, Health{.points = 0.0F});
    const HeadlessReport run = runHeadless(world, 0);
    CHECK(run.peopleHit == 1);
    CHECK(run.kills == 0);
    world.update(InputState{});
    CHECK(runHeadless(world, 0).kills == 1);
    // The bullet only hurt them. setPedestrianHealth() took the rest, and it
    // names no cause. So nobody gets the blame.
    CHECK(runHeadless(world, 0).killsByAiCars == 0);
    CHECK(runHeadless(world, 0).killsByPlayer == 0);
}

TEST_CASE("the report counts the people whom the player killed") {
    World world(sampleMap());
    world.giveWeapon(kAmmoPack);
    world.update(InputState{});
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    // One bullet is enough for a person with so little health.
    world.placePlayer({60.0F, 40.0F});
    world.placePedestrian(person, {62.0F, 40.0F});
    world.setPedestrianHealth(person, Health{.points = 1.0F});
    InputState fire;
    fire.fire = true;
    world.update(fire);
    const HeadlessReport run = runHeadless(world, 0);
    CHECK(run.peopleHit == 1);
    CHECK(run.kills == 1);
    CHECK(run.killsByPlayer == 1);
    CHECK(run.killsByAiCars == 0);
}

TEST_CASE("the report counts the people whom AI cars killed, and not those of a police car") {
    World world(sampleMap());
    world.update(InputState{});
    std::size_t person = 0;
    while (!world.pedestrianActive(person)) {
        ++person;
    }
    std::size_t car = 0;
    HarmedBy cause = HarmedBy::Nobody;
    SUBCASE("an AI car") {
        while (!world.carIsTraffic(car)) {
            ++car;
        }
        cause = HarmedBy::AiCar;
    }
    SUBCASE("a police car") {
        while (!world.carIsPolice(car)) {
            ++car;
        }
        cause = HarmedBy::PoliceCar;
    }
    // The sample map has no lanes for AI cars, so take one out of the pool by
    // hand. On open ground, it drives east into the person, 2 cm ahead of it.
    const Vec2 at{60.0F, 40.0F};
    world.placePedestrian(person, at);
    const Vec2 behind{at.x - kPedestrianRadius - 0.02F - kCarHalfSize.x, at.y};
    world.activateCar(car, behind, 0.0F, 0);
    world.placeCar(car, behind, 0.0F, {12.0F, 0.0F});
    world.update(InputState{});
    const HeadlessReport run = runHeadless(world, 0);
    CHECK(run.kills == 1);
    CHECK(world.killsBy(cause) == 1);
    CHECK(run.killsByAiCars == (cause == HarmedBy::AiCar ? 1 : 0));
    CHECK(run.killsByPlayer == 0);
    CHECK(run.knockdowns == 0);
}

TEST_CASE("the report counts what became of the crimes") {
    HeadlessReport report;
    report.crimes = 9;
    report.crimesSeen = 1;
    report.crimesReported = 2;
    report.crimesUnseen = 3;
    report.callsStopped = 4;
    report.wantedLevel = 1;
    report.peakWantedLevel = 5;
    report.chaseFrames = 6;
    report.searchFrames = 7;
    report.chasesEscaped = 8;
    CHECK(toJson(report).find("\"crimes\":9,\"crimes_seen\":1,\"crimes_reported\":2,"
                              "\"crimes_unseen\":3,\"calls_stopped\":4,\"wanted_level\":1,"
                              "\"peak_wanted_level\":5,\"chase_frames\":6,\"search_frames\":7,"
                              "\"chases_escaped\":8,") != std::string::npos);
}

TEST_CASE("the report counts the frames of a search, and the escape at its end") {
    // Nobody comes. So the search waits 1800 steps for the police, and the last
    // of them already counts as hidden. By then the script sits in a car that
    // the police do not know. So the 600 steps of hiding take only half as long.
    constexpr std::uint64_t kSearch = 2098; // in the step after these it is over
    World world;
    world.startWanted(1);
    const HeadlessReport report = runHeadless(world, kSearch + 2, {}, false);
    CHECK(report.ok);
    CHECK(report.searchFrames == kSearch);
    CHECK(report.chaseFrames == 0);
    CHECK(report.wantedLevel == 0);
    CHECK(report.peakWantedLevel == 1);
    CHECK(report.chasesEscaped == 1);

    World higher;
    higher.startWanted(3);
    const HeadlessReport running = runHeadless(higher, 600);
    CHECK(running.ok);
    CHECK(running.wantedLevel == 3);
    CHECK(running.searchFrames == 600);
    CHECK(running.chasesEscaped == 0);
}

TEST_CASE("the report holds the player's cash at the end") {
    World world;
    world.dropCash(world.playerPosition(), 35);
    // The first step picks it up, before the script leads the player away.
    const HeadlessReport report = runHeadless(world, 10);
    CHECK(report.ok);
    CHECK(report.cash == kStartCash + 35);
    CHECK(toJson(report).find("\"cash\":235,") != std::string::npos);
}

TEST_CASE("the report holds the player's health at the end") {
    World world;
    world.setPlayerHealth(Health{.points = 40.0F});
    const HeadlessReport report = runHeadless(world, 10); // too short to heal
    CHECK(report.ok);
    CHECK(report.playerHealth == 40.0F);
    CHECK(toJson(report).find("\"player_health\":40.000,") != std::string::npos);
}

TEST_CASE("the report holds the player's armor at the end") {
    World world;
    world.setArmor(Armor{.points = 70.0F});
    const HeadlessReport report = runHeadless(world, 10);
    CHECK(report.ok);
    CHECK(report.armor == 70.0F);
    CHECK(toJson(report).find("\"armor\":70.000,") != std::string::npos);
}

TEST_CASE("the report counts the arrests and the fines") {
    World world;
    world.startWanted(5);
    world.arrestPlayer();
    const HeadlessReport report = runHeadless(world, kArrestedSteps + 10);
    CHECK(report.violations == std::vector<std::string>{});
    CHECK(report.arrests == 1);
    CHECK(report.fines == 40); // 20% of 200
    CHECK(report.cash == 160);
    CHECK(report.clinicVisits == 0);
    CHECK(toJson(report).find("\"clinic_visits\":0,\"arrests\":1,\"fines\":40,") !=
          std::string::npos);
}

TEST_CASE("a player who starts with 1 health visits the clinic, and the run is ok") {
    // The player heals before the script's first crash, so a run like CI's
    // often has no visit. Here a car hits the player in the first step. The
    // rest of the cycle then runs from the clinic: walls, a car and the gun.
    CityMap map = sampleMap();
    // In a house, as most real clinics are. So the script finds a wall there.
    map.places.push_back(MapPlace{.osmId = 1, .kind = PlaceKind::Clinic, .point = {-20.0F, 15.0F}});
    const auto run = [](World& world) {
        const Vec2 player = world.playerPosition();
        const float away = kCarHalfSize.x + kPlayerRadius + 0.05F;
        world.placeCar(kNearCar, {player.x - away, player.y}, 0.0F, {10.0F, 0.0F});
        world.setPlayerHealth({.points = 1.0F});
        const HeadlessReport report = runHeadless(world, kScriptCycleFrames);
        CHECK(report.violations == std::vector<std::string>{});
        CHECK(report.ok);
        CHECK(report.clinicVisits >= 1);
        CHECK(report.cash < kStartCash);
        CHECK(toJson(report).find("\"clinic_visits\":0") == std::string::npos);
    };
    SUBCASE("a city") {
        World world(map);
        run(world);
    }
    SUBCASE("the test scene") {
        World world;
        run(world);
    }
}

TEST_CASE("scripted input walks, runs, pushes, and sometimes zooms") {
    const World world; // the on-foot part does not read the world
    const auto input = [&world](std::uint64_t frame) { return scriptedInput(frame, world); };
    CHECK(input(0).move.x == doctest::Approx(1.0F));
    CHECK(input(0).zoom != 0.0F);
    CHECK(input(1).zoom == 0.0F);
    // The first lap of the square (8 s) walks. The second one runs.
    CHECK_FALSE(input(0).run);
    CHECK(input(std::uint64_t{8} * 60).run);
    // Then it runs north for 3 s, and back south for 3 s.
    const InputState north = input(std::uint64_t{16} * 60);
    CHECK(north.move.y == doctest::Approx(1.0F));
    CHECK(north.run);
    const InputState south = input(std::uint64_t{19} * 60);
    CHECK(south.move.y == doctest::Approx(-1.0F));
    CHECK(south.run);
    // Then the car part, and then the cycle starts again.
    CHECK(kSeekStart == std::uint64_t{22} * 60);
    CHECK(kScriptShootStart == std::uint64_t{41} * 60);
    CHECK(kScriptCycleFrames == std::uint64_t{47} * 60);
    CHECK(input(kScriptCycleFrames).move.x == doctest::Approx(1.0F));
    CHECK_FALSE(input(kScriptCycleFrames).run);
    // The next push goes west, then back east.
    CHECK(input(kScriptCycleFrames + (16 * 60)).move.x == doctest::Approx(-1.0F));
    CHECK(input(kScriptCycleFrames + (19 * 60)).move.x == doctest::Approx(1.0F));
    // On foot, the script never presses E or a pedal.
    for (std::uint64_t frame = 0; frame < kSeekStart; ++frame) {
        const InputState in = input(frame);
        REQUIRE_FALSE(in.enterExit);
        REQUIRE(in.drive.throttle == 0.0F);
        REQUIRE(in.drive.brake == 0.0F);
    }
}

TEST_CASE("the seek runs at a car in plain view and presses E only in range") {
    World world;
    // From the start, car 0 is the nearest. Its box is about 5.4 m away.
    const Vec2 car = world.carPosition(kNearCar);
    const InputState far = scriptedInput(kSeekStart + 1, world);
    const float length = std::hypot(car.x, car.y); // the start is the origin
    CHECK(far.move.x == doctest::Approx(car.x / length));
    CHECK(far.move.y == doctest::Approx(car.y / length));
    CHECK(far.run);
    CHECK_FALSE(far.enterExit);

    // 1 m from the car's side: E, and still toward the car's center (west).
    world.placePlayer(besideNearCar(world));
    const InputState near = scriptedInput(kSeekStart + 1, world);
    CHECK(near.enterExit);
    CHECK(near.move.x == doctest::Approx(-1.0F));
    CHECK(near.move.y == doctest::Approx(0.0F));
    // A player still on foot when the drive starts keeps seeking.
    CHECK(scriptedInput(kDriveStart + 1, world).enterExit);
    // In the stop part, a player on foot stands still and leaves E alone.
    // E would only get them back in.
    const InputState stop = scriptedInput(kStopStart + 1, world);
    CHECK_FALSE(stop.enterExit);
    CHECK(stop.move.x == 0.0F);
    CHECK(stop.move.y == 0.0F);
}

TEST_CASE("the seek runs at the nearest parked car, past a nearer AI car") {
    World world;
    // An AI car 3 m east of the start: much nearer than car 0. An AI drives
    // it, so the player may not take it.
    const std::size_t ai = world.parkedCarCount(); // the first traffic car
    const Vec2 aiAt{3.0F + kCarHalfSize.y, 0.0F};
    world.activateCar(ai, aiAt, std::numbers::pi_v<float> / 2.0F, 5);
    const Vec2 car = world.carPosition(kNearCar);
    const InputState seek = scriptedInput(kSeekStart + 1, world);
    const float length = std::hypot(car.x, car.y); // the start is the origin
    CHECK(seek.move.x == doctest::Approx(car.x / length));
    CHECK(seek.move.y == doctest::Approx(car.y / length));

    // 1 m west of the AI car's side, far from car 0. The seek presses E,
    // as it does next to any car. But the AI car keeps its driver.
    world.placePlayer({aiAt.x - kCarHalfSize.y - 1.0F, aiAt.y});
    const InputState beside = scriptedInput(kSeekStart + 1, world);
    CHECK(beside.enterExit);
    world.update(beside);
    CHECK_FALSE(world.playerCar().has_value());
    CHECK(world.carActive(ai));
}

TEST_CASE("the seek gets into a car when a building hides the nearest one") {
    World world;
    // The block north-east of the start. The player stands in front of the
    // middle of its south side. Car 0 is right behind it, so a run straight
    // at car 0 ends at the wall.
    constexpr std::size_t kBlock = 10;
    REQUIRE(kBlock < world.buildings().size());
    const Building block = world.buildings()[kBlock];
    const float half = block.size.y / 2.0F;
    const Vec2 start{block.center.x, block.center.y - half - 4.0F};
    world.placePlayer(start);
    world.placeCar(0, {block.center.x, block.center.y + half + 4.0F}, 0.0F);
    // Car 1 is farther away, in the open street to the west. The other two
    // are far off.
    world.placeCar(1, {start.x - 45.0F, start.y}, 0.0F);
    world.placeCar(2, {-100.0F, -100.0F}, 0.0F);
    world.placeCar(3, {100.0F, -100.0F}, 0.0F);
    REQUIRE(world.checkInvariants().empty());

    for (std::uint64_t frame = kSeekStart; frame < kDriveStart; ++frame) {
        world.update(scriptedInput(frame, world));
        REQUIRE(world.checkInvariants().empty());
    }
    CHECK(world.playerCar().has_value());
}

TEST_CASE("in a car, the script waits, drives hard, then stops and presses E") {
    World world;
    world.placePlayer(besideNearCar(world));
    world.update(scriptedInput(kSeekStart + 1, world)); // E gets the player in
    REQUIRE(world.playerCar() == kNearCar);
    const auto drive = [&world](std::uint64_t frame) { return scriptedInput(frame, world).drive; };

    // In the car before the drive starts: no pedal, and no E.
    CHECK(drive(kSeekStart + 2).throttle == 0.0F);
    CHECK(drive(kSeekStart + 2).brake == 0.0F);
    CHECK_FALSE(scriptedInput(kSeekStart + 2, world).enterExit);
    // Full throttle, straight.
    CHECK(drive(kDriveStart).throttle == 1.0F);
    CHECK(drive(kDriveStart).steer == 0.0F);
    CHECK(drive(kDriveStart).handbrake == 0.0F);
    // After 3 s, a hard right turn with the gas still down.
    CHECK(drive(kDriveStart + 180).throttle == 1.0F);
    CHECK(drive(kDriveStart + 180).steer == 1.0F);
    CHECK(drive(kDriveStart + 180).handbrake == 0.0F);
    // After 4.5 s, the same turn with the handbrake pulled: a drift.
    CHECK(drive(kDriveStart + 270).throttle == 1.0F);
    CHECK(drive(kDriveStart + 270).steer == 1.0F);
    CHECK(drive(kDriveStart + 270).handbrake == 1.0F);
    // After 5.5 s, the brake, and the handbrake is let go. After 8 s, the
    // gas and a hard left turn.
    CHECK(drive(kDriveStart + 330).brake == 1.0F);
    CHECK(drive(kDriveStart + 330).throttle == 0.0F);
    CHECK(drive(kDriveStart + 330).handbrake == 0.0F);
    CHECK(drive(kDriveStart + 480).throttle == 1.0F);
    CHECK(drive(kDriveStart + 480).steer == -1.0F);
    // The stop: both pedals, and E on every step. A player who is still in
    // the car goes on with that in the shoot part, and does not fire.
    for (std::uint64_t frame = kStopStart; frame < kScriptCycleFrames; ++frame) {
        const InputState in = scriptedInput(frame, world);
        REQUIRE(in.enterExit);
        REQUIRE(in.drive.throttle == 1.0F);
        REQUIRE(in.drive.brake == 1.0F);
        REQUIRE(in.drive.steer == 0.0F);
        REQUIRE_FALSE(in.fire);
    }
    // A player still in the car when the next cycle starts gets no pedals.
    CHECK(drive(kScriptCycleFrames + 1).throttle == 0.0F);
    CHECK_FALSE(scriptedInput(kScriptCycleFrames + 1, world).enterExit);
}

TEST_CASE(
    "a full script cycle touches a wall, steals a car, drives it hard, gets out, and shoots") {
    SUBCASE("the test scene") {
        World world;
        const std::vector<ParkedCar> parked = makeTestCars();
        // Watch the run from the side. An extra check sees the world after
        // every step, but cannot change it.
        std::optional<std::uint64_t> gotIn;
        std::optional<std::uint64_t> gotOut;
        float topSpeed = 0.0F;
        const ExtraCheck watch = [&](const World& w, std::uint64_t frame) {
            if (const std::optional<std::size_t> car = w.playerCar()) {
                gotIn = gotIn.value_or(frame);
                const Vec2 from = w.previousCarPosition(*car);
                const Vec2 to = w.carPosition(*car);
                const float speed =
                    std::hypot(to.x - from.x, to.y - from.y) * static_cast<float>(kSimHz);
                topSpeed = std::max(topSpeed, speed);
            } else if (gotIn && !gotOut) {
                gotOut = frame;
            }
            return std::vector<std::string>{};
        };
        const HeadlessReport report = runHeadless(world, kScriptCycleFrames, watch);
        CHECK(report.ok);
        CHECK(report.violations.empty());
        CHECK(report.wallContactFrames > 0);
        CHECK(report.driveFrames > 0);
        CHECK(report.shotsFired > 0);
        // The player got in during the seek, and out during the stop.
        REQUIRE(gotIn);
        REQUIRE(gotOut);
        CHECK(*gotIn >= kSeekStart);
        CHECK(*gotIn < kDriveStart);
        CHECK(*gotOut >= kStopStart);
        CHECK(*gotOut < kScriptShootStart);
        CHECK_FALSE(world.playerCar().has_value());
        // "Drive it hard": well above city speeds, but never past top speed.
        CHECK(topSpeed > 20.0F);
        CHECK(topSpeed <= kCarTopSpeed + kCarSpeedTolerance);
        // The stolen car really left its parking spot.
        const auto leftSpot = [&](std::size_t i) {
            return std::hypot(world.carPosition(i).x - parked[i].center.x,
                              world.carPosition(i).y - parked[i].center.y) > 10.0F;
        };
        CHECK(leftSpot(kNearCar));
    }
    SUBCASE("the sample city") {
        World world(sampleMap());
        REQUIRE(world.carIsParked(0)); // the city has a parked car
        const HeadlessReport report = runHeadless(world, kScriptCycleFrames);
        CHECK(report.ok);
        CHECK(report.violations.empty());
        CHECK(report.wallContactFrames > 0);
        CHECK(report.driveFrames > 0);
        CHECK(report.shotsFired > 0);
        CHECK_FALSE(world.playerCar().has_value());
        CHECK(report.peakPedestrians > 0);
        CHECK(report.peakPedestrians <= kMaxPedestrians);
        CHECK(report.pedestrians <= report.peakPedestrians);
    }
}

TEST_CASE("the shoot part stands still, fires for 1 s, and rests for 0.5 s") {
    const World world; // the test scene has no people
    for (std::uint64_t t = 0; t < kScriptShootFrames; ++t) {
        CAPTURE(t);
        const InputState in = scriptedInput(kScriptShootStart + t, world);
        REQUIRE(in.fire == (t % 90 < 60));
        REQUIRE_FALSE(in.aimPoint); // nobody to aim at: fire straight ahead
        REQUIRE(in.move.x == 0.0F);
        REQUIRE(in.move.y == 0.0F);
        REQUIRE_FALSE(in.enterExit);
    }
    // The parts before and after it do not fire.
    CHECK_FALSE(scriptedInput(kScriptShootStart - 1, world).fire);
    CHECK_FALSE(scriptedInput(kScriptCycleFrames, world).fire);
}

TEST_CASE("the shoot part aims at the closest person with a free line") {
    World world(sampleMap());
    world.update(InputState{}); // the first step brings the people
    const std::vector<std::size_t> people = sendEveryoneAway(world);
    REQUIRE(people.size() >= 2);
    const auto aimsAt = [&world](Vec2 person) {
        const std::optional<Vec2> aim = scriptedInput(kScriptShootStart, world).aimPoint;
        return aim && aim->x == person.x && aim->y == person.y;
    };
    // 5 m east of the house, which reaches from x = 10 to x = 20.
    world.placePlayer({25.0F, 10.0F});
    CHECK_FALSE(scriptedInput(kScriptShootStart, world).aimPoint); // all are far away

    // The closest one wins, in whichever slot they are.
    const Vec2 near{29.0F, 10.0F};
    const Vec2 far{25.0F, 18.0F};
    world.placePedestrian(people[0], far);
    CHECK(aimsAt(far));
    world.placePedestrian(people[1], near);
    CHECK(aimsAt(near));
    world.placePedestrian(people[0], near);
    world.placePedestrian(people[1], far);
    CHECK(aimsAt(near));

    // Behind the house stands a closer person than the far one. The house is
    // in the way, so the script leaves them alone.
    const Vec2 hidden{5.0F, 10.0F};
    const Vec2 fartherThanHidden{25.0F, 33.0F};
    world.placePedestrian(people[0], hidden);
    world.placePedestrian(people[1], fartherThanHidden);
    CHECK(aimsAt(fartherThanHidden));

    // Just inside the reach, and just past it.
    const Vec2 inside{25.0F + kScriptAimReach - 0.5F, 10.0F};
    world.placePedestrian(people[1], inside);
    CHECK(aimsAt(inside));
    world.placePedestrian(people[1], {25.0F + kScriptAimReach + 0.5F, 10.0F});
    CHECK_FALSE(scriptedInput(kScriptShootStart, world).aimPoint);
}

TEST_CASE("the shoot part never aims at someone who just died") {
    World world(sampleMap());
    world.update(InputState{});
    const std::vector<std::size_t> people = sendEveryoneAway(world);
    REQUIRE(people.size() >= 2);
    world.placePlayer({60.0F, 40.0F});
    world.placePedestrian(people[0], {60.0F, 45.0F});
    world.setPedestrianHealth(people[0], {.points = 0.0F});
    world.update(InputState{});
    REQUIRE_FALSE(world.pedestrianActive(people[0]));
    // The free slot still knows where they died, and nothing is in the way.
    const Vec2 died = world.pedestrianPosition(people[0]);
    REQUIRE(std::hypot(died.x - 60.0F, died.y - 40.0F) < 6.0F);
    REQUIRE(world.lineIsFree(world.playerPosition(), died));
    CHECK_FALSE(scriptedInput(kScriptShootStart, world).aimPoint);

    // A living person farther away is the target, not the dead one.
    const Vec2 alive{60.0F, 50.0F};
    world.placePedestrian(people[1], alive);
    const std::optional<Vec2> aim = scriptedInput(kScriptShootStart, world).aimPoint;
    REQUIRE(aim);
    CHECK(aim->x == alive.x);
    CHECK(aim->y == alive.y);
}

TEST_CASE("when two people are equally close, the shoot part aims at the lower index") {
    World world(sampleMap());
    world.update(InputState{});
    const std::vector<std::size_t> people = sendEveryoneAway(world);
    REQUIRE(people.size() >= 2);
    world.placePlayer({60.0F, 40.0F});
    // Whole numbers, so both distances are exactly 5 m.
    const Vec2 north{60.0F, 45.0F};
    const Vec2 south{60.0F, 35.0F};
    for (const bool firstInNorth : {true, false}) {
        CAPTURE(firstInNorth);
        const Vec2 first = firstInNorth ? north : south;
        world.placePedestrian(people[0], first);
        world.placePedestrian(people[1], firstInNorth ? south : north);
        const std::optional<Vec2> aim = scriptedInput(kScriptShootStart, world).aimPoint;
        REQUIRE(aim);
        CHECK(aim->y == first.y);
    }
}

TEST_CASE("the shoot part kills a person in plain view") {
    World world(sampleMap());
    world.update(InputState{});
    const std::vector<std::size_t> people = sendEveryoneAway(world);
    REQUIRE_FALSE(people.empty());
    world.placePlayer({60.0F, 40.0F});
    world.placePedestrian(people[0], {60.0F, 48.0F});
    world.giveWeapon(kAmmoPack);
    for (std::uint64_t t = 0; t < kScriptShootFrames; ++t) {
        world.update(scriptedInput(kScriptShootStart + t, world));
        REQUIRE(world.checkInvariants().empty());
    }
    CHECK(world.kills() >= 1);
}

TEST_CASE("a headless run hands out the gun when a shoot part starts") {
    // The player's ammo after each frame. -1 stands for "no gun".
    std::vector<int> ammo;
    const ExtraCheck watch = [&ammo](const World& world, std::uint64_t /*frame*/) {
        ammo.push_back(world.weapon().hasGun ? world.weapon().ammo : -1);
        return std::vector<std::string>{};
    };
    // With no cars to steal, the player is on foot all the time.
    World world(emptyCity(10.0F));
    const std::uint64_t frames = 2 * kScriptCycleFrames;
    SUBCASE("a player with no gun") {
        REQUIRE(runHeadless(world, frames, watch, false).ok);
        CHECK(ammo[kScriptShootStart - 1] == -1);
        CHECK(ammo[kScriptShootStart] >= kAmmoPack - 1); // the first shot may be out
        // One part does not empty the pack. The next part gets a new one on top.
        const int left = ammo[kScriptCycleFrames];
        CHECK(left > 0);
        CHECK(left < kAmmoPack);
        CHECK(ammo[kScriptCycleFrames + kScriptShootStart - 1] == left);
        CHECK(ammo[kScriptCycleFrames + kScriptShootStart] >= left + kAmmoPack - 1);
    }
    SUBCASE("a player with plenty of ammo gets no more") {
        world.giveWeapon(kMaxAmmo);
        REQUIRE(runHeadless(world, frames, watch, false).ok);
        CHECK(std::ranges::is_sorted(ammo, std::ranges::greater{})); // it only goes down
        CHECK(ammo.back() < kMaxAmmo);
    }
}

TEST_CASE("a full script cycle with no shot fails") {
    // A gun that must wait longer than the run before it can fire.
    const Weapon jammed{.hasGun = true, .ammo = kAmmoPack, .stepsUntilShot = 1'000'000};
    World world;
    world.setWeapon(jammed);
    const HeadlessReport report = runHeadless(world, kScriptCycleFrames);
    CHECK_FALSE(report.ok);
    CHECK(report.shotsFired == 0);
    REQUIRE(report.violations.size() == 1);
    CHECK(report.violations.front() == "the player never fired in a full script cycle");

    // With the rule off (main() does this for --player-at), the same run is ok.
    World freeStart;
    freeStart.setWeapon(jammed);
    CHECK(runHeadless(freeStart, kScriptCycleFrames, {}, false).ok);
}

TEST_CASE("a full script cycle with no wall contact and no drive fails") {
    // A big empty city with no cars: the script never takes the player near
    // its edge, and there is no car to steal.
    const CityMap map = emptyCity(500.0F);

    // One frame short of a cycle, the missing contact is not an error yet.
    World shortRun(map);
    const HeadlessReport ok = runHeadless(shortRun, kScriptCycleFrames - 1);
    CHECK(ok.ok);
    CHECK(ok.wallContactFrames == 0);
    CHECK(ok.driveFrames == 0);

    World fullRun(map);
    const HeadlessReport report = runHeadless(fullRun, kScriptCycleFrames);
    CHECK_FALSE(report.ok);
    CHECK(report.framesRun == kScriptCycleFrames);
    CHECK(report.wallContactFrames == 0);
    CHECK(report.driveFrames == 0);
    REQUIRE(report.violations.size() == 2);
    CHECK(report.violations[0] == "the player never touched a solid in a full script cycle");
    CHECK(report.violations[1] == "the player never drove in a full script cycle");

    // With the rule off (main() does this for --player-at), the same run is ok.
    World freeStart(map);
    const HeadlessReport allowed = runHeadless(freeStart, kScriptCycleFrames, {}, false);
    CHECK(allowed.ok);
    CHECK(allowed.framesRun == kScriptCycleFrames);
    CHECK(allowed.wallContactFrames == 0);
    CHECK(allowed.driveFrames == 0);
    CHECK(allowed.violations.empty());
}

TEST_CASE("a full script cycle that touches a wall but never drives fails") {
    // A small city with no cars. The walk reaches its solid edge at once.
    World world(emptyCity(10.0F));
    const HeadlessReport report = runHeadless(world, kScriptCycleFrames);
    CHECK_FALSE(report.ok);
    CHECK(report.wallContactFrames > 0);
    CHECK(report.driveFrames == 0);
    REQUIRE(report.violations.size() == 1);
    CHECK(report.violations.front() == "the player never drove in a full script cycle");
}

TEST_CASE("a full script cycle in a city with no pedestrian nearby fails") {
    // A big empty city with one street, far from the start. Its sidewalks
    // are out of the script's reach, so no pedestrian ever appears.
    CityMap map = emptyCity(500.0F);
    Road road;
    road.kind = "residential";
    road.drivable = true;
    road.width = 6.0F;
    road.points = {{400.0F, 400.0F}, {450.0F, 400.0F}};
    map.roads.push_back(road);
    // Sidewalks follow the road graph, so the street needs its graph edge.
    map.graph.nodes = {{400.0F, 400.0F}, {450.0F, 400.0F}};
    map.graph.edges = {{.from = 0, .to = 1, .length = 50.0F, .road = 0}};

    World world(map);
    REQUIRE(world.hasSidewalks());
    const HeadlessReport report = runHeadless(world, kScriptCycleFrames);
    CHECK_FALSE(report.ok);
    CHECK(report.peakPedestrians == 0);
    REQUIRE(report.violations.size() == 3);
    CHECK(report.violations[2] == "no pedestrians in a full script cycle");

    // With the rule off (main() does this for --player-at), the same run is ok.
    World freeStart(map);
    const HeadlessReport allowed = runHeadless(freeStart, kScriptCycleFrames, {}, false);
    CHECK(allowed.ok);
    CHECK(allowed.violations.empty());
}

TEST_CASE("a full script cycle in a city with no AI car nearby fails") {
    // A big empty city with a square of two-way streets, far from the
    // start. AI cars may drive there, but it is out of the script's reach,
    // so no AI car ever appears.
    CityMap map = emptyCity(500.0F);
    map.graph.nodes = {{300.0F, 300.0F}, {450.0F, 300.0F}, {450.0F, 450.0F}, {300.0F, 450.0F}};
    for (std::size_t k = 0; k < 4; ++k) {
        const std::size_t next = (k + 1) % 4;
        Road road;
        road.kind = "residential";
        road.drivable = true;
        road.width = 6.0F;
        road.points = {map.graph.nodes[k], map.graph.nodes[next]};
        map.roads.push_back(road);
        map.graph.edges.push_back({.from = k, .to = next, .length = 150.0F, .road = k});
        map.graph.edges.push_back({.from = next, .to = k, .length = 150.0F, .road = k});
    }

    World world(map);
    REQUIRE(world.hasTrafficLanes());
    const HeadlessReport report = runHeadless(world, kScriptCycleFrames);
    CHECK_FALSE(report.ok);
    CHECK(report.peakTrafficCars == 0);
    REQUIRE_FALSE(report.violations.empty());
    CHECK(report.violations.back() == "no traffic in a full script cycle");

    // With the rule off (main() does this for --player-at), the same run is ok.
    World freeStart(map);
    const HeadlessReport allowed = runHeadless(freeStart, kScriptCycleFrames, {}, false);
    CHECK(allowed.ok);
    CHECK(allowed.violations.empty());
}

TEST_CASE("a car that breaks a rule fails the headless run") {
    World world;
    constexpr std::size_t kEastCar = 1; // on the open east-west street
    SUBCASE("a car inside a solid before the first step") {
        world.placeCar(kEastCar, world.buildings().front().center, 0.0F);
        const HeadlessReport report = runHeadless(world, 600);
        CHECK_FALSE(report.ok);
        CHECK(report.framesRun == 0);
        REQUIRE(report.violations.size() == 1);
        CHECK(report.violations.front() == "before frame 0: car 1 is inside a solid");
    }
    SUBCASE("a car thrown faster than top speed") {
        // Thrown west, along its street. The first step moves it too far.
        const float tooFast = kCarTopSpeed + (2.0F * kCarSpeedTolerance);
        world.placeCar(kEastCar, world.carPosition(kEastCar), world.carHeading(kEastCar),
                       {-tooFast, 0.0F});
        const HeadlessReport report = runHeadless(world, 600);
        CHECK_FALSE(report.ok);
        CHECK(report.framesRun == 1);
        REQUIRE(report.violations.size() == 1);
        CHECK(report.violations.front() == "frame 0: car 1 moves faster than top speed");
        CHECK(toJson(report).find(R"("ok":false)") != std::string::npos);
    }
}

TEST_CASE("a player that starts inside a solid fails before frame 0") {
    World world;
    REQUIRE_FALSE(world.buildings().empty());
    world.placePlayer(world.buildings().front().center); // deep inside a box
    const HeadlessReport report = runHeadless(world, 600);
    CHECK_FALSE(report.ok);
    CHECK(report.framesRun == 0); // no step ran
    CHECK(world.tick() == 0);
    REQUIRE(report.violations.size() == 1);
    CHECK(report.violations.front() == "before frame 0: player is inside a solid");
}

TEST_CASE("non-finite positions become null, so the JSON stays valid") {
    HeadlessReport report;
    report.finalCratePosition = Vec2{std::numeric_limits<float>::quiet_NaN(), 1.0F};
    const std::string json = toJson(report);
    CHECK(json.find("\"crate\":[null,1.000]") != std::string::npos);
    CHECK(json.find("nan") == std::string::npos);
}

TEST_CASE("headless mode stops at the first broken invariant") {
    World world;
    constexpr std::uint64_t kBreakFrame = 42;
    int calls = 0;
    // This check breaks on purpose at one known frame.
    const ExtraCheck breakAtFrame = [&calls](const World& /*world*/, std::uint64_t frame) {
        ++calls;
        std::vector<std::string> broken;
        if (frame == kBreakFrame) {
            broken.emplace_back("test rule broken");
        }
        return broken;
    };

    const HeadlessReport report = runHeadless(world, 600, breakAtFrame);

    CHECK_FALSE(report.ok);
    CHECK(report.framesRequested == 600);
    CHECK(report.framesRun == kBreakFrame + 1); // frames 0..42 ran, then it stopped
    CHECK(world.tick() == kBreakFrame + 1);
    CHECK(calls == static_cast<int>(kBreakFrame) + 1); // no frame ran after the break
    REQUIRE(report.violations.size() == 1);
    CHECK(report.violations.front() == "frame 42: test rule broken");
    CHECK(toJson(report).find(R"("ok":false)") != std::string::npos);
}

TEST_CASE("an extra check that never fails keeps the run ok") {
    World world;
    const HeadlessReport report = runHeadless(
        world, 120, [](const World&, std::uint64_t) { return std::vector<std::string>{}; });
    CHECK(report.ok);
    CHECK(report.framesRun == 120);
}
