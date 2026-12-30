#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/clinic.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/garden_wall.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/player.hpp"
#include "core/seek_route.hpp"
#include "core/spawn.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kNorth = std::numbers::pi_v<float> / 2.0F;
const std::string kWokeInSolid = "player woke up in a solid";

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

bool samePoint(Vec2 a, Vec2 b) {
    return a.x == b.x && a.y == b.y; // the same bits, not just close
}

bool reports(const std::vector<std::string>& broken, const std::string& rule) {
    return std::ranges::find(broken, rule) != broken.end();
}

// Steps the world, and checks every rule after each step.
void play(World& world, const InputState& input, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(input);
        REQUIRE(world.checkInvariants() == std::vector<std::string>{});
    }
}

// The player's health runs out, and they lie down for the whole 3 s. The next
// step wakes them up.
void passOut(World& world) {
    world.setPlayerHealth({.points = 0.0F});
    play(world, {}, 1 + kPlayerDownSteps);
    REQUIRE(world.playerDownSteps() == kPlayerDownSteps);
}

// The player is under arrest for the whole 2 s. The next step wakes them up.
void sitOutArrest(World& world) {
    world.arrestPlayer();
    REQUIRE(world.playerArrested());
    play(world, {}, kArrestedSteps);
    REQUIRE(world.playerOut());
    REQUIRE(world.playerOut()->steps == kArrestedSteps);
}

// Puts the player into the parked car closest to them.
std::size_t getIntoNearestCar(World& world) {
    std::size_t best = 0;
    for (std::size_t i = 0; i < world.carCount(); ++i) {
        if (world.carIsParked(i) &&
            distanceBetween(world.carPosition(i), world.playerPosition()) <
                distanceBetween(world.carPosition(best), world.playerPosition())) {
            best = i;
        }
    }
    const float side = world.carHeading(best) + kNorth; // to the left of the car
    const float away = kCarHalfSize.y + kSpawnClearance;
    const Vec2 car = world.carPosition(best);
    world.placePlayer({car.x + (away * std::cos(side)), car.y + (away * std::sin(side))});
    InputState press;
    press.enterExit = true;
    play(world, press, 1);
    REQUIRE(world.playerCar() == best);
    return best;
}

constexpr Vec2 kWestClinic{-300.0F, -20.0F};
constexpr Vec2 kEastClinic{300.0F, -20.0F};

// Four streets in a ring, 800 m by 200 m, with sidewalks, and with lanes both
// ways for AI cars. Each clinic lies 20 m south of the south street.
CityMap ringCity(const std::vector<MapPlace>& places) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-450.0F, -50.0F};
    map.city.boundsMax = {450.0F, 250.0F};
    map.graph.nodes = {{-400.0F, 0.0F}, {400.0F, 0.0F}, {400.0F, 200.0F}, {-400.0F, 200.0F}};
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
    map.places = places;
    return map;
}

CityMap twoClinics() {
    return ringCity({{.osmId = 1, .kind = PlaceKind::Clinic, .point = kWestClinic},
                     {.osmId = 2, .kind = PlaceKind::Hospital, .point = kEastClinic}});
}

// A clinic in the west, and a police station at both ends.
CityMap twoStations() {
    return ringCity({{.osmId = 1, .kind = PlaceKind::Clinic, .point = kWestClinic},
                     {.osmId = 2, .kind = PlaceKind::Police, .point = {-200.0F, -20.0F}},
                     {.osmId = 3, .kind = PlaceKind::Police, .point = {200.0F, -20.0F}}});
}

// A city with no roads. One building fills all of it, so no spot is free.
CityMap cityOfWalls() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-10.0F, -10.0F};
    map.city.boundsMax = {10.0F, 10.0F};
    MapBuilding house;
    house.height = 6.0F;
    house.footprint = {{-10.0F, -10.0F}, {10.0F, -10.0F}, {10.0F, 10.0F}, {-10.0F, 10.0F}};
    map.buildings.push_back(house);
    return map;
}

} // namespace

TEST_CASE("each clinic and hospital gives the closest sidewalk spot") {
    const CityMap map = twoClinics();
    const CollisionMap solids = makeCollisionMap(map, {});
    const std::vector<Vec2> spots = findWakeSpots(map, solids, {1.0F, 2.0F}, WakeKind::Clinic);
    REQUIRE(spots.size() == 2);
    const std::vector<Vec2> clinics{kWestClinic, kEastClinic};
    for (std::size_t i = 0; i < spots.size(); ++i) {
        CAPTURE(i);
        CHECK(canStandAt(map, solids, spots[i]));
        CHECK(std::abs(spots[i].x - clinics[i].x) <= kSidewalkSpotSpacing);
        // South of the street, on its sidewalk: the side where the clinic is.
        CHECK(spots[i].y < -(map.roads[0].width / 2.0F));
        CHECK(spots[i].y > -(map.roads[0].width / 2.0F) - 3.0F);
    }
}

TEST_CASE("without a clinic near a sidewalk, the default start is the only spot") {
    constexpr Vec2 kStart{1.0F, 2.0F};
    CityMap map = ringCity({});
    CHECK(samePoint(findWakeSpots(map, makeCollisionMap(map, {}), kStart, WakeKind::Clinic).at(0),
                    kStart));

    // A clinic with no street within kSpawnSearchRadius does not count.
    map.places = twoClinics().places;
    map.roads.clear();
    const std::vector<Vec2> spots =
        findWakeSpots(map, makeCollisionMap(map, {}), kStart, WakeKind::Clinic);
    REQUIRE(spots.size() == 1);
    CHECK(samePoint(spots[0], kStart));
}

TEST_CASE("a police station is a place to wake up, but never a clinic") {
    CHECK(wakeKindOf(PlaceKind::Clinic) == WakeKind::Clinic);
    CHECK(wakeKindOf(PlaceKind::Hospital) == WakeKind::Clinic);
    CHECK(wakeKindOf(PlaceKind::Police) == WakeKind::Station);

    constexpr Vec2 kStart{1.0F, 2.0F};
    CityMap map = ringCity({{.osmId = 1, .kind = PlaceKind::Clinic, .point = kWestClinic},
                            {.osmId = 2, .kind = PlaceKind::Police, .point = kEastClinic}});
    const CollisionMap solids = makeCollisionMap(map, {});
    const std::vector<Vec2> clinics = findWakeSpots(map, solids, kStart, WakeKind::Clinic);
    REQUIRE(clinics.size() == 1);
    CHECK(distanceBetween(clinics[0], kWestClinic) < 20.0F);
    const std::vector<Vec2> stations = findWakeSpots(map, solids, kStart, WakeKind::Station);
    REQUIRE(stations.size() == 1);
    CHECK(distanceBetween(stations[0], kEastClinic) < 20.0F);

    // The player falls right next to the station, and still wakes up far away.
    World world(map);
    REQUIRE(world.clinicSpots().size() == 1);
    world.placePlayer(stations[0]);
    passOut(world);
    play(world, {}, 1);
    CHECK(distanceBetween(world.playerPosition(), clinics[0]) < 0.001F);

    // With no station, the only station spot is the default start.
    map.places.pop_back();
    const std::vector<Vec2> none = findWakeSpots(map, solids, kStart, WakeKind::Station);
    REQUIRE(none.size() == 1);
    CHECK(samePoint(none[0], kStart));
}

TEST_CASE("the closest wake spot wins") {
    const std::vector<Vec2> spots{{-10.0F, 0.0F}, {10.0F, 0.0F}, {0.0F, 30.0F}};
    CHECK(samePoint(closestWakeSpot(spots, {1.0F, 0.0F}), spots[1]));
    CHECK(samePoint(closestWakeSpot(spots, {0.0F, 29.0F}), spots[2]));
    CHECK(samePoint(closestWakeSpot(spots, {0.0F, 0.0F}), spots[0])); // a tie: the first one
    CHECK(samePoint(closestWakeSpot({}, {3.0F, 4.0F}), {3.0F, 4.0F}));
    // A broken place still gives a real spot.
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
    CHECK(samePoint(closestWakeSpot(spots, {kNan, 0.0F}), spots[0]));
}

TEST_CASE("a player whose health ran out wakes up at the closest clinic") {
    World world(twoClinics());
    REQUIRE(world.clinicSpots().size() == 2);
    for (const std::size_t closest : {std::size_t{1}, std::size_t{0}}) {
        CAPTURE(closest);
        const float side = closest == 1 ? 1.0F : -1.0F;
        world.placePlayer({side * 40.0F, 100.0F});
        world.setWallet(Wallet{.startCash = 126});
        world.giveWeapon(kAmmoPack);
        world.setArmor(Armor{.points = 40.0F});
        passOut(world);
        CHECK(world.cash() == 126); // the clinic takes nothing before the move
        CHECK(world.weapon().hasGun);
        const std::uint64_t tick = world.tick();
        const std::uint64_t visits = world.clinicVisits();
        play(world, {}, 1);

        const Vec2 spot = world.clinicSpots()[closest];
        CHECK(distanceBetween(world.playerPosition(), spot) < 0.001F);
        CHECK_FALSE(world.playerCar());
        CHECK_FALSE(world.playerDown());
        CHECK(world.playerHealth().points == kMaxHealth);
        CHECK(world.cash() == 100); // 20% of 126 is 25.2, rounded up
        CHECK_FALSE(world.weapon().hasGun);
        CHECK(world.weapon().ammo == 0);
        CHECK(world.armor().points == 0.0F);
        CHECK(world.clinicVisits() == visits + 1);
        REQUIRE(world.lastWakeVisit());
        CHECK(world.lastWakeVisit()->fee == 26);
        CHECK(world.lastWakeVisit()->tick == tick);
        CHECK(distanceBetween(world.lastWakeVisit()->at, spot) < 0.001F);
        // The view jumps along. It does not glide across the city.
        CHECK(distanceBetween(world.cameraFocus(), spot) < 0.1F);
        CHECK(distanceBetween(world.previousCameraFocus(), spot) < 0.1F);
        CHECK(distanceBetween(world.previousPlayerPosition(), spot) < 0.001F);
    }
}

TEST_CASE("an arrested player wakes up at the closest police station") {
    World world(twoStations());
    REQUIRE(world.stationSpots().size() == 2);
    for (const std::size_t closest : {std::size_t{1}, std::size_t{0}}) {
        CAPTURE(closest);
        world.placePlayer({closest == 1 ? 40.0F : -40.0F, 100.0F});
        world.setWallet(Wallet{.startCash = 126});
        world.giveWeapon(kAmmoPack);
        world.setArmor(Armor{.points = 40.0F});
        // The next step would heal this player.
        world.setPlayerHealth({.points = 37.0F, .stepsSinceHarm = kHealWaitSteps});
        world.startWanted(3);
        sitOutArrest(world);
        CHECK_FALSE(world.playerDown());
        CHECK_FALSE(world.playerDownSteps());
        CHECK(world.playerHealth().points == 37.0F);
        CHECK(world.cash() == 126); // the fine comes with the move
        CHECK(world.weapon().hasGun);
        const std::uint64_t tick = world.tick();
        const std::uint64_t arrests = world.arrests();
        play(world, {}, 1);

        const Vec2 spot = world.stationSpots()[closest];
        CHECK(distanceBetween(world.playerPosition(), spot) < 0.001F);
        CHECK_FALSE(world.playerArrested());
        CHECK(world.playerHasControl());
        CHECK(world.playerHealth().points < 37.1F); // one step of healing by now
        CHECK(world.cash() == 110);                 // 12% of 126 is 15.1, rounded up
        CHECK_FALSE(world.weapon().hasGun);
        CHECK(world.weapon().ammo == 0);
        CHECK(world.armor().points == 0.0F);
        CHECK(world.wanted().level() == 0);
        CHECK(world.arrests() == arrests + 1);
        CHECK(world.clinicVisits() == 0);
        REQUIRE(world.lastWakeVisit());
        CHECK(world.lastWakeVisit()->kind == WakeKind::Station);
        CHECK(world.lastWakeVisit()->fee == 16);
        CHECK(world.lastWakeVisit()->tick == tick);
        CHECK(distanceBetween(world.cameraFocus(), spot) < 0.1F);
        CHECK(distanceBetween(world.previousCameraFocus(), spot) < 0.1F);
    }
}

TEST_CASE("an arrested player stands still, and nothing hurts them") {
    World world;
    world.setArmor(Armor{.points = 5.0F});
    world.giveWeapon(kAmmoPack);
    world.arrestPlayer();
    world.dropCash(world.playerPosition(), 30);
    const Vec2 at = world.playerPosition();
    InputState keys;
    keys.move = {1.0F, 0.0F};
    keys.run = true;
    keys.fire = true;
    keys.enterExit = true;
    keys.buy = true;
    keys.buyArmor = true;
    for (int i = 1; i <= kArrestedSteps; ++i) {
        world.harmPlayer(1000.0F);
        world.arrestPlayer(); // a second arrest does not start the 2 s again
        play(world, keys, 1);
        REQUIRE(world.playerArrested());
        REQUIRE(world.playerOut()->steps == i);
        REQUIRE(distanceBetween(world.playerPosition(), at) < 0.001F);
    }
    CHECK(world.shotsFired() == 0);
    CHECK(world.playerHealth().points == kMaxHealth);
    CHECK(world.armor().points == 5.0F);
    CHECK(world.cash() == kStartCash);
    CHECK(world.cashDrops().size() == 1);
}

TEST_CASE("a car hurts no arrested player") {
    World world;
    world.arrestPlayer();
    const float away = kCarHalfSize.x + kPlayerRadius + 0.05F;
    world.placeCar(0, {-away, 0.0F}, 0.0F, {20.0F, 0.0F});
    play(world, {}, kSimHz);
    CHECK(world.playerPosition().x > 1.0F); // it did hit them
    CHECK(world.playerHealth().points == kMaxHealth);
    CHECK(world.playerArrested());
}

TEST_CASE("an arrest does nothing to a player who lies down") {
    World world(twoStations());
    world.placePlayer({40.0F, 100.0F}); // a station is closer than the clinic
    world.startWanted(5);
    world.setPlayerHealth({.points = 0.0F});
    play(world, {}, 10);
    REQUIRE(world.playerDownSteps() == 9);
    world.arrestPlayer();
    CHECK_FALSE(world.playerArrested());
    CHECK(world.playerDownSteps() == 9);
    play(world, {}, kPlayerDownSteps - 9 + 1);
    CHECK(world.clinicVisits() == 1);
    CHECK(world.arrests() == 0);
    CHECK(distanceBetween(world.playerPosition(), world.clinicSpots()[0]) < 0.001F);
    CHECK(world.playerHealth().points == kMaxHealth);
    CHECK(world.wallet().paidInFines == 0);
    CHECK(world.wallet().paidAtClinic == 40);
}

TEST_CASE("without a police station an arrested player wakes up at the default start") {
    World world(twoClinics());
    const Vec2 start = world.playerPosition();
    world.placePlayer({-200.0F, 100.0F});
    sitOutArrest(world);
    play(world, {}, 1);
    CHECK(distanceBetween(world.playerPosition(), start) < 0.001F);
    CHECK(world.cash() == kStartCash); // nobody wanted them, so there is no fine
}

TEST_CASE("without a clinic the player wakes up at the default start") {
    SUBCASE("a city") {
        World world(ringCity({}));
        const Vec2 start = world.playerPosition();
        world.placePlayer({-200.0F, 100.0F});
        passOut(world);
        play(world, {}, 1);
        CHECK(distanceBetween(world.playerPosition(), start) < 0.001F);
        CHECK(world.cash() == kStartCash - clinicFee(kStartCash));
    }
    SUBCASE("the test scene") {
        World world;
        world.placePlayer({30.0F, 0.0F});
        passOut(world);
        play(world, {}, 1);
        CHECK(distanceBetween(world.playerPosition(), kTestPlayerStart) < 0.001F);
        CHECK(world.cash() == kStartCash - clinicFee(kStartCash));
        play(world, {}, 10 * kSimHz);
    }
}

TEST_CASE("a player who is out in a car wakes up on foot, and the car stays") {
    WakeKind kind = WakeKind::Clinic;
    SUBCASE("no health left") {
    }
    SUBCASE("an arrest") {
        kind = WakeKind::Station;
    }
    World world(kind == WakeKind::Clinic ? twoClinics() : twoStations());
    world.placePlayer({60.0F, -8.0F});
    const std::size_t car = getIntoNearestCar(world);
    // The car rolls on in the open middle of the ring until it stops.
    world.placeCar(car, {60.0F, 80.0F}, 0.0F, {20.0F, 0.0F});
    if (kind == WakeKind::Clinic) {
        passOut(world);
    } else {
        sitOutArrest(world);
    }
    const Vec2 stopped = world.carPosition(car);
    CHECK(stopped.x > 70.0F);
    CHECK(distanceBetween(stopped, world.previousCarPosition(car)) < 0.001F);
    CHECK(world.playerCar() == car);
    play(world, {}, 1);
    CHECK_FALSE(world.playerCar());
    const Vec2 spot = kind == WakeKind::Clinic ? world.clinicSpots()[1] : world.stationSpots()[1];
    CHECK(distanceBetween(world.playerPosition(), spot) < 0.001F);
    CHECK(world.playerHealth().points == kMaxHealth);
    CHECK_FALSE(world.weapon().hasGun);
    // The view is right over the player, with no zoom left from the drive.
    CHECK(distanceBetween(world.cameraFocus(), world.playerPosition()) < 0.1F);
    CHECK(world.cameraDistance() == world.cameraBaseDistance());
    CHECK(world.previousCameraDistance() == world.cameraBaseDistance());
    play(world, {}, kSimHz);
    CHECK(distanceBetween(world.carPosition(car), stopped) < 0.01F);

    // The player is back in the world: they can walk.
    const Vec2 before = world.playerPosition();
    InputState walk;
    walk.move = {1.0F, 0.0F};
    play(world, walk, kSimHz);
    CHECK(world.playerPosition().x > before.x + 1.0F);
}

TEST_CASE("something on the clinic spot moves the player to a free spot next to it") {
    World world(twoClinics());
    const Vec2 spot = world.clinicSpots()[1];
    world.placePlayer({250.0F, 100.0F});
    play(world, {}, 1); // the streets fill up

    SUBCASE("a parked car") {
        world.placeCar(0, spot, 0.0F);
        passOut(world);
        REQUIRE(world.touchesCar(spot, kPlayerRadius));
        play(world, {}, 1);
        CHECK_FALSE(world.touchesCar(world.playerPosition(), kPlayerRadius));
    }
    SUBCASE("a person") {
        passOut(world);
        std::optional<std::size_t> person;
        for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
            if (world.pedestrianActive(i)) {
                person = i;
            }
        }
        REQUIRE(person);
        world.placePedestrian(*person, spot);
        world.update({});
        CHECK_FALSE(reports(world.checkInvariants(), kWokeInSolid));
        REQUIRE(world.pedestrianActive(*person));
        CHECK(distanceBetween(world.playerPosition(), world.previousPedestrianPosition(*person)) >
              kPlayerRadius + kPedestrianRadius);
    }
    const float moved = distanceBetween(world.playerPosition(), spot);
    CHECK(moved > 0.5F);
    CHECK(moved < 3.0F);
    CHECK_FALSE(world.touchesSolid(world.playerPosition(), kPlayerRadius));
    CHECK(world.clinicVisits() == 1);
}

TEST_CASE("a car on the station's spot moves the player to a free spot next to it") {
    World world(twoStations());
    const Vec2 spot = world.stationSpots()[1];
    world.placePlayer({150.0F, 100.0F});
    play(world, {}, 1); // the streets fill up
    world.placeCar(0, spot, 0.0F);
    sitOutArrest(world);
    REQUIRE(world.touchesCar(spot, kPlayerRadius));
    play(world, {}, 1);
    CHECK(world.arrests() == 1);
    CHECK_FALSE(world.touchesCar(world.playerPosition(), kPlayerRadius));
    CHECK_FALSE(world.touchesSolid(world.playerPosition(), kPlayerRadius));
    const float moved = distanceBetween(world.playerPosition(), spot);
    CHECK(moved > 0.5F);
    CHECK(moved < 3.0F);
}

TEST_CASE("an officer on the station's spot moves the player aside, and then goes") {
    World world(twoStations());
    const Vec2 spot = world.stationSpots()[1];
    world.placePlayer({150.0F, 100.0F});
    world.startWanted(3);
    sitOutArrest(world);
    // One on the spot, and one far away. A chase brought them both.
    world.placeOfficer(0, spot);
    world.placeOfficer(1, {150.0F, 100.0F});
    REQUIRE(world.activeOfficerCount() == 2);
    play(world, {}, 1);
    CHECK(world.arrests() == 1);
    const float moved = distanceBetween(world.playerPosition(), spot);
    CHECK(moved > kPlayerRadius + kPedestrianRadius);
    CHECK(moved < 3.0F);
    CHECK_FALSE(world.touchesSolid(world.playerPosition(), kPlayerRadius));
    CHECK(world.activeOfficerCount() == 0); // the chase is over
}

TEST_CASE("the player never wakes up behind the wall next to the clinic spot") {
    // A car stands on the spot, a little to the north. So the closest free
    // spot is to the south, but a closed yard is there.
    const Vec2 spot = World(twoClinics()).clinicSpots()[1];
    const float wallY = spot.y - 1.0F;
    CityProps props;
    props.walls.push_back(
        GardenWall{.a = {spot.x - 20.0F, wallY}, .b = {spot.x + 20.0F, wallY}, .height = 1.5F});
    World world(twoClinics(), props);
    REQUIRE(samePoint(world.clinicSpots()[1], spot));
    world.placePlayer({250.0F, 100.0F});
    world.placeCar(0, {spot.x, spot.y + 0.6F}, 0.0F);
    passOut(world);
    play(world, {}, 1);
    CHECK(world.playerPosition().y > wallY);
    // It had a choice: the yard has a free spot that is closer.
    const Vec2 yard{spot.x, spot.y - 2.0F};
    CHECK_FALSE(world.touchesSolid(yard, kSpawnClearance));
    CHECK_FALSE(world.touchesCar(yard, kSpawnClearance));
    CHECK(distanceBetween(world.playerPosition(), spot) > 2.0F);
    CHECK_FALSE(world.touchesCar(world.playerPosition(), kPlayerRadius));
}

TEST_CASE("a spot that is not free is reported, but only in the step of the move") {
    // No spot is free here, so the player wakes up in the building or the car.
    CityMap map = cityOfWalls();
    SUBCASE("a building") {
    }
    SUBCASE("a car") {
        map.buildings.clear();
        map.city.boundsMin = {-1.5F, -1.5F}; // the car fills the whole city
        map.city.boundsMax = {1.5F, 1.5F};
    }
    World world(map);
    std::size_t car = 0;
    while (!world.carIsTraffic(car)) {
        ++car;
    }
    if (map.buildings.empty()) {
        world.activateCar(car, {0.0F, 0.0F}, 0.0F, 1);
    }
    for (const WakeKind kind : {WakeKind::Clinic, WakeKind::Station}) {
        CAPTURE(static_cast<int>(kind));
        world.setPlayerOut(PlayerOut{.goesTo = kind, .steps = maxStepsOut(kind)});
        CHECK_FALSE(reports(world.checkInvariants(), kWokeInSolid));
        world.update({});
        CHECK_FALSE(world.playerOut());
        CHECK(reports(world.checkInvariants(), kWokeInSolid));
        world.update({});
        CHECK_FALSE(reports(world.checkInvariants(), kWokeInSolid));
    }
    CHECK(world.clinicVisits() == 1);
    CHECK(world.arrests() == 1);
}

TEST_CASE("the streets at the clinic are full after one step, and no rule breaks") {
    World world(twoClinics());
    world.placePlayer({-200.0F, 100.0F});
    play(world, {}, 5 * kSimHz); // traffic and people live in the west now
    for (const std::size_t clinic : {std::size_t{1}, std::size_t{0}}) {
        CAPTURE(clinic);
        world.placePlayer({clinic == 1 ? 10.0F : -10.0F, 100.0F});
        passOut(world);
        play(world, {}, 1);
        const Vec2 spot = world.clinicSpots()[clinic];
        REQUIRE(distanceBetween(world.playerPosition(), spot) < 0.001F);
        const auto countNear = [&world, spot](bool cars) {
            int near = 0;
            for (std::size_t i = 0; i < (cars ? world.carCount() : world.pedestrianCount()); ++i) {
                const bool there =
                    cars ? world.carIsTraffic(i) && world.carActive(i) : world.pedestrianActive(i);
                const Vec2 at = cars ? world.carPosition(i) : world.pedestrianPosition(i);
                near += there && distanceBetween(at, spot) < 150.0F ? 1 : 0;
            }
            return near;
        };
        // Without refill(), one step adds only 1 car and 2 people.
        CHECK(countNear(true) >= 5);
        CHECK(countNear(false) >= 20);
        play(world, {}, 10 * kSimHz); // play() checks every rule in every step
    }
}

TEST_CASE("a player who lies down picks up no cash") {
    World world;
    world.setPlayerHealth({.points = 0.0F});
    // It lies at the player's feet already when they fall.
    world.dropCash(world.playerPosition(), 30);
    play(world, {}, 1 + kPlayerDownSteps);
    CHECK(world.cash() == kStartCash);
    REQUIRE(world.cashDrops().size() == 1);
    // This player wakes up right there. The clinic takes its share first.
    play(world, {}, 1);
    REQUIRE(world.lastWakeVisit());
    CHECK(world.lastWakeVisit()->fee == clinicFee(kStartCash));
    CHECK(world.cash() == kStartCash - clinicFee(kStartCash) + 30);
}

TEST_CASE("in free camera the player still goes to the clinic, and the view stays") {
    World world(twoClinics());
    world.placePlayer({-200.0F, 100.0F});
    world.setFreeCamera(true);
    const Vec2 focus = world.cameraFocus();
    passOut(world);
    play(world, {}, 1);
    CHECK(world.clinicVisits() == 1);
    CHECK(distanceBetween(world.playerPosition(), world.clinicSpots()[0]) < 0.001F);
    CHECK(samePoint(world.cameraFocus(), focus));
    CHECK(world.freeCamera());
}

TEST_CASE("in free camera an arrested player still goes to the station, and the view stays") {
    World world(twoStations());
    world.placePlayer({-200.0F, 100.0F});
    world.setFreeCamera(true);
    const Vec2 focus = world.cameraFocus();
    sitOutArrest(world);
    play(world, {}, 1);
    CHECK(world.arrests() == 1);
    CHECK(distanceBetween(world.playerPosition(), world.stationSpots()[0]) < 0.001F);
    CHECK(samePoint(world.cameraFocus(), focus));
    CHECK(world.freeCamera());
}

// This one loads the whole city, so a normal run skips it. CTest has an entry
// of its own for it (see clinics_in_the_city in tests/CMakeLists.txt). By hand:
//   haganav_tests --no-skip --test-case="clinics of the whole city"
TEST_CASE("clinics of the whole city" * doctest::skip()) {
    MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." / ".." /
                                       "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityProps props = placeCityProps(*loaded.map);
    World world(*loaded.map, props);
    const auto isClinic = [](const MapPlace& place) {
        return wakeKindOf(place.kind) == WakeKind::Clinic;
    };
    CHECK(std::cmp_equal(world.clinicSpots().size(),
                         std::ranges::count_if(loaded.map->places, isClinic)));
    // The player lost all their cash, and falls at each clinic in turn.
    world.setWallet(Wallet{.startCash = 0});
    for (const Vec2 clinic : world.clinicSpots()) {
        CAPTURE(clinic.x);
        CAPTURE(clinic.y);
        world.placePlayer(clinic);
        world.setPlayerHealth({.points = 0.0F});
        play(world, {}, 1 + kPlayerDownSteps + 1);
        REQUIRE_FALSE(world.playerDown());
        const Vec2 at = world.playerPosition();
        CHECK(distanceBetween(at, clinic) < 3.0F);
        CHECK(world.cash() == 0);
        CHECK_FALSE(world.weapon().hasGun);

        // The way back to a gun: a parked car with a free way to it, people to
        // hit, and a place that sells.
        CHECK(nextSeekPoint(world, at));
        CHECK(world.activePedestrianCount() >= 20);
        CHECK(world.activeTrafficCount() >= 10);
        float shop = std::numeric_limits<float>::max();
        for (const Vec2 spot : world.weaponSpots()) {
            shop = std::min(shop, distanceBetween(at, spot));
        }
        MESSAGE("the closest weapon spot is " << shop << " m away");
        CHECK(shop < 400.0F);
        play(world, {}, 10 * kSimHz);
    }
}

// Skipped for the same reason (see station_in_the_city in tests/CMakeLists.txt). By hand:
//   haganav_tests --no-skip --test-case="the police station of the whole city"
TEST_CASE("the police station of the whole city" * doctest::skip()) {
    MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." / ".." /
                                       "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const auto isStation = [](const MapPlace& place) { return place.kind == PlaceKind::Police; };
    const auto station = std::ranges::find_if(map.places, isStation);
    REQUIRE(station != map.places.end());

    // It was added by hand. So check it against the building with the same id:
    // the point is the middle of the building's box, to the 0.1 m of the file.
    const auto building = std::ranges::find(map.buildings, station->osmId, &MapBuilding::osmId);
    REQUIRE(building != map.buildings.end());
    const auto [west, east] = std::ranges::minmax(building->footprint, {}, &Vec2::x);
    const auto [south, north] = std::ranges::minmax(building->footprint, {}, &Vec2::y);
    CHECK(std::abs(station->point.x - ((west.x + east.x) / 2.0F)) < 0.06F);
    CHECK(std::abs(station->point.y - ((south.y + north.y) / 2.0F)) < 0.06F);

    World world(map, placeCityProps(map));
    REQUIRE(world.solids());
    const Vec2 start = world.playerPosition();
    const std::vector<Vec2> spots = findWakeSpots(map, *world.solids(), start, WakeKind::Station);
    REQUIRE(spots.size() == 1);
    const Vec2 spot = spots[0];
    MESSAGE("the station's spot is " << spot.x << "," << spot.y << ", "
                                     << distanceBetween(spot, station->point)
                                     << " m from its middle");
    CHECK_FALSE(samePoint(spot, start));
    CHECK(distanceBetween(spot, station->point) < 60.0F);
    CHECK(canStandAt(map, *world.solids(), spot));
    CHECK_FALSE(world.touchesCar(spot, kSpawnClearance));

    // An arrest at the default start, on the other side of the city.
    REQUIRE(world.stationSpots().size() == 1);
    CHECK(samePoint(world.stationSpots()[0], spot));
    sitOutArrest(world);
    play(world, {}, 1);
    CHECK(distanceBetween(world.playerPosition(), spot) < 3.0F);
    play(world, {}, 10 * kSimHz);

    // Walk straight away from the spot in 16 directions. Walls stop most of
    // them. At least one must lead 50 m away, or the player could be shut in.
    float farthest = 0.0F;
    for (int i = 0; i < 16; ++i) {
        const float angle = static_cast<float>(i) * std::numbers::pi_v<float> / 8.0F;
        world.placePlayer(spot);
        play(world, {.move = {std::cos(angle), std::sin(angle)}}, 10 * kSimHz);
        farthest = std::max(farthest, distanceBetween(world.playerPosition(), spot));
    }
    MESSAGE("the farthest walk ends " << farthest << " m away");
    CHECK(farthest >= 50.0F);
}
