#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/clinic.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/people/car_awareness.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNorth = kPi / 2.0F;

// Two of the test scene's parked cars. The player drives the first one.
constexpr std::size_t kMyCar = 0;
constexpr std::size_t kOtherCar = 1;

// A car with nobody in it has its parking brake on. In one step it loses this
// much speed before it can hit anything.
constexpr float kParkedLoss = kCarParkingBrake / static_cast<float>(kSimHz);

bool reports(const std::vector<std::string>& broken, const std::string& rule) {
    return std::ranges::find(broken, rule) != broken.end();
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

float healthOf(const World& world) {
    return world.playerHealth().points;
}

float speedOfCar(const World& world, std::size_t car) {
    return distanceBetween(world.previousCarPosition(car), world.carPosition(car)) *
           static_cast<float>(kSimHz);
}

InputState driving(DriveInput drive) {
    InputState input;
    input.drive = drive;
    return input;
}

// Steps the world, and checks every rule after each step.
void play(World& world, const InputState& input, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(input);
        REQUIRE(world.checkInvariants() == std::vector<std::string>{});
    }
}

// Puts the player into kMyCar.
void getIn(World& world) {
    const Vec2 car = world.carPosition(kMyCar);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    InputState press;
    press.enterExit = true;
    world.update(press);
    REQUIRE(world.playerCar() == kMyCar);
}

// Drives a new world's car into the east wall of the test scene, and gives
// the health it costs. `angle` is in degrees: 0 is straight at the wall, and
// at 90 the car would drive along it.
float healthLostAtWall(float speed, float angle) {
    World world;
    getIn(world);
    const float heading = angle * kPi / 180.0F;
    const Vec2 way{std::cos(heading), std::sin(heading)};
    // The outer street is wide and free here. The middle of the car starts
    // 4 m from where it would cross the wall's face, so its nose is close.
    const Vec2 at{kTestAreaHalfSize - (4.0F * way.x), -4.0F * way.y};
    world.placeCar(kMyCar, at, heading, {speed * way.x, speed * way.y});
    play(world, driving({.throttle = 1.0F}), kSimHz);
    return kMaxHealth - healthOf(world);
}

// Every key at once. A player who lies down must not react to any of them.
InputState everyKey(Vec2 aim) {
    InputState input;
    input.move = {0.0F, 1.0F};
    input.run = true;
    input.drive = {.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F};
    input.enterExit = true;
    input.fire = true;
    input.aimPoint = aim;
    input.buy = true;
    input.buyArmor = true;
    return input;
}

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

} // namespace

TEST_CASE("a car at 10 m/s takes 35 health from the player on foot") {
    World world;
    // The car drives east, and its nose is 5 cm from the player.
    const Vec2 at{-(kCarHalfSize.x + kPlayerRadius + 0.05F), 0.0F};
    world.placeCar(kMyCar, at, 0.0F, {10.0F + kParkedLoss, 0.0F});
    play(world, {}, 1);
    CHECK(healthOf(world) == doctest::Approx(65.0F));
    CHECK_FALSE(world.playerDown());
    // The hit pushes the player, but they stay on their feet: they can run.
    play(world, {}, kSimHz);
    CHECK(world.playerPosition().x > 0.5F);
    CHECK(healthOf(world) == doctest::Approx(65.0F)); // one hit counts once
    const float y = world.playerPosition().y;
    InputState run;
    run.move = {0.0F, 1.0F};
    run.run = true;
    play(world, run, kSimHz / 2);
    CHECK(world.playerPosition().y > y + 5.0F);
}

TEST_CASE("a slow car, a car that drives past and a parked car do no harm") {
    SUBCASE("slow") {
        World world;
        const Vec2 at{-(kCarHalfSize.x + kPlayerRadius + 0.02F), 0.0F};
        world.placeCar(kMyCar, at, 0.0F, {kKnockSpeed, 0.0F});
        play(world, {}, kSimHz);
        CHECK(world.playerPosition().x > 0.0F); // it did touch the player
        CHECK(healthOf(world) == kMaxHealth);
    }
    SUBCASE("past") {
        World world;
        // It passes 3 cm beside the player, so inside kKnockTouchMargin.
        const Vec2 at{-5.0F, kCarHalfSize.y + kPlayerRadius + 0.03F};
        world.placeCar(kMyCar, at, 0.0F, {20.0F, 0.0F});
        play(world, {}, kSimHz);
        REQUIRE(world.carPosition(kMyCar).x > 5.0F);
        CHECK(healthOf(world) == kMaxHealth);
    }
    SUBCASE("parked") {
        World world;
        const Vec2 car = world.carPosition(kMyCar);
        world.placePlayer({car.x + 5.0F, car.y});
        InputState run;
        run.move = {-1.0F, 0.0F};
        run.run = true;
        play(world, run, kSimHz);
        REQUIRE(world.touchesCar(world.playerPosition(), kPlayerRadius + 0.05F));
        CHECK(healthOf(world) == kMaxHealth);
    }
}

TEST_CASE("cars hurt the player on foot at most once a second") {
    World world;
    // Each round, the car hits the player anew at the same speed.
    const auto hit = [&world] {
        world.placePlayer({0.0F, 0.0F});
        const Vec2 at{-(kCarHalfSize.x + kPlayerRadius + 0.05F), 0.0F};
        world.placeCar(kMyCar, at, 0.0F, {5.0F + kParkedLoss, 0.0F});
        play(world, {}, 1);
    };
    hit();
    CHECK(healthOf(world) == doctest::Approx(90.0F));
    for (int i = 1; i < kPlayerHitCooldownSteps; ++i) {
        hit();
    }
    CHECK(healthOf(world) == doctest::Approx(90.0F));
    hit(); // one second after the first one
    CHECK(healthOf(world) == doctest::Approx(80.0F));
}

TEST_CASE("a car that keeps pushing the player hurts them only once") {
    World world;
    world.placePlayer({-80.0F, 0.0F});
    Vec2 at{-80.0F - (kCarHalfSize.x + kPlayerRadius + 0.05F), 0.0F};
    // The car holds its 8 m/s for 3 s, and shoves the player 24 m along.
    for (int i = 0; i < 3 * kSimHz; ++i) {
        world.placeCar(kMyCar, at, 0.0F, {8.0F + kParkedLoss, 0.0F});
        play(world, {}, 1);
        at = world.carPosition(kMyCar);
    }
    CHECK(world.playerPosition().x > -60.0F);
    CHECK(healthOf(world) == doctest::Approx(75.0F));
}

TEST_CASE("a player who lets go of the keys in the step of a hit is still as fast as before it") {
    World world;
    world.placePlayer({-80.0F, 0.0F});
    InputState east;
    east.move = {1.0F, 0.0F};
    east.run = true;
    play(world, east, kSimHz);
    REQUIRE(world.playerPosition().x - world.previousPlayerPosition().x ==
            doctest::Approx(kRunSpeed / static_cast<float>(kSimHz)).epsilon(0.001));
    // A car right behind them is 2.5 m/s faster: a push, not a hit. The keys
    // are up now, so the controls slow the player down in this same step. That
    // must not turn the push into a hit.
    const Vec2 at{world.playerPosition().x - (kCarHalfSize.x + kPlayerRadius + 0.02F), 0.0F};
    world.placeCar(kMyCar, at, 0.0F, {kRunSpeed + 2.5F + kParkedLoss, 0.0F});
    play(world, {}, 1);
    CHECK(healthOf(world) == kMaxHealth);
}

TEST_CASE("the pedals count before the crash, in the step of the crash") {
    // A crash of up to 8 m/s is free (kCrashFreeSpeed). The nose of the car
    // is at the wall, so the crash comes in the first step.
    const auto healthAfter = [](float speed, DriveInput drive) {
        World world;
        getIn(world);
        world.placeCar(kMyCar, {kTestAreaHalfSize - kCarHalfSize.x, 0.0F}, 0.0F, {speed, 0.0F});
        play(world, driving(drive), 1);
        return healthOf(world);
    };
    // The brake takes 0.23 m/s in one step. So the car hits at less than 8.
    CHECK(healthAfter(8.1F, {.brake = 1.0F}) == kMaxHealth);
    CHECK(healthAfter(8.1F, {.throttle = 1.0F}) < kMaxHealth);
}

TEST_CASE("a wall at 30 m/s takes 66 health") {
    // The car leaves the wall sideways at about 2 m/s. So its plain speed
    // falls by only 28 m/s, which would be 59 health.
    CHECK(std::abs(healthLostAtWall(kCarTopSpeed, 0.0F) - 66.0F) < 1.0F);
}

TEST_CASE("the angle and the speed at the wall decide how much a crash hurts") {
    // At 45 degrees the car slides on along the wall at 11 m/s, but the speed
    // into the wall is gone. Its plain speed alone would give 32.
    const float slanted = healthLostAtWall(kCarTopSpeed, 45.0F);
    CHECK(slanted > 50.0F);
    CHECK(slanted < 62.0F);
    CHECK(healthLostAtWall(kCarTopSpeed, 75.0F) == 0.0F); // it only grazes the wall
    CHECK(healthLostAtWall(2.0F, 0.0F) == 0.0F);          // a bump while parking
}

TEST_CASE("driving hurts nobody: the full brake, sharp turns and the handbrake") {
    World world;
    getIn(world);
    // The outer street in the east: 220 m straight ahead, and nothing on it.
    const auto start = [&world] {
        world.placeCar(kMyCar, {100.0F, -110.0F}, kNorth, {0.0F, kCarTopSpeed});
    };
    start();
    play(world, driving({.brake = 1.0F}), (9 * kSimHz) / 4); // it just stops
    CHECK(speedOfCar(world, kMyCar) < 1.0F);
    CHECK(healthOf(world) == kMaxHealth);
    start();
    play(world, driving({.throttle = 1.0F}), kSimHz);
    play(world, driving({.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F}), kSimHz / 2);
    play(world, driving({.brake = 1.0F, .steer = -1.0F}), kSimHz / 2);
    CHECK(healthOf(world) == kMaxHealth);
}

TEST_CASE("a car that rams the player's car hurts the driver") {
    World world;
    getIn(world);
    // The player waits. A car hits them from behind at 30 m/s, and both drive
    // on at about 15. So the player's car only gets faster, but it is a crash.
    world.placeCar(kMyCar, {0.0F, 0.0F}, 0.0F);
    world.placeCar(kOtherCar, {-(2.0F * kCarHalfSize.x) - 0.1F, 0.0F}, 0.0F, {30.0F, 0.0F});
    play(world, {}, kSimHz);
    CHECK(healthOf(world) == doctest::Approx(kMaxHealth - 21.0F).epsilon(0.03));
}

TEST_CASE("the player heals after 10 s with no harm") {
    World world;
    world.setPlayerHealth({.points = 50.0F});
    play(world, {}, kHealWaitSteps);
    CHECK(healthOf(world) == 50.0F);
    play(world, {}, 5 * kSimHz);
    CHECK(healthOf(world) == doctest::Approx(50.0F + (5.0F * kHealPerSecond)));
}

TEST_CASE("a player with no health lies still for 3 s, whatever the keys do") {
    // On a weapon spot, with the gun in hand and a car within reach. So every
    // key would do something.
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    const Vec2 spot = world.weaponSpots()[0];
    world.placePlayer(spot);
    world.giveWeapon(kAmmoPack);
    world.placeCar(kMyCar, {spot.x, spot.y - 2.0F}, 0.0F);
    world.setPlayerHealth({.points = 0.0F});
    play(world, {}, 1);
    REQUIRE(world.playerDown());
    REQUIRE(world.atWeaponSpot());

    const Vec2 at = world.playerPosition();
    const float facing = world.playerFacing();
    const InputState keys = everyKey({spot.x - 10.0F, spot.y});
    for (int i = 1; i < kPlayerDownSteps; ++i) {
        play(world, keys, 1);
        REQUIRE(world.playerDownSteps() == i);
        REQUIRE(distanceBetween(world.playerPosition(), at) < 0.001F);
        REQUIRE(world.playerFacing() == facing);
        REQUIRE(healthOf(world) == 0.0F);
    }
    CHECK(world.shotsFired() == 0);
    CHECK_FALSE(world.playerCar());
    CHECK(world.cash() == kStartCash);
    CHECK(world.armor().points == 0.0F);
    CHECK_FALSE(world.lastBuy());

    // They lie through the last step too. The step after that starts at the
    // clinic, and there the keys work again.
    play(world, keys, 1);
    CHECK(world.playerDownSteps() == kPlayerDownSteps);
    CHECK(distanceBetween(world.playerPosition(), at) < 0.001F);
    InputState run;
    run.move = {1.0F, 0.0F};
    run.run = true;
    play(world, run, 1);
    CHECK_FALSE(world.playerDown());
    CHECK(healthOf(world) == kMaxHealth);
    const Vec2 clinic = world.playerPosition();
    play(world, run, kSimHz / 2);
    CHECK(distanceBetween(world.playerPosition(), clinic) > 1.0F);
}

TEST_CASE("a click from before the fall fires nothing after it") {
    World world;
    world.giveWeapon(kAmmoPack);
    // The click is behind the player, so the shot waits for the turn.
    InputState click;
    click.fire = true;
    click.aimPoint = Vec2{-20.0F, 0.0F};
    play(world, click, 1);
    world.setPlayerHealth({.points = 0.0F});
    play(world, {}, 1 + kPlayerDownSteps - 1); // fall and lie
    play(world, click, 1);                     // another click, in the last step
    play(world, {}, 1);                        // wake up
    REQUIRE(world.clinicVisits() == 1);
    // A new gun at once, while the click could still count.
    world.giveWeapon(kAmmoPack);
    play(world, {}, kSimHz);
    CHECK(world.shotsFired() == 0);
}

TEST_CASE("a player whose health runs out in a car brakes to a stop") {
    World world;
    getIn(world);
    world.placeCar(kMyCar, {100.0F, -110.0F}, kNorth, {0.0F, kCarTopSpeed});
    world.setPlayerHealth({.points = 0.0F});
    play(world, driving({.throttle = 1.0F}), 1);
    REQUIRE(world.playerDown());

    // The gas, the wheel and E are all down, but the car drives straight on
    // and stops. It needs about 2.1 s from top speed.
    play(world, everyKey({0.0F, 0.0F}), (5 * kSimHz) / 2);
    CHECK(world.playerDown());
    CHECK(speedOfCar(world, kMyCar) < 0.01F);
    CHECK(world.carPosition(kMyCar).x == doctest::Approx(100.0F).epsilon(0.001));
    const Vec2 stop = world.carPosition(kMyCar);
    // A fixed number of steps, not "until the time is over". A broken game
    // could keep the player down forever, and then the test would never end.
    const int stepsLeft = kPlayerDownSteps - world.playerDownSteps().value_or(0);
    for (int i = 0; i < stepsLeft; ++i) {
        play(world, everyKey({0.0F, 0.0F}), 1);
        REQUIRE(world.playerDown());
    }
    CHECK(world.playerDownSteps() == kPlayerDownSteps);
    CHECK(distanceBetween(world.carPosition(kMyCar), stop) < 0.01F); // it never reverses
    CHECK(world.playerCar() == kMyCar);
}

TEST_CASE("a crash can take the last health") {
    World world;
    getIn(world);
    world.setPlayerHealth({.points = 40.0F});
    world.placeCar(kMyCar, {kTestAreaHalfSize - 4.0F, 0.0F}, 0.0F, {kCarTopSpeed, 0.0F});
    play(world, {}, 10);
    CHECK(world.playerDown());
    CHECK(healthOf(world) == 0.0F);
}

TEST_CASE("armor takes a car's hit on foot, and the healing waits again") {
    World world;
    world.setArmor({.points = 60.0F});
    world.setPlayerHealth({.points = 50.0F, .stepsSinceHarm = kHealWaitSteps - 1});
    const Vec2 at{-(kCarHalfSize.x + kPlayerRadius + 0.05F), 0.0F};
    world.placeCar(kMyCar, at, 0.0F, {10.0F + kParkedLoss, 0.0F});
    play(world, {}, 1);
    CHECK(world.armor().points == doctest::Approx(25.0F)); // the hit is worth 35
    CHECK(healthOf(world) == 50.0F);
    play(world, {}, kHealWaitSteps);
    CHECK(healthOf(world) == 50.0F);
    play(world, {}, 1);
    CHECK(healthOf(world) > 50.0F);
    CHECK(world.armor().points == doctest::Approx(25.0F)); // it never grows back
}

TEST_CASE("a crash uses up the armor first, and the health pays the rest") {
    World world;
    getIn(world);
    world.setArmor({.points = 20.0F});
    world.placeCar(kMyCar, {kTestAreaHalfSize - 4.0F, 0.0F}, 0.0F, {kCarTopSpeed, 0.0F});
    play(world, {}, 10);
    // The wall is worth about 66 (see above).
    CHECK(world.armor().points == 0.0F);
    CHECK(std::abs(healthOf(world) - (kMaxHealth - 46.0F)) < 1.5F);
}

TEST_CASE("harmPlayer() hurts, and can knock the player out, from any cause") {
    World world;
    world.setArmor({.points = 10.0F});
    world.harmPlayer(7.0F); // as a bullet between two steps
    CHECK(world.armor().points == 3.0F);
    CHECK(healthOf(world) == kMaxHealth);
    world.harmPlayer(7.0F);
    CHECK(world.armor().points == 0.0F);
    CHECK(healthOf(world) == 96.0F);
    world.harmPlayer(0.0F);
    CHECK(healthOf(world) == 96.0F);
    CHECK_FALSE(world.playerDown());

    world.harmPlayer(96.0F);
    CHECK(world.playerDownSteps() == 0);
    play(world, {}, 5);
    REQUIRE(world.playerDownSteps() == 5);
    // More harm changes nothing now, and the 3 s do not start again.
    world.setArmor({.points = 10.0F});
    world.harmPlayer(50.0F);
    CHECK(world.playerDownSteps() == 5);
    CHECK(world.armor().points == 10.0F);
    play(world, {}, kPlayerDownSteps - 5);
    CHECK(world.playerDown());
    play(world, {}, 1);
    CHECK_FALSE(world.playerDown());
    CHECK(world.clinicVisits() == 1);
    CHECK(healthOf(world) == kMaxHealth);
}

TEST_CASE("the free camera works while the player lies down") {
    World world;
    world.setPlayerHealth({.points = 0.0F});
    play(world, {}, 1);
    REQUIRE(world.playerDown());
    InputState toggle;
    toggle.toggleFreeCamera = true;
    play(world, toggle, 1);
    CHECK(world.freeCamera());
    const Vec2 focus = world.cameraFocus();
    InputState pan;
    pan.move = {1.0F, 0.0F};
    play(world, pan, kSimHz / 2);
    CHECK(world.cameraFocus().x > focus.x + 1.0F);
    CHECK(distanceBetween(world.playerPosition(), kTestPlayerStart) < 0.001F);

    // A car stops then too. In free camera alone it would only roll.
    World driver;
    getIn(driver);
    driver.setFreeCamera(true);
    driver.placeCar(kMyCar, {100.0F, -110.0F}, kNorth, {0.0F, kCarTopSpeed});
    driver.setPlayerHealth({.points = 0.0F});
    play(driver, {}, 1 + ((5 * kSimHz) / 2));
    CHECK(speedOfCar(driver, kMyCar) < 0.01F);
}

namespace {

// Four streets in a ring, 400 m by 200 m, with lanes both ways for AI cars.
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
    return map;
}

} // namespace

TEST_CASE("an AI car knocks out the player on its lane, and then waits for them") {
    World world(ringCity());
    world.placePlayer({0.0F, 100.0F}); // out of the way
    play(world, {}, 1);
    const std::optional<std::size_t> car = world.startTrafficCar(0, 100.0F, 1);
    REQUIRE(car);
    play(world, {}, 4 * kSimHz); // it picks up speed
    REQUIRE(world.carActive(*car));
    const float speed = speedOfCar(world, *car);
    REQUIRE(speed > kKnockSpeed + 1.0F);

    // The player steps in front of it, too close for it to stop.
    const Vec2 at = world.carPosition(*car);
    const float heading = world.carHeading(*car);
    const float ahead = kCarHalfSize.x + kPlayerRadius + 0.3F;
    world.placePlayer({at.x + (ahead * std::cos(heading)), at.y + (ahead * std::sin(heading))});
    world.setPlayerHealth({.points = 1.0F});
    int steps = 0;
    while (!world.playerDown()) {
        REQUIRE(steps < kSimHz);
        play(world, {}, 1);
        ++steps;
    }
    // play() checks every rule in every step.
    play(world, {}, kPlayerDownSteps - 1);
    CHECK(world.playerDown());
    CHECK(speedOfCar(world, *car) < 0.1F);
    play(world, {}, 5 * kSimHz);
    CHECK_FALSE(world.playerDown());
    CHECK(world.clinicVisits() == 1);
    CHECK(healthOf(world) == kMaxHealth);
}

TEST_CASE("player health out of range is reported") {
    World world;
    const std::string rule = "player health is out of range";
    for (const float good : {0.0F, 0.5F, kMaxHealth}) {
        world.setPlayerHealth({.points = good});
        CHECK_FALSE(reports(world.checkInvariants(), rule));
    }
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
    constexpr float kInfinity = std::numeric_limits<float>::infinity();
    for (const float bad : {-0.1F, 100.1F, kNan, kInfinity, -kInfinity}) {
        CAPTURE(bad);
        world.setPlayerHealth({.points = bad});
        CHECK(reports(world.checkInvariants(), rule));
    }
}

TEST_CASE("armor out of range is reported") {
    World world;
    const std::string rule = "armor is out of range";
    for (const float good : {0.0F, 0.5F, kMaxArmor}) {
        world.setArmor({.points = good});
        CHECK_FALSE(reports(world.checkInvariants(), rule));
    }
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
    constexpr float kInfinity = std::numeric_limits<float>::infinity();
    for (const float bad : {-0.1F, 100.1F, kNan, kInfinity, -kInfinity}) {
        CAPTURE(bad);
        world.setArmor({.points = bad});
        CHECK(reports(world.checkInvariants(), rule));
    }
}

TEST_CASE("a player who lies down for more than 3 s is reported") {
    World world;
    const std::string rule = "the player lies down too long";
    world.setPlayerDownSteps(kPlayerDownSteps);
    CHECK_FALSE(reports(world.checkInvariants(), rule));
    world.setPlayerDownSteps(kPlayerDownSteps + 1);
    CHECK(reports(world.checkInvariants(), rule));
}

TEST_CASE("a player who is under arrest for more than 2 s is reported") {
    REQUIRE(kArrestedSteps == 120);
    World world;
    const std::string rule = "under arrest too long";
    world.setPlayerOut(PlayerOut{.goesTo = WakeKind::Station, .steps = kArrestedSteps});
    CHECK(world.checkInvariants().empty());
    world.setPlayerOut(PlayerOut{.goesTo = WakeKind::Station, .steps = kArrestedSteps + 1});
    CHECK(world.checkInvariants() == std::vector<std::string>{rule});
    // Somebody who lies down may take longer.
    world.setPlayerDownSteps(kArrestedSteps + 1);
    CHECK(world.checkInvariants().empty());
}
