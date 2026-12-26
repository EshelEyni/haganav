#include "core/car.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/plants.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/people/pedestrian_size.hpp"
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

// The test scene's car 0 stands at (-5.5, -5) and faces south.
constexpr std::size_t kNearCar = 0;

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

float angleOf(Vec2 from, Vec2 to) {
    return std::atan2(to.y - from.y, to.x - from.x);
}

// The angle between two directions, the short way round.
float angleBetween(float a, float b) {
    return std::abs(std::remainder(a - b, 2.0F * kPi));
}

bool reports(const std::vector<std::string>& broken, const std::string& rule) {
    return std::ranges::find(broken, rule) != broken.end();
}

InputState fireAt(Vec2 point) {
    InputState input;
    input.fire = true;
    input.aimPoint = point;
    return input;
}

// Holds the fire button until one new shot leaves, and returns that shot.
// The player may have to turn first, which takes at most 16 steps.
Shot shootOnce(World& world, Vec2 at) {
    const std::uint64_t before = world.shotsFired();
    for (int i = 0; i < 30 && world.shotsFired() == before; ++i) {
        world.update(fireAt(at));
    }
    REQUIRE(world.shotsFired() == before + 1);
    REQUIRE_FALSE(world.shots().empty());
    return world.shots().back();
}

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// A city with no roads, so with no cars and no people. It goes from -100 to
// 100 on both axes, and holds one house: x 10..20, y 5..15.
CityMap oneHouse() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-100.0F, -100.0F};
    map.city.boundsMax = {100.0F, 100.0F};
    MapBuilding house;
    house.height = 6.0F;
    house.footprint = {{10.0F, 5.0F}, {20.0F, 5.0F}, {20.0F, 15.0F}, {10.0F, 15.0F}};
    map.buildings.push_back(house);
    return map;
}

Plant plantAt(PlantKind kind, Vec2 at) {
    Plant plant;
    plant.kind = kind;
    plant.position = at;
    plant.height = 4.0F;
    plant.radius = 3.0F;
    return plant;
}

// A garden wall along x = 30, from y = -10 to y = 10, and one of each plant
// and a lamp in the south, 20 m apart.
constexpr float kWallX = 30.0F;
constexpr Vec2 kTree{-60.0F, -40.0F};
constexpr Vec2 kPalm{-40.0F, -40.0F};
constexpr Vec2 kLamp{-20.0F, -40.0F};
constexpr Vec2 kBush{20.0F, -40.0F};

CityProps someProps() {
    CityProps props;
    props.walls.push_back(GardenWall{.a = {kWallX, -10.0F}, .b = {kWallX, 10.0F}, .height = 1.5F});
    props.plants = {plantAt(PlantKind::Tree, kTree), plantAt(PlantKind::Palm, kPalm),
                    plantAt(PlantKind::Bush, kBush)};
    props.lamps.push_back(StreetLamp{kLamp, {1.0F, 0.0F}});
    return props;
}

} // namespace

TEST_CASE("a shot stops at everything that is solid") {
    World world(oneHouse(), someProps());
    world.giveWeapon(kAmmoPack);

    struct Target {
        const char* name = "";
        Vec2 player;
        float stopX = 0.0F; // the player shoots east, and the shot stops here
    };
    const std::array<Target, 6> targets{{
        {"house", {7.0F, 10.0F}, 10.0F},
        {"garden wall", {28.0F, 0.0F}, kWallX - (kWallThickness / 2.0F)},
        {"tree trunk", {kTree.x - 1.5F, kTree.y}, kTree.x - (trunkWidth(PlantKind::Tree) / 2.0F)},
        {"palm trunk", {kPalm.x - 1.5F, kPalm.y}, kPalm.x - (trunkWidth(PlantKind::Palm) / 2.0F)},
        {"lamp pole", {kLamp.x - 1.5F, kLamp.y}, kLamp.x - (kLampPoleWidth / 2.0F)},
        {"city edge", {90.0F, 50.0F}, 100.0F},
    }};
    for (const Target& target : targets) {
        CAPTURE(target.name);
        world.placePlayer(target.player);
        const Shot shot = shootOnce(world, {target.player.x + 30.0F, target.player.y});
        CHECK(shot.target == ShotTarget::Solid);
        // It starts at the player's center, so never at the gun's end.
        CHECK(distanceBetween(shot.from, world.playerPosition()) == 0.0F);
        // The spread can put the shot off a round trunk's middle, so it may
        // stop a little farther in than the nearest point.
        CHECK(shot.to.x >= target.stopX - 0.001F);
        CHECK(shot.to.x < target.stopX + 0.1F);
        CHECK(world.checkInvariants().empty());
        for (int i = 0; i < kShotSteps; ++i) {
            world.update({}); // until the gun can fire again
        }
    }
}

TEST_CASE("a shot flies through leaves and bushes, and ends after its range") {
    World world(oneHouse(), someProps());
    world.giveWeapon(kAmmoPack);
    // Under the tree, 1.5 m beside its trunk: still under the leaves.
    for (const Vec2 at : {Vec2{kBush.x - 2.0F, kBush.y}, Vec2{kTree.x - 3.0F, kTree.y + 1.5F}}) {
        CAPTURE(at.x);
        world.placePlayer(at);
        // The aim point is close. The shot flies on past it.
        const Shot shot = shootOnce(world, {at.x + 5.0F, at.y + 0.3F});
        CHECK(shot.target == ShotTarget::Nothing);
        CHECK(distanceBetween(shot.from, shot.to) == doctest::Approx(kSmgRange));
        CHECK(world.checkInvariants().empty());
        for (int i = 0; i < kShotSteps; ++i) {
            world.update({});
        }
    }
}

TEST_CASE("a player pressed against a garden wall cannot shoot through it") {
    World world(oneHouse(), someProps());
    world.giveWeapon(kMaxAmmo);
    world.placePlayer({kWallX - 1.0F, 0.0F});
    constexpr float kFace = kWallX - (kWallThickness / 2.0F);
    const auto play = [&world](Vec2 aim, bool run, int steps) {
        for (int i = 0; i < steps; ++i) {
            InputState input = fireAt(aim);
            input.move = {1.0F, 0.0F}; // press on against the wall
            input.run = run;
            world.update(input);
            const std::vector<std::string> broken = world.checkInvariants();
            REQUIRE(broken.empty());
            for (const Shot& shot : world.shots()) {
                REQUIRE(shot.target == ShotTarget::Solid);
                REQUIRE(shot.to.x < kFace + 0.01F);
            }
        }
    };
    // Straight at the wall, and at a slant both ways. The gun is long enough
    // to reach through a wall 0.3 m thick, but the shot starts at the player.
    play({kWallX + 10.0F, 0.0F}, false, kSimHz);
    play({kWallX + 3.0F, 5.0F}, true, kSimHz);
    play({kWallX + 3.0F, -5.0F}, true, kSimHz);
    CHECK(world.playerPosition().x > kFace - kPlayerRadius - 0.03F); // really pressed
    CHECK(world.shotsFired() >= 25);
}

TEST_CASE("a shot stops at a parked car, and does not move or wake it") {
    World world;
    world.giveWeapon(kMaxAmmo);
    const Vec2 car = world.carPosition(kNearCar);
    const float heading = world.carHeading(kNearCar);
    const Vec2 player{0.0F, car.y};
    world.placePlayer(player);
    REQUIRE_FALSE(world.carAwake(kNearCar));
    for (int i = 0; i < 2 * kSimHz; ++i) {
        world.update(fireAt(car));
        REQUIRE(world.checkInvariants().empty());
        REQUIRE_FALSE(world.carAwake(kNearCar));
        for (const Shot& shot : world.shots()) {
            REQUIRE(shot.target == ShotTarget::Car);
            // The car faces south, so its side is half its width away.
            REQUIRE(shot.to.x == doctest::Approx(car.x + kCarHalfSize.y));
        }
    }
    CHECK(world.shotsFired() > 15);
    CHECK(world.carPosition(kNearCar).x == car.x);
    CHECK(world.carPosition(kNearCar).y == car.y);
    CHECK(world.carHeading(kNearCar) == heading);
}

namespace {

// The first person in the world, or std::nullopt.
std::optional<std::size_t> somePerson(const World& world) {
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        if (world.pedestrianActive(i)) {
            return i;
        }
    }
    return std::nullopt;
}

} // namespace

TEST_CASE("a shot stops at a person") {
    World world(sampleMap());
    world.giveWeapon(kAmmoPack);
    world.update({}); // the first step fills the streets
    const std::optional<std::size_t> person = somePerson(world);
    REQUIRE(person);
    // An open spot, far from every sidewalk.
    const Vec2 spot{60.0F, 40.0F};
    world.placePedestrian(*person, spot);
    world.placePlayer({spot.x - 3.0F, spot.y});
    const Shot shot = shootOnce(world, spot);
    CHECK(shot.target == ShotTarget::Person);
    CHECK(distanceBetween(shot.to, world.pedestrianPosition(*person)) ==
          doctest::Approx(kPedestrianRadius).epsilon(0.02));
}

TEST_CASE("shots leave every kShotSteps steps while the player fires, until the ammo is gone") {
    World world;
    world.giveWeapon(20);
    CHECK(world.weapon().ammo == 20);
    const Vec2 east{50.0F, 0.0F}; // the player already faces east
    for (int i = 0; i < 10 * kShotSteps; ++i) {
        world.update(fireAt(east));
        CHECK(world.checkInvariants().empty());
        // Each shot stays for kShotShownSteps steps, and gets older.
        const int age = i % kShotSteps;
        if (age < kShotShownSteps) {
            REQUIRE(world.shots().size() == 1);
            CHECK(world.shots().front().age == age);
        } else {
            CHECK(world.shots().empty());
        }
    }
    CHECK(world.shotsFired() == 10);
    CHECK(world.weapon().ammo == 10);
    for (int i = 0; i < 20 * kShotSteps; ++i) {
        world.update(fireAt(east));
    }
    CHECK(world.shotsFired() == 20);
    CHECK(world.weapon().ammo == 0);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the player turns to the aim before the first shot, and never fires sideways") {
    World world;
    world.giveWeapon(kAmmoPack);
    REQUIRE(world.playerFacing() == 0.0F); // east
    const Vec2 west{-50.0F, 0.0F};
    // Half a turn at 12 radians a second is 0.2 radians a step. The shot
    // leaves once 0.2 radians or less are left: about 15 steps.
    int steps = 0;
    while (world.shotsFired() == 0 && steps < 60) {
        world.update(fireAt(west));
        ++steps;
        CHECK(std::abs(world.playerFacing()) <= (0.2F * static_cast<float>(steps)) + 0.001F);
    }
    CHECK(steps >= 14);
    CHECK(steps <= 16);
    CHECK(angleBetween(world.playerFacing(), kPi) <= kFireFacingSlack + 0.001F);

    // The aim runs around the player, faster than they can turn. Every shot
    // still leaves near the way the player faces.
    for (int i = 0; i < 4 * kSimHz; ++i) {
        const float angle = 0.3F * static_cast<float>(i);
        const std::uint64_t before = world.shotsFired();
        world.update(fireAt({20.0F * std::cos(angle), 20.0F * std::sin(angle)}));
        if (world.shotsFired() > before) {
            const Shot& shot = world.shots().back();
            CHECK(angleBetween(angleOf(shot.from, shot.to), world.playerFacing()) <=
                  kFireFacingSlack + (kMaxSpread * kPi / 180.0F) + 0.001F);
        }
    }
    CHECK(world.shotsFired() > 5);
}

TEST_CASE("the player faces the aim for half a second after the last shot, and can walk away") {
    World world;
    world.giveWeapon(kAmmoPack);
    shootOnce(world, {50.0F, 0.0F}); // east
    InputState west;
    west.move = {-1.0F, 0.0F};
    for (int i = 0; i < kAimHoldSteps; ++i) {
        world.update(west);
        REQUIRE(world.playerFacing() == doctest::Approx(0.0F));
    }
    CHECK(world.playerPosition().x < -2.0F); // walked backward meanwhile
    // Then the player turns the way they walk.
    for (int i = 0; i < 20; ++i) {
        world.update(west);
    }
    CHECK(angleBetween(world.playerFacing(), kPi) < 0.001F);
    CHECK(world.shotsFired() == 1);
}

TEST_CASE("with no usable aim point the player shoots the way they face, and turns as they walk") {
    World world;
    world.giveWeapon(kMaxAmmo);
    InputState fire;
    fire.fire = true;
    SUBCASE("no aim point") {
    }
    SUBCASE("an aim point that is not a number") {
        fire.aimPoint = Vec2{std::numeric_limits<float>::quiet_NaN(), 0.0F};
    }
    SUBCASE("an aim point on the player") {
        fire.aimPoint = Vec2{0.1F, 0.1F};
    }
    world.update(fire);
    REQUIRE(world.shotsFired() == 1);
    CHECK(angleBetween(angleOf(world.shots()[0].from, world.shots()[0].to), 0.0F) <=
          (kMinSpread * kPi / 180.0F) + 0.001F); // east

    // Walk north. The gun turns with the player.
    fire.move = {0.0F, 1.0F};
    fire.aimPoint.reset();
    for (int i = 0; i < 5 * kShotSteps; ++i) {
        world.update(fire);
    }
    CHECK(angleBetween(world.playerFacing(), kPi / 2.0F) < 0.001F);
    CHECK(world.shotsFired() == 6);
}

TEST_CASE("there is no shot without a gun or without ammo") {
    World world;
    SUBCASE("no gun") {
    }
    SUBCASE("a gun with no ammo") {
        world.giveWeapon(0);
        CHECK(world.weapon().hasGun);
    }
    for (int i = 0; i < kSimHz; ++i) {
        world.update(fireAt({50.0F, 0.0F}));
    }
    CHECK(world.shotsFired() == 0);
    CHECK(world.shots().empty());
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("there is no shot in a car, and the gun works again outside it") {
    World world;
    world.giveWeapon(kAmmoPack);
    const Vec2 car = world.carPosition(kNearCar);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    InputState press;
    press.enterExit = true;
    world.update(press);
    REQUIRE(world.playerCar() == kNearCar);

    const float heading = world.playerFacing();
    for (int i = 0; i < kSimHz; ++i) {
        world.update(fireAt({50.0F, 0.0F}));
    }
    CHECK(world.shotsFired() == 0);
    CHECK(world.weapon().ammo == kAmmoPack);
    CHECK(world.playerFacing() == heading); // the car's heading, not the aim
    CHECK(world.checkInvariants().empty());

    world.update(press);
    REQUIRE_FALSE(world.playerCar());
    shootOnce(world, {50.0F, 0.0F});
}

TEST_CASE("there is no shot in free camera, and the player does not turn") {
    World world;
    world.giveWeapon(kAmmoPack);
    shootOnce(world, {50.0F, 0.0F}); // east, so the player holds that aim
    world.setFreeCamera(true);
    const float facing = world.playerFacing();
    for (int i = 0; i < kSimHz; ++i) {
        world.update(fireAt({0.0F, 50.0F}));
    }
    CHECK(world.shotsFired() == 1);
    CHECK(world.playerFacing() == facing);
    world.setFreeCamera(false);
    shootOnce(world, {0.0F, 50.0F});
}

TEST_CASE("shots do not change what the people and the traffic do") {
    const CityMap map = sampleMap();
    World quiet(map);
    World loud(map);
    loud.giveWeapon(kMaxAmmo);
    for (int i = 0; i < 5 * kSimHz; ++i) {
        quiet.update({});
        loud.update(fireAt({0.0F, 60.0F}));
    }
    CHECK(loud.shotsFired() > 40);
    REQUIRE(quiet.activePedestrianCount() > 0);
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

TEST_CASE("lineIsFree sees solids, cars and people, but not the person at the end") {
    SUBCASE("a solid and a car") {
        const World world;
        const Vec2 car = world.carPosition(kNearCar);
        CHECK(world.lineIsFree({0.0F, 0.0F}, {40.0F, 0.0F}));
        CHECK_FALSE(world.lineIsFree({0.0F, 0.0F}, world.buildings()[0].center));
        CHECK_FALSE(world.lineIsFree({0.0F, car.y}, {car.x - 5.0F, car.y})); // behind the car
        CHECK_FALSE(world.lineIsFree({0.0F, 0.0F}, {std::nanf(""), 0.0F}));
        CHECK_FALSE(world.lineIsFree({std::nanf(""), 0.0F}, {0.0F, 0.0F}));
    }
    SUBCASE("people") {
        World world(sampleMap());
        world.update({});
        const std::optional<std::size_t> person = somePerson(world);
        REQUIRE(person);
        const Vec2 spot{60.0F, 40.0F};
        const Vec2 from{spot.x - 3.0F, spot.y};
        world.placePedestrian(*person, spot);
        CHECK(world.lineIsFree(from, world.pedestrianPosition(*person)));
        CHECK_FALSE(world.lineIsFree(from, {spot.x + 3.0F, spot.y})); // behind them
        CHECK(world.lineIsFree(from, {spot.x - 1.0F, spot.y}));       // in front of them
    }
}

TEST_CASE("a gun that fires too fast is reported") {
    const std::string rule = "the gun fires too fast";
    World world;
    world.giveWeapon(kMaxAmmo);
    // Break the gun: it forgets its wait after every step.
    const auto fireAndForgetWait = [&world](int steps) {
        for (int i = 0; i < steps; ++i) {
            world.update(i == 0 ? fireAt({50.0F, 0.0F}) : InputState{});
        }
        Weapon broken = world.weapon();
        broken.stepsUntilShot = 0;
        world.setWeapon(broken);
    };
    fireAndForgetWait(kShotSteps);
    CHECK(world.checkInvariants().empty()); // one shot has no gap yet
    fireAndForgetWait(kShotSteps - 1);
    REQUIRE(world.shotsFired() == 2);
    CHECK(world.checkInvariants().empty()); // 6 steps apart is allowed
    fireAndForgetWait(1);
    REQUIRE(world.shotsFired() == 3);
    CHECK(reports(world.checkInvariants(), rule)); // 5 steps apart is not
}

TEST_CASE("ammo out of range is reported") {
    const std::string rule = "ammo is out of range";
    World world;
    const auto broken = [&world](bool hasGun, int ammo) {
        world.setWeapon({.hasGun = hasGun, .ammo = ammo});
        return world.checkInvariants();
    };
    CHECK(broken(true, 0).empty());
    CHECK(broken(true, kMaxAmmo).empty());
    CHECK(broken(false, 0).empty());
    CHECK(reports(broken(true, -1), rule));
    CHECK(reports(broken(true, kMaxAmmo + 1), rule));
    CHECK(reports(broken(false, 1), rule));
}

TEST_CASE("a shot through a solid is reported") {
    // Box2D skips the shape that a ray starts in. So a player who is put
    // inside a building shoots out through its wall, and that breaks the rule.
    const std::string rule = "a shot goes through a solid";
    SUBCASE("in a city") {
        World world(oneHouse());
        world.giveWeapon(kAmmoPack);
        world.placePlayer({19.0F, 10.0F}); // 1 m inside the house's east wall
        CHECK_FALSE(reports(world.checkInvariants(), rule));
        shootOnce(world, {40.0F, 10.0F});
        CHECK(reports(world.checkInvariants(), rule));
    }
    SUBCASE("in the test scene") {
        World world;
        world.giveWeapon(kAmmoPack);
        world.placePlayer(world.buildings()[0].center);
        shootOnce(world, {world.playerPosition().x + 30.0F, world.playerPosition().y});
        CHECK(reports(world.checkInvariants(), rule));
    }
}
