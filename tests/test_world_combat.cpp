#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/cash_spot.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/plants.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/people/car_awareness.hpp"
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

namespace {

// Runs `steps` steps with no button down, and returns how many shots left.
std::uint64_t shotsWhileIdle(World& world, int steps, const InputState& input = {}) {
    const std::uint64_t before = world.shotsFired();
    for (int i = 0; i < steps; ++i) {
        world.update(input);
        CHECK(world.checkInvariants().empty());
    }
    return world.shotsFired() - before;
}

} // namespace

TEST_CASE("a quick click behind the player fires one shot at the clicked point") {
    World world;
    world.giveWeapon(kAmmoPack);
    REQUIRE(world.playerFacing() == 0.0F); // east
    InputState walk;                       // what the player does after the click
    Vec2 click{-20.0F, 0.0F};
    int clickSteps = 1;
    SUBCASE("a click of one step") {
    }
    SUBCASE("a click that is a little longer") {
        clickSteps = 8;
    }
    SUBCASE("the player runs sideways while they turn") {
        // Close by, so the old direction would miss the point by far. The way
        // to the point turns while they run, so the turn takes longer too.
        click = {-3.0F, 0.0F};
        walk.move = {0.0F, 1.0F};
        walk.run = true;
    }
    for (int i = 0; i < clickSteps; ++i) {
        world.update(fireAt(click));
    }
    REQUIRE(world.shotsFired() == 0);
    for (int i = 0; i < kClickMemorySteps && world.shotsFired() == 0; ++i) {
        world.update(walk);
    }
    REQUIRE(world.shotsFired() == 1);
    const Shot shot = world.shots().back();
    CHECK(angleBetween(angleOf(shot.from, shot.to), angleOf(shot.from, click)) <=
          (kMinSpread * kPi / 180.0F) + 0.001F);
    CHECK(angleBetween(world.playerFacing(), angleOf(shot.from, click)) <=
          kFireFacingSlack + 0.001F);
    // Only one, however long the player waits.
    CHECK(shotsWhileIdle(world, 2 * kSimHz) == 0);
    CHECK(world.weapon().ammo == kAmmoPack - 1);
}

TEST_CASE("a click whose point the player walks onto still fires toward it") {
    World world;
    world.giveWeapon(kAmmoPack);
    // Just outside the player's circle. A few steps west put them on it.
    world.update(fireAt({-kPlayerRadius - 0.05F, 0.0F}));
    InputState west;
    west.move = {-1.0F, 0.0F};
    west.run = true;
    bool onPoint = false;
    for (int i = 0; i < kClickMemorySteps && world.shotsFired() == 0; ++i) {
        world.update(west);
        onPoint = onPoint || distanceBetween(world.playerPosition(),
                                             {-kPlayerRadius - 0.05F, 0.0F}) < kPlayerRadius;
        if (!onPoint) {
            continue;
        }
        // It never fires the way the player happens to face half way round.
        for (const Shot& shot : world.shots()) {
            CHECK(std::abs(std::sin(angleOf(shot.from, shot.to))) < 0.05F);
        }
    }
    CHECK(onPoint);
    CHECK(world.shotsFired() == 1);
}

TEST_CASE("a click that the player cannot fire is forgotten") {
    const Vec2 west{-50.0F, 0.0F};
    World world;
    SUBCASE("a click with no gun") {
        world.update(fireAt(west));
        world.giveWeapon(kAmmoPack);
    }
    SUBCASE("a click with no ammo") {
        world.giveWeapon(0);
        world.update(fireAt(west));
        world.giveWeapon(kAmmoPack);
    }
    SUBCASE("the player loses the gun while they turn") {
        world.giveWeapon(kAmmoPack);
        world.update(fireAt(west));
        world.setWeapon({});
        world.update({});
        world.giveWeapon(kAmmoPack);
    }
    SUBCASE("the player loses the ammo while they turn") {
        world.giveWeapon(kAmmoPack);
        world.update(fireAt(west));
        world.setWeapon({.hasGun = true});
        world.update({});
        world.giveWeapon(kAmmoPack);
    }
    SUBCASE("the free camera") {
        world.giveWeapon(kAmmoPack);
        world.update(fireAt(west));
        world.setFreeCamera(true);
        world.update({});
        world.setFreeCamera(false);
    }
    SUBCASE("a car") {
        world.giveWeapon(kAmmoPack);
        const Vec2 car = world.carPosition(kNearCar);
        world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
        // Behind the player, whichever way they face.
        const float behind = world.playerFacing() + kPi;
        const Vec2 at = world.playerPosition();
        world.update(
            fireAt({at.x + (30.0F * std::cos(behind)), at.y + (30.0F * std::sin(behind))}));
        InputState press;
        press.enterExit = true;
        world.update(press);
        REQUIRE(world.playerCar() == kNearCar);
        world.update(press);
        REQUIRE_FALSE(world.playerCar());
    }
    REQUIRE(world.shotsFired() == 0);
    CHECK(shotsWhileIdle(world, 2 * kSimHz) == 0);
    CHECK(world.weapon().ammo == kAmmoPack);
}

TEST_CASE("a click is forgotten after a while") {
    World world;
    // A gun that has to wait longer than the player remembers the click.
    world.setWeapon({.hasGun = true, .ammo = kAmmoPack, .stepsUntilShot = kClickMemorySteps + 5});
    world.update(fireAt({50.0F, 0.0F}));
    CHECK(shotsWhileIdle(world, 2 * kSimHz) == 0);
}

TEST_CASE("a held button that has fired leaves no click behind") {
    World world;
    world.giveWeapon(kAmmoPack);
    for (int i = 0; i < 2 * kShotSteps; ++i) {
        world.update(fireAt({50.0F, 0.0F}));
    }
    REQUIRE(world.shotsFired() == 2);
    // Still down, the aim jumps behind the player. Then the button goes up.
    world.update(fireAt({-50.0F, 0.0F}));
    CHECK(shotsWhileIdle(world, kSimHz) == 0);
}

TEST_CASE("clicks faster than the gun never beat its rate") {
    World world;
    world.giveWeapon(kAmmoPack);
    const Vec2 east{50.0F, 0.0F};
    // Down for one step, up for one step. checkInvariants() checks the gaps.
    for (int i = 0; i < 5 * kShotSteps; ++i) {
        world.update(i % 2 == 0 ? fireAt(east) : InputState{});
        CHECK(world.checkInvariants().empty());
    }
    CHECK(world.shotsFired() == 5);
    // The last click still waits for the gun. It fires once, on time.
    CHECK(shotsWhileIdle(world, kSimHz) == 1);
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
    // In the very next step the player starts to turn the way they walk.
    world.update(west);
    CHECK(angleBetween(world.playerFacing(), 0.0F) > 0.1F);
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
    // The keys that drive also hold a walking direction. It must not turn the
    // player either.
    InputState drive = fireAt({50.0F, 0.0F});
    drive.move = {1.0F, 0.0F};
    for (int i = 0; i < kSimHz; ++i) {
        world.update(drive);
        REQUIRE(world.playerFacing() == heading);
    }
    CHECK(world.shotsFired() == 0);
    CHECK(world.weapon().ammo == kAmmoPack);
    CHECK(world.playerFacing() == heading); // the car's heading, not the aim
    CHECK(world.checkInvariants().empty());

    world.update(press);
    REQUIRE_FALSE(world.playerCar());
    shootOnce(world, {50.0F, 0.0F});
}

TEST_CASE("the gun rests while the player sits in a car") {
    World world;
    world.giveWeapon(kAmmoPack);
    const Vec2 car = world.carPosition(kNearCar);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    shootOnce(world, {50.0F, 0.0F});
    InputState press;
    press.enterExit = true;
    world.update(press);
    REQUIRE(world.playerCar() == kNearCar);
    REQUIRE(world.weapon().stepsUntilShot > 0);
    REQUIRE(world.weapon().spread > kMinSpread);
    for (int i = 0; i < kSpreadRestSteps; ++i) {
        world.update({});
    }
    CHECK(world.weapon().stepsUntilShot == 0);
    CHECK(world.weapon().spread == doctest::Approx(kMinSpread));
}

TEST_CASE("a shot starts where the running player is at the end of the step") {
    World world;
    world.giveWeapon(kAmmoPack);
    InputState input = fireAt({50.0F, 0.0F});
    input.move = {0.0F, 1.0F};
    input.run = true;
    for (int i = 0; i < 3 * kShotSteps; ++i) {
        const std::uint64_t before = world.shotsFired();
        world.update(input);
        if (world.shotsFired() > before) {
            CHECK(world.shots().back().from.x == world.playerPosition().x);
            CHECK(world.shots().back().from.y == world.playerPosition().y);
        }
    }
    CHECK(world.shotsFired() == 3);
    CHECK(distanceBetween(world.previousPlayerPosition(), world.playerPosition()) > 0.1F);
}

TEST_CASE("the player shoots across due west without a wait") {
    // Angles jump from pi to -pi at due west. So -2.8 and 3.1 look far apart
    // as numbers, but they are only 0.38 radians apart.
    World world;
    world.giveWeapon(kAmmoPack);
    const auto pointAt = [&world](float angle) {
        const Vec2 at = world.playerPosition();
        return Vec2{at.x + (30.0F * std::cos(angle)), at.y + (30.0F * std::sin(angle))};
    };
    shootOnce(world, pointAt(-2.8F));
    for (int i = 0; i < kShotSteps; ++i) {
        world.update({});
    }
    REQUIRE(world.playerFacing() == doctest::Approx(-2.8F));
    // One step turns the player by 0.2. The last 0.18 are within
    // kFireFacingSlack, so the shot leaves in this step.
    world.update(fireAt(pointAt(3.1F)));
    CHECK(world.playerFacing() == doctest::Approx(-3.0F).epsilon(0.001));
    CHECK(world.shotsFired() == 2);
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

TEST_CASE("three bullets kill a person, and two do not") {
    World world(sampleMap());
    world.giveWeapon(kAmmoPack);
    world.update({}); // the first step fills the streets
    const std::optional<std::size_t> person = somePerson(world);
    REQUIRE(person);
    const std::uint32_t look = world.pedestrianLook(*person);
    const std::size_t others = world.activePedestrianCount() - 1;
    // An open spot, far from every sidewalk.
    const Vec2 spot{60.0F, 40.0F};
    world.placePedestrian(*person, spot);
    world.placePlayer({spot.x - 3.0F, spot.y});

    for (int bullet = 1; bullet <= 2; ++bullet) {
        CAPTURE(bullet);
        const Shot shot = shootOnce(world, world.pedestrianPosition(*person));
        REQUIRE(shot.target == ShotTarget::Person);
        CHECK(world.pedestrianActive(*person));
        CHECK(world.pedestrianHealth(*person).points ==
              kMaxHealth - (static_cast<float>(bullet) * kBulletDamage));
        CHECK(world.peopleHit() == static_cast<std::uint64_t>(bullet));
    }
    CHECK(world.kills() == 0);
    CHECK(world.fallen().empty());
    CHECK(world.pedestrianFlees(*person)); // the ones who were hit run too
    // The health does not come back.
    world.update({});
    CHECK(world.pedestrianHealth(*person).points == kMaxHealth - (2.0F * kBulletDamage));

    const Shot shot = shootOnce(world, world.pedestrianPosition(*person));
    REQUIRE(shot.target == ShotTarget::Person);
    // Dead in the same step: the slot is free, and they lie where they stood.
    CHECK_FALSE(world.pedestrianActive(*person));
    CHECK(world.activePedestrianCount() == others);
    CHECK(world.peopleHit() == 3);
    CHECK(world.kills() == 1);
    REQUIRE(world.fallen().size() == 1);
    const FallenPerson fallen = world.fallen().front();
    CHECK(distanceBetween(fallen.position, shot.to) ==
          doctest::Approx(kPedestrianRadius).epsilon(0.02));
    CHECK(fallen.position.x == world.pedestrianPosition(*person).x);
    CHECK(fallen.position.y == world.pedestrianPosition(*person).y);
    CHECK(fallen.facing == world.pedestrianFacing(*person));
    CHECK(fallen.look == look);
    CHECK(fallen.age == 0);
    CHECK_FALSE(reports(world.checkInvariants(), "physics body count does not match the scene"));

    // Nothing is left to hit: the next shot flies over the spot. The line is
    // free, and the player can walk there.
    CHECK(world.lineIsFree(world.playerPosition(), {fallen.position.x + 2.0F, fallen.position.y}));
    CHECK(shootOnce(world, fallen.position).target != ShotTarget::Person);
    CHECK(world.fallen().front().age > 0);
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

TEST_CASE("the player walks over a dead person's cash and gets it once") {
    World world(sampleMap());
    CHECK(world.cash() == kStartCash);
    CHECK(world.cashDrops().empty());
    world.update({}); // the first step fills the streets
    const std::optional<std::size_t> person = somePerson(world);
    REQUIRE(person);
    // An open spot, about 17 m from the closest sidewalk. The person walks back
    // there, so they are on the move when they die.
    world.placePedestrian(*person, {35.0F, -25.0F});
    for (int i = 0; i < kSimHz / 2; ++i) {
        world.update({});
    }
    const Vec2 before = world.pedestrianPosition(*person);
    world.placePlayer({before.x - 3.0F, before.y});
    world.setPedestrianHealth(*person, Health{.points = 0.0F});
    world.update({});

    // The cash lies next to where they died, and it has all of its time left.
    REQUIRE(world.kills() == 1);
    REQUIRE(world.cashDrops().size() == 1);
    const CashDrop drop = world.cashDrops().front();
    REQUIRE(distanceBetween(before, drop.position) > 0.01F); // they walked in their last step
    CHECK(distanceBetween(drop.position, world.fallen().front().position) ==
          doctest::Approx(kCashAside));
    CHECK(drop.amount >= kMinDrop);
    CHECK(drop.amount <= kMaxDrop);
    CHECK(drop.stepsLeft == kCashDropSteps);

    // It waits while the player stands 3 m away, and the dead drop only once.
    for (int i = 0; i < kSimHz; ++i) {
        world.update({});
    }
    CHECK(world.cashDrops().size() == 1);
    CHECK(world.cash() == kStartCash);

    InputState east;
    east.move = {1.0F, 0.0F};
    for (int i = 0; i < 2 * kSimHz && !world.cashDrops().empty(); ++i) {
        CHECK(world.cash() == kStartCash);
        world.update(east);
    }
    CHECK(world.cashDrops().empty());
    CHECK(world.cash() == kStartCash + drop.amount);
    CHECK(world.wallet().pickedUp == drop.amount);
    // Taken in the first step that ended within reach.
    CHECK(distanceBetween(world.playerPosition(), drop.position) <= kCashReach);
    CHECK(distanceBetween(world.previousPlayerPosition(), drop.position) > kCashReach);

    // On over the spot, and back again: there is nothing more to get.
    InputState west;
    west.move = {-1.0F, 0.0F};
    for (int i = 0; i < 4 * kSimHz; ++i) {
        world.update(i < 2 * kSimHz ? east : west);
    }
    CHECK(world.cash() == kStartCash + drop.amount);
    CHECK_FALSE(reports(world.checkInvariants(), "the cash does not add up"));
    CHECK_FALSE(reports(world.checkInvariants(), "dropped cash is out of reach"));
}

TEST_CASE("a player who walks to a dead person's feet gets the cash") {
    // From the west and from the east, so once the cash is on the far side.
    for (const float side : {-1.0F, 1.0F}) {
        CAPTURE(side);
        World world(sampleMap());
        world.update({});
        const std::optional<std::size_t> person = somePerson(world);
        REQUIRE(person);
        const Vec2 spot{60.0F, 40.0F}; // open ground
        world.placePedestrian(*person, spot);
        world.placePlayer({spot.x + (side * 4.0F), spot.y});
        world.setPedestrianHealth(*person, Health{.points = 0.0F});
        world.update({});
        REQUIRE(world.cashDrops().size() == 1);
        const Vec2 feet = world.fallen().front().position;
        // Stop at the feet, and never aim for the cash itself.
        for (int i = 0; i < 5 * kSimHz && distanceBetween(world.playerPosition(), feet) > 0.1F;
             ++i) {
            const Vec2 at = world.playerPosition();
            const float way = distanceBetween(at, feet);
            InputState walk;
            walk.move = {(feet.x - at.x) / way, (feet.y - at.y) / way};
            world.update(walk);
        }
        REQUIRE(distanceBetween(world.playerPosition(), feet) <= 0.1F);
        CHECK(world.cashDrops().empty());
        CHECK(world.cash() > kStartCash);
    }
}

TEST_CASE("cash that lands at the player's feet is taken in the same step") {
    World world(sampleMap());
    world.update({});
    const std::optional<std::size_t> person = somePerson(world);
    REQUIRE(person);
    world.placePlayer({60.0F, 40.0F});
    world.placePedestrian(*person, {60.8F, 40.0F}); // next to the player, but not touching
    world.setPedestrianHealth(*person, Health{.points = 0.0F});
    world.update({});
    REQUIRE(world.kills() == 1);
    CHECK(world.cashDrops().empty());
    CHECK(world.wallet().pickedUp >= kMinDrop);
    CHECK(world.cash() == kStartCash + world.wallet().pickedUp);
}

TEST_CASE("the player also picks up cash in free camera") {
    World world;
    world.setFreeCamera(true);
    world.dropCash(world.playerPosition(), 25);
    world.update({});
    CHECK(world.cashDrops().empty());
    CHECK(world.cash() == kStartCash + 25);
}

TEST_CASE("each dead person drops cash, from its own random numbers") {
    World world(sampleMap());
    world.update({});
    // Ten people die, one in each step. The player stands far from all of them.
    world.placePlayer({60.0F, 40.0F});
    constexpr std::size_t kDeaths = 10;
    for (std::size_t death = 1; death <= kDeaths; ++death) {
        const std::optional<std::size_t> person = somePerson(world);
        REQUIRE(person);
        world.setPedestrianHealth(*person, Health{.points = 0.0F});
        world.update({});
        REQUIRE(world.kills() == death);
        REQUIRE(world.cashDrops().size() == death);
    }
    // Only a death draws from the cash's stream, and it draws one number. Any
    // other draw, or a draw from the stream of the people, gives other amounts.
    Mulberry32 random{kCashSeed};
    for (const CashDrop& drop : world.cashDrops()) {
        CHECK(drop.amount == dropAmount(random));
    }
}

TEST_CASE("driving over cash gives nothing, and getting out next to it does") {
    World world;
    const Vec2 car = world.carPosition(kNearCar); // it faces south
    const Vec2 ahead{car.x, car.y - 6.0F};
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    InputState press;
    press.enterExit = true;
    world.update(press);
    REQUIRE(world.playerCar() == kNearCar);
    world.dropCash(ahead, 25);

    InputState gas;
    gas.drive.throttle = 1.0F;
    float closest = distanceBetween(world.playerPosition(), ahead);
    for (int i = 0; i < 5 * kSimHz && world.playerPosition().y > ahead.y - 3.0F; ++i) {
        world.update(gas);
        closest = std::min(closest, distanceBetween(world.playerPosition(), ahead));
    }
    REQUIRE(closest < kCashReach / 2.0F); // right over it
    REQUIRE(world.playerPosition().y <= ahead.y - 3.0F);
    CHECK(world.cashDrops().size() == 1);
    CHECK(world.cash() == kStartCash);

    // Stop. Then cash lies under the car, and next to the player who gets out.
    InputState stop;
    stop.drive = {.throttle = 1.0F, .brake = 1.0F};
    for (int i = 0; i < 5 * kSimHz; ++i) {
        world.update(stop);
    }
    world.update(press);
    REQUIRE_FALSE(world.playerCar());
    CHECK(world.cash() == kStartCash);
    world.dropCash(world.playerPosition(), 10);
    world.update({});
    CHECK(world.cash() == kStartCash + 10);
    CHECK(world.cashDrops().size() == 1); // the one that the car drove over
}

TEST_CASE("the player reaches cash 1 m away, and no farther") {
    World world;
    const Vec2 at = world.playerPosition();
    world.dropCash({at.x + 1.01F, at.y}, 25);
    world.update({});
    CHECK(world.cash() == kStartCash);
    world.dropCash({at.x, at.y - 0.99F}, 10);
    world.update({});
    CHECK(world.cash() == kStartCash + 10);
    CHECK(world.cashDrops().size() == 1);
}

TEST_CASE("cash is gone after 60 s") {
    World world;
    const Vec2 spot{5.0F, 0.0F};
    world.dropCash(spot, 25);
    for (int i = 0; i < (60 * kSimHz) - 1; ++i) {
        world.update({});
    }
    CHECK(world.cashDrops().size() == 1);
    world.update({});
    CHECK(world.cashDrops().empty());
    world.placePlayer(spot);
    world.update({});
    CHECK(world.cash() == kStartCash);
}

TEST_CASE("a wallet that does not add up is reported") {
    const std::string rule = "the cash does not add up";
    World world;
    CHECK(world.checkInvariants().empty());
    Wallet wallet = world.wallet();
    wallet.cash += 5; // from nowhere
    world.setWallet(wallet);
    CHECK(reports(world.checkInvariants(), rule));
    wallet.pickedUp += 5; // now it has a source
    world.setWallet(wallet);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("cash that the player cannot reach is reported") {
    const std::string rule = "dropped cash is out of reach";
    const auto brokenAt = [&rule](Vec2 at) {
        World world(oneHouse());
        world.dropCash(at, 25);
        return reports(world.checkInvariants(), rule);
    };
    CHECK_FALSE(brokenAt({5.0F, 10.0F}));
    CHECK_FALSE(brokenAt({9.8F, 10.0F})); // close to the house, as a person can be
    CHECK(brokenAt({15.0F, 10.0F}));      // inside the house
    CHECK(brokenAt({120.0F, 0.0F}));      // outside the city
    CHECK(brokenAt({std::numeric_limits<float>::quiet_NaN(), 0.0F}));
    // The test scene keeps its solids in another place.
    World scene;
    scene.dropCash(scene.buildings()[0].center, 25);
    CHECK(reports(scene.checkInvariants(), rule));
    World outside;
    outside.dropCash({kTestAreaHalfSize + 1.0F, 0.0F}, 25);
    CHECK(reports(outside.checkInvariants(), rule));
}

TEST_CASE("the start cash buys the gun and 180 shots, and then the player is broke") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    world.placePlayer(world.weaponSpots()[0]);
    CHECK(world.atWeaponSpot());
    CHECK_FALSE(world.lastBuy());
    InputState buy;
    buy.buy = true;

    constexpr std::array<int, 3> kCashLeft{100, 60, 20};
    for (std::size_t press = 0; press < kCashLeft.size(); ++press) {
        const std::uint64_t tick = world.tick();
        world.update(buy);
        CHECK(world.weapon().hasGun);
        CHECK(world.weapon().ammo == kAmmoPack * static_cast<int>(press + 1));
        CHECK(world.cash() == kCashLeft.at(press));
        REQUIRE(world.lastBuy());
        CHECK(world.lastBuy()->answer == BuyAnswer::Bought);
        CHECK(world.lastBuy()->tick == tick);
        world.update({}); // no press, so nothing is bought
        CHECK(world.cash() == kCashLeft.at(press));
        CHECK(world.lastBuy()->tick == tick);
    }
    world.update(buy);
    CHECK(world.weapon().ammo == 180);
    CHECK(world.cash() == 20);
    CHECK(world.lastBuy()->answer == BuyAnswer::TooLittleCash);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the player buys within 1 m of a weapon spot, and no farther") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    const Vec2 spot = world.weaponSpots()[0];
    InputState buy;
    buy.buy = true;
    world.placePlayer({spot.x + 1.01F, spot.y});
    CHECK_FALSE(world.atWeaponSpot());
    world.update(buy);
    CHECK_FALSE(world.weapon().hasGun);
    CHECK(world.cash() == kStartCash);
    CHECK_FALSE(world.lastBuy()); // no spot, so nobody answered
    world.placePlayer({spot.x + 0.99F, spot.y});
    CHECK(world.atWeaponSpot());
    world.update(buy);
    CHECK(world.weapon().hasGun);
}

TEST_CASE("cash picked up at a weapon spot pays in the same step") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    world.placePlayer(world.weaponSpots()[0]);
    world.setWallet(Wallet{.startCash = 90});
    world.dropCash(world.playerPosition(), 10);
    InputState buy;
    buy.buy = true;
    world.update(buy);
    CHECK(world.weapon().hasGun);
    CHECK(world.cash() == 0);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the player with full ammo buys nothing") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    world.placePlayer(world.weaponSpots()[0]);
    world.giveWeapon(kMaxAmmo);
    InputState buy;
    buy.buy = true;
    world.update(buy);
    CHECK(world.weapon().ammo == kMaxAmmo);
    CHECK(world.cash() == kStartCash);
    REQUIRE(world.lastBuy());
    CHECK(world.lastBuy()->answer == BuyAnswer::AmmoFull);
}

TEST_CASE("the player buys nothing in a car or in free camera") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    REQUIRE(world.carCount() > 0);
    const Vec2 spot = world.weaponSpots()[0];
    InputState buy;
    buy.buy = true;
    buy.buyArmor = true;

    world.placePlayer(spot);
    world.setFreeCamera(true);
    world.update(buy);
    CHECK(world.cash() == kStartCash);
    world.setFreeCamera(false);

    // Get into a car, and stand with it right on the spot.
    world.placeCar(kNearCar, {spot.x, spot.y - 2.0F}, 0.0F);
    InputState press;
    press.enterExit = true;
    world.update(press);
    REQUIRE(world.playerCar() == kNearCar);
    world.placeCar(kNearCar, spot, 0.0F);
    world.update(buy);
    REQUIRE(distanceBetween(world.playerPosition(), spot) < kBuyReach);
    CHECK_FALSE(world.atWeaponSpot());
    CHECK_FALSE(world.weapon().hasGun);
    CHECK(world.armor().points == 0.0F);
    CHECK(world.cash() == kStartCash);
    CHECK_FALSE(world.lastBuy());
}

TEST_CASE("V buys armor at a weapon spot, and B never does") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    const Vec2 spot = world.weaponSpots()[0];
    InputState armor;
    armor.buyArmor = true;
    InputState buy;
    buy.buy = true;

    world.placePlayer({spot.x + 1.01F, spot.y}); // 1 cm too far away
    world.update(armor);
    CHECK(world.armor().points == 0.0F);
    CHECK(world.cash() == kStartCash);

    world.placePlayer({spot.x + 0.99F, spot.y});
    world.update(armor);
    CHECK(world.armor().points == kMaxArmor);
    CHECK_FALSE(world.weapon().hasGun);
    CHECK(world.cash() == kStartCash - kArmorPrice);
    CHECK_FALSE(world.lastBuy()); // that is the answer to B only

    // Too little cash.
    world.setArmor({.points = 30.0F});
    world.update(armor);
    CHECK(world.armor().points == 30.0F);
    CHECK(world.cash() == kStartCash - kArmorPrice);

    // B buys the gun and then ammo, and stops there.
    world.setWallet(Wallet{.startCash = 1000});
    for (int press = 0; press < 10; ++press) {
        world.update(buy);
    }
    CHECK(world.weapon().ammo == kMaxAmmo);
    CHECK(world.armor().points == 30.0F);
    CHECK(world.cash() == 1000 - kGunPrice - (4 * kAmmoPrice));

    // Armor that is not full costs the full price. Full armor is not sold.
    const int before = world.cash();
    world.update(armor);
    CHECK(world.armor().points == kMaxArmor);
    CHECK(world.cash() == before - kArmorPrice);
    world.update(armor);
    CHECK(world.cash() == before - kArmorPrice);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("one press of V between two steps buys armor once") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    world.placePlayer(world.weaponSpots()[0]);
    world.setWallet(Wallet{.startCash = 1000});
    InputBuffer buffer;
    InputState press;
    press.buyArmor = true;
    buffer.addFrame(press);
    buffer.addFrame(InputState{}); // the key is up again, and no step ran yet
    world.update(buffer.takeStep());
    CHECK(world.armor().points == kMaxArmor);
    CHECK(world.cash() == 1000 - kArmorPrice);
    // Room for more armor. So a press that came back would pay again.
    world.setArmor({.points = 50.0F});
    world.update(buffer.takeStep());
    CHECK(world.armor().points == 50.0F);
    CHECK(world.cash() == 1000 - kArmorPrice);
}

TEST_CASE("a player with no gun and no cash earns a new gun with a car") {
    // The way back to a gun (#347): take a parked car, hit people with it,
    // pick up what they drop, and buy.
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    world.setWallet(Wallet{.startCash = 0});
    world.update({}); // the first step fills the streets
    InputState press;
    press.enterExit = true;
    const Vec2 parked = world.carPosition(kNearCar);
    const float heading = world.carHeading(kNearCar);
    world.placePlayer({parked.x - (std::sin(heading) * (kCarHalfSize.y + 0.6F)),
                       parked.y + (std::cos(heading) * (kCarHalfSize.y + 0.6F))});
    world.update(press);
    REQUIRE(world.playerCar() == kNearCar);

    // An open spot, far from every sidewalk. One person after the other
    // stands there, and the car comes from the west with the gas down.
    const Vec2 spot{60.0F, 40.0F};
    const auto onTheGround = [&world] {
        int sum = 0;
        for (const CashDrop& drop : world.cashDrops()) {
            sum += drop.amount;
        }
        return sum;
    };
    InputState gas;
    gas.drive.throttle = 1.0F;
    std::uint64_t hits = 0;
    while (onTheGround() < kGunPrice) {
        const std::optional<std::size_t> person = somePerson(world);
        REQUIRE(person);
        world.placePedestrian(*person, spot);
        world.placeCar(kNearCar, {spot.x - kCarHalfSize.x - kPedestrianRadius - 0.3F, spot.y}, 0.0F,
                       {kCarKillSpeed + 2.0F, 0.0F});
        for (int i = 0; i < kSimHz / 4 && world.kills() == hits; ++i) {
            world.update(gas);
        }
        ++hits;
        REQUIRE(world.kills() == hits);
        // Even the smallest drops pay for a gun after ten people.
        REQUIRE(hits <= 10);
    }
    CHECK(world.cash() == 0); // nothing can be picked up from a car

    // Stop a little past the spot, get out, and walk back over the cash.
    world.placeCar(kNearCar, {spot.x + 5.0F, spot.y}, 0.0F);
    world.update(press);
    REQUIRE_FALSE(world.playerCar());
    for (int i = 0; i < 5 * kSimHz && !world.cashDrops().empty(); ++i) {
        const Vec2 to = world.cashDrops().front().position;
        const Vec2 at = world.playerPosition();
        const float way = distanceBetween(at, to);
        InputState walk;
        walk.move = {(to.x - at.x) / way, (to.y - at.y) / way};
        world.update(walk);
    }
    CHECK(world.cashDrops().empty());
    CHECK(world.cash() >= kGunPrice);

    world.placePlayer(world.weaponSpots()[0]);
    CHECK_FALSE(world.weapon().hasGun);
    InputState buy;
    buy.buy = true;
    world.update(buy);
    CHECK(world.weapon().hasGun);
    CHECK(world.weapon().ammo == kAmmoPack);
    CHECK_FALSE(reports(world.checkInvariants(), "the cash does not add up"));
}
