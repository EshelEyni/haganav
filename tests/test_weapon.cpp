#include "core/combat/weapon.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

using namespace haganav::core;

namespace {

constexpr Vec2 kEast{1.0F, 0.0F};

Weapon gunWith(int ammo) {
    Weapon weapon;
    giveWeapon(weapon, ammo);
    return weapon;
}

// Holds the trigger for `steps` steps and returns the shots that left.
std::vector<Vec2> holdTrigger(Weapon& weapon, int steps, Mulberry32& random, Vec2 aim = kEast) {
    std::vector<Vec2> shots;
    for (int i = 0; i < steps; ++i) {
        if (const auto shot = stepWeapon(weapon, true, aim, random)) {
            shots.push_back(*shot);
        }
    }
    return shots;
}

// The angle from `aim` to `shot` in degrees, always positive.
float degreesBetween(Vec2 aim, Vec2 shot) {
    const float cross = (aim.x * shot.y) - (aim.y * shot.x);
    const float dot = (aim.x * shot.x) + (aim.y * shot.y);
    return std::abs(std::atan2(cross, dot)) * 180.0F / std::numbers::pi_v<float>;
}

} // namespace

TEST_CASE("one second with the trigger down gives exactly 10 shots") {
    Weapon weapon = gunWith(kMaxAmmo);
    Mulberry32 random{1};
    CHECK(holdTrigger(weapon, kSimHz, random).size() == 10);
    CHECK(holdTrigger(weapon, kSimHz, random).size() == 10); // and so does the next one
    CHECK(weapon.ammo == kMaxAmmo - 20);
}

TEST_CASE("the first shot leaves at once, and the next one 6 steps later") {
    Weapon weapon = gunWith(kAmmoPack);
    Mulberry32 random{1};
    for (int i = 0; i <= 2 * kShotSteps; ++i) {
        CAPTURE(i);
        CHECK(stepWeapon(weapon, true, kEast, random).has_value() == (i % kShotSteps == 0));
    }
}

TEST_CASE("quick clicks do not fire faster than a held trigger") {
    Weapon weapon = gunWith(kAmmoPack);
    Mulberry32 random{1};
    int shots = 0;
    for (int i = 0; i < kShotSteps; ++i) {
        const bool click = i % 2 == 0; // down, up, down, up...
        shots += stepWeapon(weapon, click, kEast, random).has_value() ? 1 : 0;
    }
    CHECK(shots == 1);
}

TEST_CASE("a pack holds 60 shots, and then the gun does not fire") {
    Weapon weapon = gunWith(kAmmoPack);
    Mulberry32 random{1};
    CHECK(holdTrigger(weapon, 60 * kShotSteps, random).size() == 60);
    CHECK(weapon.ammo == 0);
    CHECK(weapon.hasGun);
    CHECK(holdTrigger(weapon, kSimHz, random).empty());
    CHECK(weapon.ammo == 0);

    addAmmo(weapon, kAmmoPack);
    CHECK(holdTrigger(weapon, 1, random).size() == 1);
}

TEST_CASE("ammo never passes the cap") {
    Weapon weapon = gunWith(kAmmoPack);
    for (int i = 0; i < 10; ++i) {
        addAmmo(weapon, kAmmoPack);
        CHECK(weapon.ammo <= kMaxAmmo);
    }
    CHECK(weapon.ammo == kMaxAmmo);
    addAmmo(weapon, std::numeric_limits<int>::max());
    CHECK(weapon.ammo == kMaxAmmo);
    CHECK(gunWith(kMaxAmmo + 1).ammo == kMaxAmmo);
}

TEST_CASE("a negative number of shots adds nothing") {
    Weapon weapon = gunWith(kAmmoPack);
    addAmmo(weapon, -10);
    CHECK(weapon.ammo == kAmmoPack);
    CHECK(gunWith(-10).ammo == 0);
}

TEST_CASE("without a gun there is no ammo and no shot") {
    Weapon weapon;
    Mulberry32 random{1};
    addAmmo(weapon, kAmmoPack);
    CHECK(weapon.ammo == 0);
    CHECK(holdTrigger(weapon, kSimHz, random).empty());
}

TEST_CASE("taking the gun takes the ammo too, and a new gun does not fire sooner") {
    Weapon weapon = gunWith(kMaxAmmo);
    Mulberry32 random{1};
    CHECK(holdTrigger(weapon, kSimHz - kShotSteps + 1, random).size() == 10); // ends with a shot
    takeWeapon(weapon);
    CHECK_FALSE(weapon.hasGun);
    CHECK(weapon.ammo == 0);

    giveWeapon(weapon, kAmmoPack);
    CHECK(weapon.ammo == kAmmoPack);
    CHECK(weapon.spread == kMinSpread);
    CHECK(holdTrigger(weapon, kShotSteps - 1, random).empty());
    CHECK(holdTrigger(weapon, 1, random).size() == 1);
}

TEST_CASE("every shot is within the spread at that moment") {
    // Many seeds and a slanted aim, so the shots cover the whole spread.
    const Vec2 aim{-3.0F, 4.0F};
    float widest = 0.0F;
    for (std::uint32_t seed = 0; seed < 50; ++seed) {
        Weapon weapon = gunWith(kMaxAmmo);
        Mulberry32 random{seed};
        for (int i = 0; i < 2 * kSimHz; ++i) {
            const float spread = weapon.spread; // before the shot makes it grow
            if (const auto shot = stepWeapon(weapon, true, aim, random)) {
                const float angle = degreesBetween(aim, *shot);
                REQUIRE(angle <= spread + 0.001F); // room for float rounding
                REQUIRE(std::hypot(shot->x, shot->y) == doctest::Approx(1.0F));
                widest = std::max(widest, angle);
            }
        }
    }
    CHECK(widest > 0.95F * kMaxSpread); // the shots really use the spread
}

TEST_CASE("shots go to both sides of the aim") {
    Weapon weapon = gunWith(kMaxAmmo);
    Mulberry32 random{1};
    int left = 0;
    int right = 0;
    for (const Vec2 shot : holdTrigger(weapon, 5 * kSimHz, random)) {
        (shot.y > 0.0F ? left : right) += 1;
    }
    CHECK(left > 10);
    CHECK(right > 10);
}

TEST_CASE("the spread grows by half a degree a shot, up to 5 degrees") {
    Weapon weapon = gunWith(kMaxAmmo);
    Mulberry32 random{1};
    CHECK(weapon.spread == 1.5F);
    for (int shot = 1; shot <= 20; ++shot) {
        CAPTURE(shot);
        REQUIRE(holdTrigger(weapon, kShotSteps, random).size() == 1);
        CHECK(weapon.spread ==
              doctest::Approx(std::min(1.5F + (0.5F * static_cast<float>(shot)), 5.0F)));
    }
    CHECK(weapon.spread == 5.0F);
}

TEST_CASE("half a second after the last shot, the spread is back at 1.5 degrees") {
    Weapon weapon = gunWith(kMaxAmmo);
    Mulberry32 random{1};
    REQUIRE(holdTrigger(weapon, kSimHz - kShotSteps + 1, random).size() == 10);
    REQUIRE(weapon.spread == 5.0F);

    float last = weapon.spread;
    for (int i = 1; i <= kSimHz / 2; ++i) {
        CHECK_FALSE(stepWeapon(weapon, false, kEast, random).has_value());
        CHECK(weapon.spread <= last);
        last = weapon.spread;
        if (i == kSimHz / 4) {
            CHECK(weapon.spread > 3.0F); // it shrinks slowly, not all at once
        }
    }
    CHECK(weapon.spread == 1.5F);
    CHECK_FALSE(stepWeapon(weapon, false, kEast, random).has_value());
    CHECK(weapon.spread == 1.5F); // and it stays there
}

TEST_CASE("the same seed gives the same shots") {
    Weapon a = gunWith(kAmmoPack);
    Weapon b = gunWith(kAmmoPack);
    Weapon c = gunWith(kAmmoPack);
    Mulberry32 randomA{7};
    Mulberry32 randomB{7};
    Mulberry32 randomC{8};
    const auto shotsA = holdTrigger(a, kSimHz, randomA);
    const auto shotsB = holdTrigger(b, kSimHz, randomB);
    const auto shotsC = holdTrigger(c, kSimHz, randomC);
    REQUIRE(shotsA.size() == shotsB.size());
    bool otherSeedDiffers = false;
    for (std::size_t i = 0; i < shotsA.size(); ++i) {
        CHECK(shotsA[i].x == shotsB[i].x);
        CHECK(shotsA[i].y == shotsB[i].y);
        otherSeedDiffers = otherSeedDiffers || shotsA[i].y != shotsC[i].y;
    }
    CHECK(otherSeedDiffers);
}

TEST_CASE("a step with no shot draws no random number") {
    Mulberry32 random{7};
    Mulberry32 untouched{7};
    SUBCASE("the trigger is up") {
        Weapon weapon = gunWith(kAmmoPack);
        CHECK_FALSE(stepWeapon(weapon, false, kEast, random).has_value());
    }
    SUBCASE("no gun") {
        Weapon weapon;
        CHECK_FALSE(stepWeapon(weapon, true, kEast, random).has_value());
    }
    SUBCASE("no ammo") {
        Weapon weapon = gunWith(0);
        CHECK_FALSE(stepWeapon(weapon, true, kEast, random).has_value());
    }
    SUBCASE("the wait between two shots") {
        Weapon weapon = gunWith(kAmmoPack);
        CHECK(stepWeapon(weapon, true, kEast, random).has_value());
        static_cast<void>(untouched.nextU32()); // the one number for that shot
        CHECK(holdTrigger(weapon, kShotSteps - 1, random).empty());
    }
    CHECK(random.nextU32() == untouched.nextU32());
}

TEST_CASE("an aim that is not a direction fires nothing") {
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
    constexpr float kInfinity = std::numeric_limits<float>::infinity();
    Weapon weapon = gunWith(kAmmoPack);
    Mulberry32 random{7};
    Mulberry32 untouched{7};
    for (const Vec2 aim : {Vec2{}, Vec2{kNan, 1.0F}, Vec2{1.0F, kNan}, Vec2{kInfinity, 0.0F},
                           Vec2{kInfinity, kNan}}) {
        CHECK(holdTrigger(weapon, kSimHz, random, aim).empty());
    }
    CHECK(weapon.ammo == kAmmoPack);
    CHECK(random.nextU32() == untouched.nextU32());

    // The gun did not start a wait, so a good aim fires at once.
    CHECK(stepWeapon(weapon, true, kEast, random).has_value());
}

TEST_CASE("the length of the aim does not matter") {
    Weapon a = gunWith(kAmmoPack);
    Weapon b = gunWith(kAmmoPack);
    Mulberry32 randomA{7};
    Mulberry32 randomB{7};
    const auto closeAim = stepWeapon(a, true, {0.0F, 0.01F}, randomA);
    const auto farAim = stepWeapon(b, true, {0.0F, 1000.0F}, randomB);
    REQUIRE(closeAim.has_value());
    REQUIRE(farAim.has_value());
    CHECK(closeAim->x == doctest::Approx(farAim->x));
    CHECK(closeAim->y == doctest::Approx(farAim->y));
}
