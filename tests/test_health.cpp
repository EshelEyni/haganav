#include "core/car.hpp"
#include "core/combat/health.hpp"
#include "core/people/car_awareness.hpp"

#include <doctest/doctest.h>

#include <limits>

using namespace haganav::core;

namespace {

constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();

void healSteps(Health& health, int steps) {
    for (int i = 0; i < steps; ++i) {
        heal(health);
    }
}

} // namespace

TEST_CASE("three bullets take a person to 0, and two do not") {
    Health person;
    CHECK(person.points == 100.0F);
    harm(person, kBulletDamage);
    CHECK_FALSE(isOut(person));
    harm(person, kBulletDamage);
    CHECK(person.points == 32.0F);
    CHECK_FALSE(isOut(person));
    harm(person, kBulletDamage);
    CHECK(person.points == 0.0F);
    CHECK(isOut(person));
}

TEST_CASE("health never goes below 0") {
    Health health;
    harm(health, 250.0F);
    CHECK(health.points == 0.0F);
    harm(health, kBulletDamage);
    CHECK(health.points == 0.0F);

    Health other;
    harm(other, kInfinity);
    CHECK(other.points == 0.0F);
}

TEST_CASE("health never goes above 100") {
    Health health;
    healSteps(health, 2 * kHealWaitSteps);
    CHECK(health.points == 100.0F);

    harm(health, 1.0F);
    healSteps(health, 2 * kHealWaitSteps);
    CHECK(health.points == 100.0F);
}

TEST_CASE("healing starts after 10 s, at 2 points a second") {
    Health health;
    harm(health, 50.0F);
    healSteps(health, 10 * kSimHz);
    CHECK(health.points == 50.0F);
    heal(health);
    CHECK(health.points > 50.0F);

    healSteps(health, kSimHz - 1); // one whole second of healing by now
    CHECK(health.points == doctest::Approx(52.0F));
    healSteps(health, 9 * kSimHz);
    CHECK(health.points == doctest::Approx(70.0F));
}

TEST_CASE("harm starts the wait again") {
    Health health;
    harm(health, 50.0F);
    SUBCASE("while still waiting") {
        healSteps(health, kHealWaitSteps - 1);
    }
    SUBCASE("while already healing") {
        healSteps(health, kHealWaitSteps + kSimHz);
    }
    harm(health, 10.0F);
    const float after = health.points;
    healSteps(health, kHealWaitSteps);
    CHECK(health.points == after);
    heal(health);
    CHECK(health.points > after);
}

TEST_CASE("someone who is out does not heal") {
    Health health;
    harm(health, kMaxHealth);
    healSteps(health, 2 * kHealWaitSteps);
    CHECK(health.points == 0.0F);
    CHECK(isOut(health));
}

TEST_CASE("NaN, zero and negative damage do no harm") {
    Health health;
    harm(health, 50.0F);
    healSteps(health, kHealWaitSteps);
    for (const float damage : {kNan, 0.0F, -10.0F, -kInfinity}) {
        CAPTURE(damage);
        harm(health, damage);
        CHECK(health.points == 50.0F);
        CHECK(health.stepsSinceHarm == kHealWaitSteps); // the wait did not start again
    }
}

TEST_CASE("a car hurts the player by 5 points for each m/s above 3") {
    CHECK(carHitDamage(0.0F) == 0.0F);
    CHECK(carHitDamage(kKnockSpeed) == 0.0F);
    CHECK(carHitDamage(3.1F) == doctest::Approx(0.5F)); // no jump just above the limit
    CHECK(carHitDamage(10.0F) == doctest::Approx(35.0F));
    CHECK(carHitDamage(23.0F) == doctest::Approx(100.0F));

    Health player;
    harm(player, carHitDamage(23.0F));
    CHECK(isOut(player));
}

TEST_CASE("a crash hurts the driver by 3 points for each m/s lost above 8") {
    CHECK(crashDamage(0.0F) == 0.0F);
    CHECK(crashDamage(8.0F) == 0.0F);
    CHECK(crashDamage(8.1F) == doctest::Approx(0.3F).epsilon(1e-4));
    CHECK(crashDamage(30.0F) == doctest::Approx(66.0F));
}

TEST_CASE("the driver survives a wall at top speed, and braking never hurts") {
    Health driver;
    harm(driver, crashDamage(kCarTopSpeed));
    CHECK(driver.points == doctest::Approx(34.0F));

    const float brakeStep = kCarBrakeDeceleration / static_cast<float>(kSimHz);
    CHECK(brakeStep < 0.25F);
    CHECK(crashDamage(brakeStep) == 0.0F);
}

TEST_CASE("NaN and negative speeds do no damage") {
    for (const float speed : {kNan, -1.0F, -30.0F, -kInfinity}) {
        CAPTURE(speed);
        CHECK(carHitDamage(speed) == 0.0F);
        CHECK(crashDamage(speed) == 0.0F);
    }
}
