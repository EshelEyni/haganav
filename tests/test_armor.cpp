#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/health.hpp"

#include <doctest/doctest.h>

#include <limits>

using namespace haganav::core;

TEST_CASE("the armor takes the harm first, and the health takes the rest") {
    Armor armor{.points = 60.0F};
    Health health{.points = 80.0F};
    harmThroughArmor(armor, health, 25.0F); // less than the armor
    CHECK(armor.points == 35.0F);
    CHECK(health.points == 80.0F);
    harmThroughArmor(armor, health, 50.0F); // more than the armor
    CHECK(armor.points == 0.0F);
    CHECK(health.points == 65.0F);
    harmThroughArmor(armor, health, 5.0F); // no armor left
    CHECK(armor.points == 0.0F);
    CHECK(health.points == 60.0F);
}

TEST_CASE("full armor takes exactly 100") {
    Armor armor{.points = kMaxArmor};
    Health health;
    harmThroughArmor(armor, health, 100.0F);
    CHECK(armor.points == 0.0F);
    CHECK(health.points == kMaxHealth);
}

TEST_CASE("a hit harder than armor and health together leaves nothing") {
    for (const float damage : {250.0F, std::numeric_limits<float>::infinity()}) {
        CAPTURE(damage);
        Armor armor{.points = kMaxArmor};
        Health health;
        harmThroughArmor(armor, health, damage);
        CHECK(armor.points == 0.0F);
        CHECK(isOut(health));
    }
}

TEST_CASE("harm on the armor alone restarts the wait for healing") {
    Armor armor{.points = 60.0F};
    Health health{.points = 50.0F, .stepsSinceHarm = kHealWaitSteps};
    harmThroughArmor(armor, health, 10.0F);
    CHECK(health.points == 50.0F);
    CHECK(health.stepsSinceHarm == 0);
}

TEST_CASE("no damage changes nothing, and healing goes on") {
    for (const float damage : {0.0F, -5.0F, std::numeric_limits<float>::quiet_NaN()}) {
        CAPTURE(damage);
        Armor armor{.points = 60.0F};
        Health health{.points = 50.0F, .stepsSinceHarm = 7};
        harmThroughArmor(armor, health, damage);
        CHECK(armor.points == 60.0F);
        CHECK(health.points == 50.0F);
        CHECK(health.stepsSinceHarm == 7);
    }
}

TEST_CASE("armor fills up to 100 for the full price") {
    for (const float before : {0.0F, 40.0F, 99.5F}) {
        CAPTURE(before);
        Wallet wallet{.startCash = kArmorPrice};
        Armor armor{.points = before};
        CHECK(buyArmor(wallet, armor) == ArmorAnswer::Bought);
        CHECK(armor.points == kMaxArmor);
        CHECK(wallet.cash == 0);
        CHECK(wallet.spent == kArmorPrice);
        CHECK(addsUp(wallet));
    }
}

TEST_CASE("without enough cash, or with full armor, no armor is sold") {
    Wallet wallet{.startCash = kArmorPrice - 1};
    Armor armor{.points = 40.0F};
    CHECK(buyArmor(wallet, armor) == ArmorAnswer::TooLittleCash);
    CHECK(armor.points == 40.0F);
    CHECK(wallet.cash == kArmorPrice - 1);

    // Full armor comes before too little cash: more cash would not help.
    armor.points = kMaxArmor;
    CHECK(buyArmor(wallet, armor) == ArmorAnswer::ArmorFull);
    pickUp(wallet, 1000);
    CHECK(buyArmor(wallet, armor) == ArmorAnswer::ArmorFull);
    CHECK(wallet.spent == 0);
}
