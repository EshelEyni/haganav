#include "core/combat/cash.hpp"
#include "core/text/bidi.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cstddef>
#include <limits>
#include <map>

using namespace haganav::core;

TEST_CASE("a dead person drops 10 to 40 shekels, in steps of 5") {
    Mulberry32 random{1};
    std::map<int, int> counts;
    constexpr int kDraws = 7000;
    int sum = 0;
    for (int i = 0; i < kDraws; ++i) {
        const int amount = dropAmount(random);
        ++counts[amount];
        sum += amount;
    }
    CHECK(counts.size() == 7); // 10, 15, 20, 25, 30, 35, 40
    for (const auto& [amount, count] : counts) {
        CAPTURE(amount);
        CHECK(amount >= 10);
        CHECK(amount <= 40);
        CHECK(amount % 5 == 0);
        CHECK(count > 800); // about 1000 each
    }
    CHECK(static_cast<double>(sum) / kDraws == doctest::Approx(25.0).epsilon(0.02));
}

TEST_CASE("the same seed drops the same amounts, with one draw each") {
    Mulberry32 a{7};
    Mulberry32 b{7};
    Mulberry32 counter{7};
    for (int i = 0; i < 20; ++i) {
        CHECK(dropAmount(a) == dropAmount(b));
        static_cast<void>(counter.nextU32());
    }
    CHECK(a.nextU32() == counter.nextU32());
}

TEST_CASE("the start cash buys the gun and two packs") {
    Wallet wallet;
    CHECK(wallet.cash == 200);
    CHECK(spend(wallet, kGunPrice));
    CHECK(spend(wallet, kAmmoPrice));
    CHECK(spend(wallet, kAmmoPrice));
    CHECK(wallet.cash == 20);
    CHECK_FALSE(spend(wallet, kAmmoPrice)); // not a third one
    CHECK(wallet.cash == 20);
    CHECK(addsUp(wallet));
}

TEST_CASE("ten of the smallest drops always buy a gun") {
    Wallet wallet{.startCash = 0};
    CHECK(wallet.cash == 0);
    for (int i = 0; i < 10; ++i) {
        pickUp(wallet, kMinDrop);
    }
    CHECK(spend(wallet, kGunPrice));
    CHECK(addsUp(wallet));
}

TEST_CASE("the clinic takes 20%, rounded up") {
    CHECK(clinicFee(0) == 0);
    CHECK(clinicFee(1) == 1);
    CHECK(clinicFee(4) == 1);
    CHECK(clinicFee(5) == 1);
    CHECK(clinicFee(6) == 2);
    CHECK(clinicFee(125) == 25);
    CHECK(clinicFee(1000) == 200);
    CHECK(clinicFee(-50) == 0);
    CHECK(clinicFee(std::numeric_limits<int>::max()) == 429496730); // no overflow
}

TEST_CASE("the fine is 4% for each wanted level, rounded up") {
    constexpr int kMost = std::numeric_limits<int>::max();
    struct Row {
        int cash;
        std::array<int, 6> fines; // at level 0, 1, 2, 3, 4 and 5
    };
    constexpr std::array<Row, 6> kRows{{
        {.cash = -50, .fines = {0, 0, 0, 0, 0, 0}},
        {.cash = 0, .fines = {0, 0, 0, 0, 0, 0}},
        {.cash = 1, .fines = {0, 1, 1, 1, 1, 1}},
        {.cash = 9, .fines = {0, 1, 1, 2, 2, 2}},
        {.cash = 101, .fines = {0, 5, 9, 13, 17, 21}},
        // 20 times this is far too big for an int.
        {.cash = kMost, .fines = {0, 85899346, 171798692, 257698038, 343597384, 429496730}},
    }};
    for (const Row& row : kRows) {
        for (std::size_t level = 0; level < row.fines.size(); ++level) {
            CAPTURE(row.cash);
            CAPTURE(level);
            CHECK(arrestFine(row.cash, static_cast<int>(level)) == row.fines.at(level));
            if (row.cash < 0) {
                continue; // no wallet can hold this
            }
            Wallet wallet{.startCash = row.cash};
            CHECK(payFine(wallet, static_cast<int>(level)) == row.fines.at(level));
            CHECK(wallet.paidInFines == row.fines.at(level));
            CHECK(wallet.cash == row.cash - row.fines.at(level));
            CHECK(addsUp(wallet));
        }
        // An arrest at the highest level costs as much as the clinic.
        CHECK(arrestFine(row.cash, 5) == clinicFee(row.cash));
    }
}

TEST_CASE("a level that does not exist never takes more than the cash") {
    constexpr int kMost = std::numeric_limits<int>::max();
    CHECK(arrestFine(100, -1) == 0);
    CHECK(arrestFine(100, 26) == 100); // 4 * 26 is more than 100%
    CHECK(arrestFine(kMost, kMost) == kMost);
}

TEST_CASE("a player with 125 shekels can buy the gun again after the clinic") {
    Wallet wallet{.startCash = 125};
    CHECK(payClinic(wallet) == 25);
    CHECK(wallet.cash == 100);
    CHECK(wallet.paidAtClinic == 25);
    CHECK(addsUp(wallet));
    CHECK(spend(wallet, kGunPrice));
    CHECK(wallet.cash == 0);
    CHECK(addsUp(wallet));
}

TEST_CASE("many clinic visits never take the wallet below 0") {
    Wallet wallet;
    for (int i = 0; i < 50; ++i) {
        payClinic(wallet);
        CHECK(wallet.cash >= 0);
        CHECK(addsUp(wallet));
    }
    CHECK(wallet.cash == 0);
    CHECK(payClinic(wallet) == 0);
    CHECK(wallet.paidAtClinic == kStartCash);
}

TEST_CASE("a purchase that costs too much changes nothing") {
    Wallet wallet;
    CHECK_FALSE(spend(wallet, 201));
    CHECK_FALSE(spend(wallet, std::numeric_limits<int>::max()));
    CHECK_FALSE(spend(wallet, -1)); // a negative price would hand out money
    CHECK(wallet.cash == 200);
    CHECK(wallet.spent == 0);
    CHECK(spend(wallet, 200)); // exactly all of it is fine
    CHECK(wallet.cash == 0);
    CHECK(addsUp(wallet));
}

TEST_CASE("the wallet always adds up") {
    Wallet wallet;
    Mulberry32 random{3};
    for (int i = 0; i < 1000; ++i) {
        switch (random.below(5)) {
        case 0:
            static_cast<void>(spend(wallet, kGunPrice));
            break;
        case 1:
            static_cast<void>(spend(wallet, kAmmoPrice));
            break;
        case 2:
            payClinic(wallet);
            break;
        case 3:
            payFine(wallet, 1 + static_cast<int>(random.below(5)));
            break;
        default:
            pickUp(wallet, dropAmount(random));
            break;
        }
        REQUIRE(wallet.cash >= 0);
        REQUIRE(addsUp(wallet));
    }
    // The run used every way in and out.
    CHECK(wallet.pickedUp > 0);
    CHECK(wallet.spent > 0);
    CHECK(wallet.paidAtClinic > 0);
    CHECK(wallet.paidInFines > 0);
}

TEST_CASE("a wallet that lost or gained money does not add up") {
    Wallet lost;
    lost.cash -= 1;
    CHECK_FALSE(addsUp(lost));
    Wallet gained;
    gained.cash += 1;
    CHECK_FALSE(addsUp(gained));
    Wallet belowZero;
    belowZero.cash = -10;
    belowZero.spent = 210; // the sum is right, but nobody can have -10 shekels
    CHECK_FALSE(addsUp(belowZero));
}

TEST_CASE("a negative pickup adds nothing") {
    Wallet wallet;
    pickUp(wallet, -5);
    CHECK(wallet.cash == 200);
    CHECK(addsUp(wallet));
}

TEST_CASE("taking a drop twice gives money once") {
    CashDrops drops;
    drops.add({5.0F, 5.0F}, 25);
    REQUIRE(drops.all().size() == 1);
    CHECK(drops.takeNear({5.0F, 5.5F}, 1.0F) == 25);
    CHECK(drops.all().empty());
    CHECK(drops.takeNear({5.0F, 5.5F}, 1.0F) == 0);
}

TEST_CASE("only drops within the radius are taken, and their sum is given") {
    CashDrops drops;
    drops.add({0.0F, 0.0F}, 10);
    drops.add({1.0F, 0.0F}, 15); // right at the radius counts
    drops.add({0.0F, 1.01F}, 20);
    drops.add({0.8F, 0.8F}, 40); // 1.13 m away: the radius is a circle, not a box
    CHECK(drops.takeNear({0.0F, 0.0F}, 1.0F) == 25);
    REQUIRE(drops.all().size() == 2);
    CHECK(drops.all()[0].amount == 20);
    CHECK(drops.all()[1].amount == 40);
}

TEST_CASE("a NaN position takes nothing") {
    CashDrops drops;
    drops.add({0.0F, 0.0F}, 10);
    CHECK(drops.takeNear({std::numeric_limits<float>::quiet_NaN(), 0.0F}, 1.0F) == 0);
    CHECK(drops.all().size() == 1);
}

TEST_CASE("a drop lies for 60 s, and then it is gone") {
    CashDrops drops;
    drops.add({0.0F, 0.0F}, 10);
    for (int i = 0; i < kSimHz; ++i) {
        drops.step();
    }
    drops.add({9.0F, 0.0F}, 20); // one second younger
    for (int i = 0; i < (59 * kSimHz) - 1; ++i) {
        drops.step();
    }
    CHECK(drops.all().size() == 2);
    drops.step();
    REQUIRE(drops.all().size() == 1);
    CHECK(drops.all()[0].amount == 20);
    CHECK(drops.takeNear({0.0F, 0.0F}, 1.0F) == 0); // too late
}

TEST_CASE("the oldest drop goes when there are 30") {
    CashDrops drops;
    for (int i = 0; i < 30; ++i) {
        drops.add({static_cast<float>(i), 0.0F}, i + 1);
    }
    CHECK(drops.all().size() == 30);
    CHECK(drops.all().front().amount == 1);
    drops.add({30.0F, 0.0F}, 31);
    CHECK(drops.all().size() == 30);
    CHECK(drops.all().front().amount == 2);
    CHECK(drops.all().back().amount == 31);
}

TEST_CASE("a drop of nothing is not added") {
    CashDrops drops;
    drops.add({0.0F, 0.0F}, 0);
    drops.add({0.0F, 0.0F}, -5);
    CHECK(drops.all().empty());
}

TEST_CASE("cash is shown with the shekel sign and commas") {
    CHECK(formatCash(0) == "₪ 0");
    CHECK(formatCash(20) == "₪ 20");
    CHECK(formatCash(999) == "₪ 999");
    CHECK(formatCash(1000) == "₪ 1,000");
    CHECK(formatCash(12480) == "₪ 12,480");
    CHECK(formatCash(999999) == "₪ 999,999");
    CHECK(formatCash(1234567) == "₪ 1,234,567");
    CHECK(formatCash(std::numeric_limits<int>::max()) == "₪ 2,147,483,647");
}

TEST_CASE("a negative amount keeps its minus sign") {
    CHECK(formatCash(-5) == "₪ -5");
    CHECK(formatCash(-100) == "₪ -100");
    CHECK(formatCash(-1000) == "₪ -1,000");
    CHECK(formatCash(std::numeric_limits<int>::min()) == "₪ -2,147,483,648");
}

TEST_CASE("a price in a Hebrew sentence looks like the cash in the corner") {
    CHECK(formatPriceInHebrew(1240) == "1,240 ₪"); // logical order
    for (const int amount : {0, 40, 100, 1240, 12480}) {
        CAPTURE(amount);
        // "bet", a space and the price, in the order they have on screen.
        const std::string sentence = "ב " + formatPriceInHebrew(amount);
        CHECK(toVisualOrder(std::string_view(sentence)) == formatCash(amount) + " ב");
        // The other form comes apart: the sign lands on the right.
        const std::string wrong = "ב " + formatCash(amount);
        CHECK_FALSE(toVisualOrder(std::string_view(wrong)) == formatCash(amount) + " ב");
    }
}
