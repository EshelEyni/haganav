#include "core/combat/cash.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core {

int dropAmount(Mulberry32& random) {
    constexpr int kChoices = ((kMaxDrop - kMinDrop) / kDropStep) + 1;
    return kMinDrop + (kDropStep * static_cast<int>(random.below(kChoices)));
}

int clinicFee(int cash) {
    if (cash <= 0) {
        return 0;
    }
    // 20% is one fifth. Dividing two ints throws the rest away, so it rounds
    // down. Any rest means one more shekel.
    return (cash / 5) + (cash % 5 != 0 ? 1 : 0);
}

void pickUp(Wallet& wallet, int amount) {
    if (amount > 0) {
        wallet.cash += amount;
        wallet.pickedUp += amount;
    }
}

bool spend(Wallet& wallet, int price) {
    if (price < 0 || price > wallet.cash) {
        return false;
    }
    wallet.cash -= price;
    wallet.spent += price;
    return true;
}

int payClinic(Wallet& wallet) {
    const int fee = clinicFee(wallet.cash);
    wallet.cash -= fee;
    wallet.paidAtClinic += fee;
    return fee;
}

bool addsUp(const Wallet& wallet) {
    const int expected = wallet.startCash + wallet.pickedUp - wallet.spent - wallet.paidAtClinic;
    return wallet.cash >= 0 && wallet.cash == expected;
}

CashDrops::CashDrops() {
    // There are never more than this. So the vector takes its memory once, and
    // a drop in the middle of the game never has to wait for more.
    drops_.reserve(kMaxCashDrops);
}

void CashDrops::add(Vec2 position, int amount) {
    if (amount <= 0) {
        return;
    }
    if (drops_.size() >= kMaxCashDrops) {
        drops_.erase(drops_.begin()); // new drops go to the back, so this is the oldest
    }
    drops_.push_back({.position = position, .amount = amount});
}

void CashDrops::step() {
    for (CashDrop& drop : drops_) {
        --drop.stepsLeft;
    }
    std::erase_if(drops_, [](const CashDrop& drop) { return drop.stepsLeft <= 0; });
}

int CashDrops::takeNear(Vec2 position, float radius) {
    int sum = 0;
    // Add up a drop in the same place that removes it. So no drop can pay
    // twice, and none can go without paying.
    std::erase_if(drops_, [&](const CashDrop& drop) {
        const Vec2 away{drop.position.x - position.x, drop.position.y - position.y};
        const bool taken = std::hypot(away.x, away.y) <= radius;
        if (taken) {
            sum += drop.amount;
        }
        return taken;
    });
    return sum;
}

bool dropsInArea(std::span<const CashDrop> drops, Vec2 areaMin, Vec2 areaMax) {
    return drops.size() <= kMaxCashDrops && std::ranges::all_of(drops, [&](const CashDrop& drop) {
               // Every compare with NaN is false, so a broken position fails.
               const Vec2 at = drop.position;
               return at.x >= areaMin.x && at.x <= areaMax.x && at.y >= areaMin.y &&
                      at.y <= areaMax.y;
           });
}

std::string formatCash(int amount) {
    std::string digits = std::to_string(amount);
    // Put a comma before every third digit, from the back. Working from the
    // back means that a new comma never moves the places still to come.
    const std::size_t firstDigit = amount < 0 ? 1 : 0; // skip the minus sign
    for (std::size_t end = digits.size(); end > firstDigit + 3; end -= 3) {
        digits.insert(end - 3, ",");
    }
    return "₪ " + digits;
}

} // namespace haganav::core
