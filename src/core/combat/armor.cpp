#include "core/combat/armor.hpp"

#include <algorithm>

namespace haganav::core {

void harmThroughArmor(Armor& armor, Health& health, float damage) {
    if (!(damage > 0.0F)) { // true for NaN too
        return;
    }
    const float taken = std::min(armor.points, damage);
    armor.points -= taken;
    harm(health, damage - taken);
    // harm() ignores a damage of 0, but a hit on the armor is a hit too.
    health.stepsSinceHarm = 0;
}

ArmorAnswer buyArmor(Wallet& wallet, Armor& armor) {
    // Full armor comes before too little cash: more cash would not help.
    if (armor.points >= kMaxArmor) {
        return ArmorAnswer::ArmorFull;
    }
    if (!spend(wallet, kArmorPrice)) {
        return ArmorAnswer::TooLittleCash;
    }
    armor.points = kMaxArmor;
    return ArmorAnswer::Bought;
}

} // namespace haganav::core
