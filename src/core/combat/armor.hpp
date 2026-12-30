#pragma once

// Body armor (#413). The player buys it at a weapon spot. It takes harm before
// the health does, and it never grows back. This is pure logic with no Box2D
// and no raylib.

#include "core/combat/cash.hpp"
#include "core/combat/health.hpp"

#include <cstdint>

namespace haganav::core {

inline constexpr float kMaxArmor = 100.0F;

// One price, however much armor is left. This is a first guess. #397 sets it
// once the police are in the game.
inline constexpr int kArmorPrice = 150; // shekels

// The player starts without armor.
struct Armor {
    float points = 0.0F; // 0 to kMaxArmor
};

// Takes `damage` points from the armor first. What the armor cannot take goes
// to the health. So one hard hit can use up the armor and still hurt.
// The wait for healing starts again, also when the armor takes all of it.
// Damage that is negative, zero or NaN changes nothing, as in harm().
void harmThroughArmor(Armor& armor, Health& health, float damage);

// What a weapon spot says when the player presses the armor key. It is not a
// BuyAnswer: that one is about the gun and its ammo.
enum class ArmorAnswer : std::uint8_t {
    Bought,
    TooLittleCash,
    ArmorFull, // nothing is missing, so there is nothing to sell
};

// Fills the armor up to kMaxArmor for kArmorPrice. Any answer but Bought
// changes nothing.
[[nodiscard]] ArmorAnswer buyArmor(Wallet& wallet, Armor& armor);

} // namespace haganav::core
