#include "core/combat/weapon.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace haganav::core {

namespace {

// A shorter aim is not a direction. Its x and y are mostly rounding error.
constexpr float kMinAimLength = 1e-6F;

// The spread shrinks only in steps when the gun could fire but does not. The
// short wait between two shots of a burst does not count. Otherwise the gun
// would recover more in that wait than one shot adds, and the spread would
// never grow. So the first kShotSteps of the rest are used up by the wait.
constexpr float kSpreadShrinkPerStep =
    (kMaxSpread - kMinSpread) / static_cast<float>(kSpreadRestSteps - kShotSteps);

// The vector with the same direction and length 1, or nullopt if `v` has no
// direction. NaN and infinity end up in `length`, so one check finds them all.
std::optional<Vec2> unitVector(Vec2 v) {
    const float length = std::hypot(v.x, v.y);
    if (!std::isfinite(length) || length < kMinAimLength) {
        return std::nullopt;
    }
    return Vec2{v.x / length, v.y / length};
}

Vec2 turned(Vec2 v, float degrees) {
    const float radians = degrees * std::numbers::pi_v<float> / 180.0F;
    const float c = std::cos(radians);
    const float s = std::sin(radians);
    return {(v.x * c) - (v.y * s), (v.x * s) + (v.y * c)};
}

} // namespace

std::optional<Vec2> stepWeapon(Weapon& weapon, bool trigger, Vec2 aimDirection,
                               Mulberry32& random) {
    if (weapon.stepsUntilShot > 0) {
        --weapon.stepsUntilShot;
    }
    if (weapon.stepsUntilShot > 0) {
        return std::nullopt; // still waiting: no shot, and no rest either
    }

    const std::optional<Vec2> aim = unitVector(aimDirection);
    if (!trigger || !weapon.hasGun || weapon.ammo <= 0 || !aim) {
        weapon.spread = std::max(weapon.spread - kSpreadShrinkPerStep, kMinSpread);
        return std::nullopt;
    }

    const Vec2 shot = turned(*aim, random.range(-weapon.spread, weapon.spread));
    --weapon.ammo;
    weapon.stepsUntilShot = kShotSteps;
    weapon.spread = std::min(weapon.spread + kSpreadPerShot, kMaxSpread);
    return shot;
}

void giveWeapon(Weapon& weapon, int ammo) {
    weapon.hasGun = true;
    addAmmo(weapon, ammo);
}

void addAmmo(Weapon& weapon, int ammo) {
    if (!weapon.hasGun || ammo <= 0) {
        return;
    }
    // Compare with the free room first. Adding first could overflow the int.
    weapon.ammo += std::min(ammo, kMaxAmmo - weapon.ammo);
}

void takeWeapon(Weapon& weapon) {
    weapon.hasGun = false;
    weapon.ammo = 0;
    weapon.spread = kMinSpread;
}

} // namespace haganav::core
