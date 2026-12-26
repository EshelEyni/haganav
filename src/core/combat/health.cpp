#include "core/combat/health.hpp"

#include "core/people/car_awareness.hpp"

#include <algorithm>

namespace haganav::core {

namespace {

// 0 up to `freeSpeed`, then a straight line that climbs `perSpeed` for each
// m/s. There is no jump at `freeSpeed`: a hit just above it hurts very little.
float damageAbove(float speed, float freeSpeed, float perSpeed) {
    // Every comparison with NaN is false. So NaN takes the "no damage" way.
    return speed > freeSpeed ? (speed - freeSpeed) * perSpeed : 0.0F;
}

} // namespace

void harm(Health& health, float damage) {
    if (damage > 0.0F) { // false for NaN too
        health.points = std::max(health.points - damage, 0.0F);
        health.stepsSinceHarm = 0;
    }
}

void heal(Health& health) {
    if (isOut(health)) {
        return;
    }
    if (health.stepsSinceHarm < kHealWaitSteps) {
        ++health.stepsSinceHarm;
        return;
    }
    constexpr float kHealPerStep = kHealPerSecond / static_cast<float>(kSimHz);
    health.points = std::min(health.points + kHealPerStep, kMaxHealth);
}

bool isOut(const Health& health) {
    return health.points <= 0.0F;
}

float carHitDamage(float speed) {
    return damageAbove(speed, kKnockSpeed, kCarHitDamagePerSpeed);
}

float crashDamage(float velocityChange) {
    return damageAbove(velocityChange, kCrashFreeSpeed, kCrashDamagePerSpeed);
}

} // namespace haganav::core
