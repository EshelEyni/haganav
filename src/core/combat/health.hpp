#pragma once

// The rules for harm and healing (#337), for people on the street and for the
// player. This is pure logic with no Box2D and no raylib. The world finds out
// who was hit and how fast. These rules say how much it hurts.

#include "core/fixed_timestep.hpp"

namespace haganav::core {

inline constexpr float kMaxHealth = 100.0F;

// Healing waits this long after the last harm. Then it is slow and steady.
inline constexpr int kHealWaitSteps = 10 * kSimHz;
inline constexpr float kHealPerSecond = 2.0F;

struct Health {
    float points = kMaxHealth; // 0 to kMaxHealth
    // Simulation steps since the last harm. It stops counting at
    // kHealWaitSteps, because nothing needs to know more than "long enough".
    int stepsSinceHarm = 0;
};

// Takes `damage` points away, but never goes below 0. The wait for healing
// starts again. Damage that is negative, zero or NaN is no harm at all: it
// changes nothing, and healing goes on.
void harm(Health& health, float damage);

// Runs one simulation step of healing. Only the player heals, so call it once
// every step for the player and never for people on the street. Someone who is
// out does not heal. They need a fresh Health.
void heal(Health& health);

// True when no health is left.
[[nodiscard]] bool isOut(const Health& health);

// --- How much a hit hurts ------------------------------------------------------

// Three bullets kill a person. Two leave them with 32 points.
inline constexpr float kBulletDamage = 34.0F;

// A car that hits the player on foot takes this much for each m/s above
// kKnockSpeed (car_awareness.hpp). So a hit at 10 m/s takes 35 points, and a
// hit at 23 m/s takes all 100.
inline constexpr float kCarHitDamagePerSpeed = 5.0F;

// A crash that changes the car's velocity by up to this much in one step is free.
// The brake takes only 0.23 m/s in a step, so braking never hurts.
inline constexpr float kCrashFreeSpeed = 8.0F; // meters per second

// Above that, each m/s takes this much. A wall at 30 m/s takes 66 points.
inline constexpr float kCrashDamagePerSpeed = 3.0F;

// The damage to the player on foot when a car hits them at `speed`, in meters
// per second. hitSpeed() in car_awareness.hpp measures that speed.
// A negative speed or NaN gives 0. The result can be more than kMaxHealth.
[[nodiscard]] float carHitDamage(float speed);

// The damage to the driving player when a crash changes the car's velocity by
// `velocityChange` meters per second in one simulation step. It is the length
// of the change, so the way the car goes counts too (see World::hurtPlayer()).
// A negative value or NaN gives 0.
[[nodiscard]] float crashDamage(float velocityChange);

} // namespace haganav::core
