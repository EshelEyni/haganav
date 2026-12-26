#pragma once

// The rules of the submachine gun (#336): when it fires, where the shot goes,
// and how much ammo is left. This is pure logic with no Box2D and no raylib.
// The world decides if the player may fire at all, and what the shot hits.
//
// Every time here is a whole number of simulation steps. Seconds are floats,
// and adding many of them rounds a little each time. Counting steps is exact,
// so the gun fires at the same steps in every run.

#include "core/art/mulberry32.hpp"
#include "core/fixed_timestep.hpp"
#include "core/math.hpp"

#include <optional>

namespace haganav::core {

// One shot every 6 steps is 10 shots a second.
inline constexpr int kShotSteps = 6;

// How far a shot flies. This is about the edge of the closest camera view.
inline constexpr float kSmgRange = 40.0F; // meters

// The gun has one ammo number. There are no magazines and no reload.
inline constexpr int kAmmoPack = 60;
inline constexpr int kMaxAmmo = 300;

// The spread is the largest angle between the aim and a shot, to each side,
// in degrees. A rested gun is accurate. Every shot makes the next one less so.
inline constexpr float kMinSpread = 1.5F;
inline constexpr float kMaxSpread = 5.0F;
inline constexpr float kSpreadPerShot = 0.5F;

// This many steps after its last shot, the gun is back at kMinSpread, even if
// the spread was kMaxSpread.
inline constexpr int kSpreadRestSteps = kSimHz / 2;

struct Weapon {
    bool hasGun = false;
    int ammo = 0;           // shots left, 0 to kMaxAmmo
    int stepsUntilShot = 0; // the gun can fire when this is 0
    float spread = kMinSpread;
};

// Runs one simulation step of the gun. Call it once every step, also when the
// player does not fire. It returns the direction of the shot (length 1), or
// nullopt if no shot leaves in this step.
// `trigger` is true while the player wants to fire. `aimDirection` can have
// any length. An aim that is not a direction (zero or NaN) fires nothing.
// Only a step with a shot draws a number from `random`. So the same shots
// always get the same numbers, however long the player waits between them.
[[nodiscard]] std::optional<Vec2> stepWeapon(Weapon& weapon, bool trigger, Vec2 aimDirection,
                                             Mulberry32& random);

// Gives the player the gun, and `ammo` shots on top of the ammo they have.
void giveWeapon(Weapon& weapon, int ammo);

// Adds `ammo` shots, up to kMaxAmmo. It does nothing without a gun, so there
// is never ammo without a gun. A negative number adds nothing.
void addAmmo(Weapon& weapon, int ammo);

// Takes the gun and all its ammo away. The wait for the next shot stays. So a
// player who gets a new gun at once still cannot fire faster than kShotSteps.
void takeWeapon(Weapon& weapon);

} // namespace haganav::core
