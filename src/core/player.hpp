#pragma once

// The player on foot: size, speeds, and the small pure functions that turn
// input into movement. The Box2D body lives in World. These functions only
// do math, so the tests need no physics world.
//
// This is pure logic with no raylib.

#include "core/math.hpp"

namespace haganav::core {

// The player is a circle this wide on the ground. A person seen from above
// is about 0.3 m. The player is 1.5 times that, so its figure reads well on
// screen (#132). The drawn figure grows with this radius (see
// kPlayerSizeScale). So a bigger figure still stops at a wall about where
// its body is, and does not look sunk into it.
inline constexpr float kPlayerRadius = 0.45F; // meters

// Top speeds. Tune them in play. Tests use the names, not the numbers.
inline constexpr float kWalkSpeed = 7.0F; // meters per second
inline constexpr float kRunSpeed = 14.0F; // meters per second

// How long the player takes to go from standing to full run speed.
// Short, so control feels quick. Not zero, so a start or stop is not a jerk.
inline constexpr float kTimeToFullSpeed = 0.1F; // seconds

// How fast the speed may change, in meters per second, every second.
// Walk speed is half of run speed, so the player reaches it in half the time.
inline constexpr float kPlayerAcceleration = kRunSpeed / kTimeToFullSpeed;

// How fast the player may turn to face a new direction.
inline constexpr float kTurnRate = 12.0F; // radians per second

// Mass per square meter of the circle. About 70 kg for the whole player.
// It makes the player much heavier than the test scene's crate, so a crate
// that bumps into the player barely pushes it.
inline constexpr float kPlayerDensity = 250.0F; // kg per square meter

// When Box2D sweeps the player's body along its path, so it stops at a wall
// instead of sinking into it (see PhysicsWorld::setSafetyFactor()).
// Without a sweep, Box2D only sees a wall that is within 2 cm at the start
// of a step. A walker moves almost 12 cm in one step, and a runner about
// 23 cm. So without a sweep the player would sink centimeters into a wall
// before Box2D pushed it back out.
// Box2D sweeps a body that moves more than this factor times its radius in
// one step. Box2D's default, 0.5, is 22.5 cm for the player: more than a
// walk, so a walking player would not be swept. At 0.1 it is 4.5 cm a step
// (2.7 m/s), so walking and running are both swept. The player then stops
// a few millimeters into a wall. Box2D warns that a low value can make a
// body hitch, but the wall-slide tests show no hitch at this value.
inline constexpr float kPlayerSafetyFactor = 0.1F;

// How much faster than a run the player may move in one step before
// fasterThanRun() says yes. It leaves room for rounding.
inline constexpr float kPlayerSpeedTolerance = 0.1F; // meters per second

// The velocity the player wants: the move input times the walk or run speed.
// clampMove() caps the input first, so a diagonal press is not faster than
// a straight one. Bad input (NaN) gives zero, so the player stops.
[[nodiscard]] Vec2 targetVelocity(Vec2 move, bool run);

// Changes `current` toward `target` by at most kPlayerAcceleration * dt.
// It works for speeding up, slowing down, and changing direction alike.
// It never overshoots: once the target is close enough, it returns it.
[[nodiscard]] Vec2 approachVelocity(Vec2 current, Vec2 target, float dt);

// Turns `facing` toward `direction` by at most kTurnRate * dt.
// Facing is an angle in radians. 0 points east, and it grows
// counter-clockwise, so pi/2 points north. It takes the short way round.
// With no direction (the zero vector, or NaN), the facing does not change.
// The result is always between -pi and pi.
[[nodiscard]] float turnToward(float facing, Vec2 direction, float dt);

// True if going from `from` to `to` in one simulation step is faster than a
// run, plus kPlayerSpeedTolerance. A point that is not finite also counts as
// too fast, so a broken position is never called fine.
// World::checkInvariants() uses it with the player's last two positions.
[[nodiscard]] bool fasterThanRun(Vec2 from, Vec2 to);

// Blends two facings: t = 0 gives `from`, t = 1 gives `to`. The renderer
// uses it to draw the facing between two simulation steps. A plain lerp()
// would go the long way round from just below pi to just above -pi, and
// spin the player for one frame. This takes the short way round.
// The result is always between -pi and pi.
[[nodiscard]] float lerpFacing(float from, float to, float t);

} // namespace haganav::core
