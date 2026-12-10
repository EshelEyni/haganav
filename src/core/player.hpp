#pragma once

// The player on foot: size, speeds, and the small pure functions that turn
// input into movement. The Box2D body lives in World. These functions only
// do math, so the tests need no physics world.
//
// This is pure logic with no raylib.

#include "core/fixed_timestep.hpp"
#include "core/math.hpp"

#include <span>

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

// Mass per square meter of the circle. About 160 kg for the whole player.
// It makes the player much heavier than the test scene's 4 kg crate, so a
// crate that bumps into the player barely pushes it.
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

// How far from the player's edge the world looks for solids before it
// limits the player's speed into a car (see Cars::limitApproach()).
// Box2D gives a body a contact with each solid closer than 2 cm (its
// "speculative distance") at the start of a step. In the step, that contact
// slides the player along the solid, and the slide can turn it toward a car.
// A solid farther away gets no contact: the sweep stops the player at it,
// with no slide. So only solids within 2 cm can turn the player. 5 cm
// leaves room for rounding. A solid in the list that Box2D had no contact
// with does no harm: the player then slides along it, instead of the sweep
// stopping it there.
inline constexpr float kSolidLookout = 0.05F; // meters

// How much faster than a run the player may move in one step before
// fasterThanRun() says yes. It leaves room for rounding.
inline constexpr float kPlayerSpeedTolerance = 0.1F; // meters per second

// Another body that moves and can push the player, such as the test crate
// or an awake car.
struct MovingBody {
    Vec2 position;       // its center, in meters
    float radius = 0.0F; // a circle around the whole body, in meters
    float speed = 0.0F;  // meters per second
};

// Box2D lets two bodies start to push each other a little before they
// touch, and lets them rest a little into each other. fastestPusher() adds
// this much to the gap it allows, so a real push is never missed.
inline constexpr float kPushSlack = 0.1F; // meters

// How long a push still counts after the pushing body has gone. A pushed
// player keeps some of the push speed, and the controls need a few steps to
// slow it back down to a run. Even a push 60 m/s faster than a run is gone
// in about half a second, whatever way the player steers. One second leaves
// room to spare.
inline constexpr int kPushMemorySteps = kSimHz;

// What the player remembers about recent pushes.
struct PushMemory {
    float speed = 0.0F; // how much faster than a run a push lets it move, m/s
    int stepsLeft = 0;  // steps until the push stops counting
};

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

// The speed of the fastest body in `bodies` that may have touched the
// player in one step, or 0 if none could. `player` is the player's center
// and `playerSpeed` its speed, both at the same moment as the bodies.
// Two round things touch when the gap between their circles is 0. In one
// step, that gap grows or shrinks by at most their two speeds times the
// step time. So a body counts if its gap is no more than that, plus
// kPushSlack. A body with a value that is not finite never counts.
[[nodiscard]] float fastestPusher(Vec2 player, float playerSpeed,
                                  std::span<const MovingBody> bodies);

// The memory one step later. `pushSpeed` is the fastest pusher this step
// (0 for none). `ownSpeed` is how fast the player moved before the push.
// A push adds its speed to whatever the player already had above a run.
// Many hits in a row add up that way, but a long steady push does not.
// With no push, the memory counts down and then forgets.
//
// Why "adds its speed": a hit can give the player at most the pusher's own
// speed on top of the player's speed. That holds when the hit does not
// bounce, or when the pusher is no heavier than the player (the 4 kg crate
// bounces, but it is light). A heavy body that bounces could throw the
// player at up to twice its own speed. So the cars of milestone 4 must not
// bounce off the player, or this allowance must grow.
[[nodiscard]] PushMemory rememberPush(PushMemory memory, float pushSpeed, float ownSpeed);

// True if `speed` is faster than a run plus `pushSpeed`, plus
// kPlayerSpeedTolerance. `pushSpeed` is the extra speed a recent push
// allows (PushMemory::speed). A negative or NaN push allows nothing. A
// speed that is NaN counts as too fast, so a broken value is never fine.
[[nodiscard]] bool fasterThanRun(float speed, float pushSpeed = 0.0F);

// The same test for the distance from `from` to `to` in one simulation
// step. A point that is not finite counts as too fast.
// World::checkInvariants() uses it with the player's last two positions.
[[nodiscard]] bool fasterThanRun(Vec2 from, Vec2 to, float pushSpeed = 0.0F);

// Blends two facings: t = 0 gives `from`, t = 1 gives `to`. The renderer
// uses it to draw the facing between two simulation steps. A plain lerp()
// would go the long way round from just below pi to just above -pi, and
// spin the player for one frame. This takes the short way round.
// The result is always between -pi and pi.
[[nodiscard]] float lerpFacing(float from, float to, float t);

} // namespace haganav::core
