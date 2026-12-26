#pragma once

// The traffic driver: an AI that turns a path into pedals and a steering
// wheel. It follows the path, slows down for corners, and stops at a given
// point. It never drives backward.
//
// It only returns a DriveInput, just like the keyboard does for the player.
// The car model (stepCarMotion() in core/car.hpp) does the rest. So an AI
// car obeys the same physics as the player's car.
//
// This is pure logic with no raylib and no Box2D.

#include "core/car.hpp"
#include "core/input.hpp"
#include "core/math.hpp"
#include "core/traffic/path.hpp"

#include <span>

namespace haganav::core {

// --- Steering -----------------------------------------------------------------
// The driver steers by "pure pursuit". It picks a point on the path a little
// ahead of the car, and turns the wheel so the car drives an arc through it.
// A faster car looks farther ahead, so it steers more smoothly.

// The look-ahead distance is kLookAheadBase + kLookAheadPerSpeed * speed,
// kept between kMinLookAhead and kMaxLookAhead.
inline constexpr float kLookAheadBase = 2.5F;     // meters
inline constexpr float kLookAheadPerSpeed = 0.5F; // meters per (m/s), so seconds
inline constexpr float kMinLookAhead = 4.0F;      // meters
inline constexpr float kMaxLookAhead = 14.0F;     // meters

// --- Turning ------------------------------------------------------------------
// A tight turn needs a big wheel angle. But the wheel's largest angle
// shrinks as the car speeds up (maxSteerAngle() in core/car.hpp). So a car
// that needs more wheel than it has at its speed slows down until the
// wheel can make the turn. It never slows below kMinTurnSpeed for this. A
// turn too tight for the wheel even then is taken at that crawl, as tight
// as the car can.
inline constexpr float kMinTurnSpeed = 2.0F; // meters per second

// A car off its line slows down, so it is back on the line before it
// speeds up again. A car `e` meters off drives at most
// kMinTurnSpeed + kOffLineSpeedGain / e. One meter off, that is 3 m/s.
// A tenth of a meter off, it is 12 m/s.
inline constexpr float kOffLineSpeedGain = 1.0F; // m^2/s: a speed times a distance

// --- Speed --------------------------------------------------------------------

// How hard the driver plans to brake for a corner or a stop. It is a gentle
// rate, a quarter of the car's full brake (kCarBrakeDeceleration).
inline constexpr float kComfortBrake = 3.5F; // m/s per second

// The pedals follow the target speed, but they react a little late. While
// the target falls at kComfortBrake, the car runs about 1 m/s above it. So
// the driver reads the speed caps ahead from where the car will be this
// many seconds from now. Then the car is down to a corner's cap when it
// gets to the corner, not a moment later.
inline constexpr float kPlanAheadSeconds = 0.5F;

// The driver aims to stop this far before the stop point. The pedals react
// a little late, so the car rolls on about 0.35 m past its aim. It ends up
// about 0.4 m before the stop point. (The plan-ahead above is not used for
// the stop: it shrinks to nothing as the car slows, so a car that stopped
// early would then see room ahead and creep forward.)
inline constexpr float kStopMargin = 0.75F; // meters

// --- Pedals -------------------------------------------------------------------

// The gas: throttle = kThrottleGain * (target - speed), kept in 0..1.
inline constexpr float kThrottleGain = 0.5F; // pedal per (m/s)

// The brake: brake = kBrakeGain * (speed - target - kBrakeSlack), kept in
// 0..1. The slack lets a car that is only a little too fast coast down
// instead of pressing the brake. A car past its stop point brakes fully
// instead (see drivePath()).
inline constexpr float kBrakeGain = 0.4F;  // pedal per (m/s)
inline constexpr float kBrakeSlack = 0.3F; // meters per second

// A target below this means "stop here". If the car is also no faster than
// kCarStopSpeed, the driver holds it still with both pedals (see
// drivePath()).
inline constexpr float kHoldTargetSpeed = 0.3F; // meters per second

// Both pedals down and the wheel straight. The brake wins over the gas, so
// the car brakes to a stop and stays there. It never reverses (see
// stepCarMotion()). The driver and the traffic agent both hold a car still
// with it.
inline constexpr DriveInput kHoldStop{
    .throttle = 1.0F, .brake = 1.0F, .steer = 0.0F, .handbrake = 0.0F};

// --- The driver ---------------------------------------------------------------

struct DriverCommand {
    DriveInput input;
    float lateralError = 0.0F; // meters, signed, left is +
    float targetSpeed = 0.0F;  // meters per second
};

// One step of the AI driver. `now` and `position` are the car's motion and
// its center, as the game reads them from the car's body.
//
// `stopDistance` is how far ahead, along the path, the front bumper must
// stop. Infinity means "no stop". Below zero, the bumper is already past
// the stop point.
//
// `search` is the stretch of the path where the driver looks for the car
// (see closestOnPath()). The default is the whole path. A traffic agent
// passes a short stretch around the car's last spot (see agent.hpp), so a
// path that loops back near the car cannot pull it ahead.
//
// - The wheel follows the path by pure pursuit (see the steering numbers).
// - The target speed is the path's cap at the car. It is lower when the
//   car must slow down for a lower cap ahead, or for the stop, braking at
//   kComfortBrake. It is also lower when the wheel cannot make the turn at
//   this speed, or when the car is off its line (see the turning numbers).
//   It never passes kCarTopSpeed.
// - The pedals follow the target speed. When the target is below
//   kHoldTargetSpeed and the car is no faster than kCarStopSpeed, the
//   driver presses both pedals. Then the brake wins and holds the car, and
//   it never reverses (see stepCarMotion()). The driver never presses the
//   brake alone at kCarStopSpeed or below, and it never pulls the handbrake.
// - A car past its stop point (`stopDistance` below zero) stops as fast as
//   it can. Above kCarStopSpeed the driver presses the brake fully, with
//   no gas. At kCarStopSpeed or below it holds the car with both pedals,
//   as above. The usual pedal would ease off as the car slows.
// - An empty path, a path with no direction, a NaN anywhere in the input,
//   a path point or speed cap that is not finite (see PathPoint), or an
//   empty search gives a held stop: both pedals, a straight wheel, and
//   zeros for the error and the target. The result is never NaN.
[[nodiscard]] DriverCommand drivePath(const CarMotion& now, Vec2 position,
                                      std::span<const PathPoint> path, float stopDistance,
                                      PathRange search = {});

// How soon a car can drive the stretch `range` of the path, in seconds, if
// nothing stops it. It has `speed` at the start of the stretch. It speeds up
// as hard as its engine can, and it slows down in time for the speed caps,
// at kComfortBrake. So a real car is there a little later, but hardly ever
// sooner. A guess from its speed now would be far off: a car that stands on
// a straight street can do the next 30 m in about 3 s, and one that drives
// round a small roundabout needs about 6 s.
//
// `stations` are the path's pathStations(). Only the part of the stretch that
// lies on the path counts. An empty stretch takes 0 seconds. The result is
// NaN if the path, the stations or a number does not make sense.
[[nodiscard]] float secondsAlongPath(std::span<const PathPoint> path,
                                     std::span<const float> stations, PathRange range, float speed);

} // namespace haganav::core
