#pragma once

// A car's driving model: size, speeds, and the pure math that turns the
// pedals and the wheel into a new velocity and turn rate.
//
// It works on plain numbers (velocity, heading, turn rate), not on a physics
// body. The game reads those numbers from the car's Box2D body each step,
// calls stepCarMotion(), and sets the result back on the body. Box2D then
// moves the body and handles hits. That is the same pattern as the player in
// World::update(). So the tests need no physics world.
//
// This is pure logic with no raylib.

#include "core/input.hpp"
#include "core/math.hpp"

#include <numbers>

namespace haganav::core {

// --- Size ---------------------------------------------------------------------
// Cars are life size: 4.4 m long, 1.8 m wide, 1.45 m tall. The game draws
// them the same size as the physics box. Tune all the numbers below in play.
// Tests use the names, not the numbers.

// Half the car's length (x) and half its width (y), with the car facing east.
// Box2D builds boxes from half sizes.
inline constexpr Vec2 kCarHalfSize{2.2F, 0.9F}; // meters
inline constexpr float kCarHeight = 1.45F;      // meters, only for drawing
inline constexpr float kCarMass = 1200.0F;      // kilograms

// Box2D wants a density, not a mass. The mass is the density times the
// box's area, and the area is the full length times the full width. So a
// change to the size or the mass keeps the other one right.
inline constexpr float kCarDensity =
    kCarMass / (2.0F * kCarHalfSize.x * 2.0F * kCarHalfSize.y); // kg per square meter

// The distance between the front and the rear axle. A longer wheelbase turns
// in a wider circle for the same wheel angle.
inline constexpr float kCarWheelbase = 2.6F; // meters

// --- Engine and brakes --------------------------------------------------------

inline constexpr float kCarTopSpeed = 30.0F; // meters per second (108 km/h)

// The engine's full push from rest. The push fades as the car speeds up and
// is zero at top speed, so the car never passes it. The fade is
// "1 - (speed / top speed) squared". With that fade, this push takes the car
// from 0 to 100 km/h in about kCarZeroTo100Seconds. (The math: the speed
// then follows a tanh curve, and atanh(27.8 / 30) * 30 / 4.5 is about 10.9.)
inline constexpr float kCarEngineAcceleration = 10.9F; // m/s per second

// The 0 to 100 km/h time the engine push above aims for. The tests check
// that the two numbers agree.
inline constexpr float kCarZeroTo100Seconds = 4.5F;

// How fast the brake slows a moving car.
inline constexpr float kCarBrakeDeceleration = 14.0F; // m/s per second

// How fast a car with no pedal pressed slows down by itself (rolling drag).
inline constexpr float kCarCoastDeceleration = 1.5F; // m/s per second

// Reverse gear. Holding the brake on a car that has almost stopped drives it
// backward, up to this speed. The push fades the same way as the engine's.
inline constexpr float kCarReverseSpeed = 8.0F;        // meters per second
inline constexpr float kCarReverseAcceleration = 5.0F; // m/s per second

// Below this forward speed the car counts as "almost stopped". Then the
// brake pedal drives backward, and the gas pedal drives forward.
// It is not exactly zero: a car resting against a wall keeps a tiny speed
// from Box2D, and that must not stop the car from changing gear.
inline constexpr float kCarStopSpeed = 0.5F; // meters per second

// --- Steering -----------------------------------------------------------------

// The front wheels' largest angle, when the car is slow.
inline constexpr float kCarMaxSteerAngle = 35.0F * std::numbers::pi_v<float> / 180.0F;

// The wheel angle shrinks as the car speeds up, so a fast car stays easy to
// control. At this forward speed the angle is half of kCarMaxSteerAngle.
inline constexpr float kCarSteerFadeSpeed = 8.0F; // meters per second

// --- Tire grip ----------------------------------------------------------------

// The most the tires can push sideways. Each step removes the car's sideways
// speed, but only this much. A hard turn at speed needs more, so the car
// slides a little.
inline constexpr float kCarGrip = 9.0F; // m/s per second (0.9 g)

// While the car slides, the rear tires turn its nose toward where it is
// going. This is the extra turn rate, in radians per second, for each m/s
// of sideways speed. Without it, a hard turn at speed keeps turning the nose
// faster than the grip can turn the path, and the car spins out.
inline constexpr float kCarSlideRecovery = 0.4F; // radians per second per (m/s)

// The slide recovery grows from zero at rest to full at this forward speed.
// So a car that stands still and gets pushed sideways does not spin.
inline constexpr float kCarSlideRecoverySpeed = 5.0F; // meters per second

// The most turn rate the slide recovery can add. Real rear tires can only
// push so hard: once they slide, a bigger slide gives no more force. A
// normal hard turn slides at most about 3 m/s, so it stays under this cap
// (0.4 x 4 m/s). The cap matters for bigger slides, such as the 10 to
// 25 m/s slide after a handbrake turn. Without it, the nose would snap back
// 50 degrees or more the moment the grip came back.
inline constexpr float kCarMaxSlideRecovery = 1.6F; // radians per second

// How fast the tires can change the car's turn rate. A car that a crash set
// spinning keeps some of that spin for a moment, and the tires slow it down
// at this rate. The same limit makes the wheel's own turn build up over a
// few steps instead of at once. At top speed a full-lock turn is about
// 1.5 rad/s, which this reaches in about 0.2 s.
inline constexpr float kCarYawGrip = 8.0F; // radians per second, every second

// --- Handbrake ----------------------------------------------------------------
// The handbrake locks the rear wheels. A locked wheel slides instead of
// rolling, and sliding rubber holds the road less well. So in a fast turn
// the rear of the car swings out, and the car drifts. The numbers were tuned
// with a car at 20 m/s and full steer (tests/test_car.cpp). Without the
// handbrake it takes about 2.8 s to face 90 degrees to the right. With it,
// it takes about 0.8 s, and the car slides sideways at up to 15 m/s.

// How fast the locked rear wheels slow the car along its nose. It is
// weaker than the foot brake (kCarBrakeDeceleration), because only the
// rear wheels brake. From 20 m/s on a straight road, the car stops in about
// 2.7 s with the handbrake (rolling drag helps a little), and in 1.4 s with
// the foot brake.
inline constexpr float kCarHandbrakeDeceleration = 6.0F; // m/s per second

// The sideways grip while the handbrake is pulled. It takes the place of
// kCarGrip (9). With less than half the grip, the car keeps most of its
// sideways speed. The slide recovery is off too. So the car slides.
inline constexpr float kCarHandbrakeGrip = 4.0F; // m/s per second

// With the handbrake pulled, the car turns this many times as fast as the
// front wheels alone would turn it, because the loose rear swings out.
// The turn still comes from the wheel, so with straight wheels the
// handbrake only slows the car. The bicycle model's turn needs forward
// speed, and that drops as the car turns sideways. So without the gas, a
// held handbrake swings the car about 90 degrees to its path, and then the
// turn fades. With the gas held, the engine keeps up some forward speed,
// so the car keeps turning.
inline constexpr float kCarHandbrakeTurnFactor = 3.0F;

// How long the rear tires take to grip fully again after the handbrake is
// let go. The grip, the turn and the slide recovery move from their
// handbrake values back to normal over this time. So the car leaves a
// drift smoothly instead of snapping straight in one step.
inline constexpr float kCarGripReturnSeconds = 0.3F; // seconds

// --- Parked car ---------------------------------------------------------------

// A car with no driver has its parking brake on. It slows any push by up to
// this much, so a car that another car shoved slides to a stop. (A person
// on foot cannot push a car at all. Cars::limitApproach() stops the player
// at a car's side, because the player's controls push far harder than any
// brake could hold.)
inline constexpr float kCarParkingBrake = 10.0F; // m/s per second

// How fast the parking brake stops a parked car from spinning. It is the
// rate that slows a front corner of the car by about kCarParkingBrake.
inline constexpr float kCarParkedSpinBrake = kCarParkingBrake / kCarHalfSize.x; // rad/s per second

// --- The model ----------------------------------------------------------------

// How a car moves right now. The game reads the first three from the car's
// body.
struct CarMotion {
    Vec2 velocity;         // meters per second, ground axes (x east, y north)
    float heading = 0.0F;  // the way the car's nose points, in radians: 0 east, pi/2 north
    float turnRate = 0.0F; // radians per second. Positive turns counter-clockwise.
    // How loose the rear tires are: 1 slides as with the handbrake pulled,
    // 0 grips fully. The handbrake sets it. After the handbrake is let go,
    // it falls back to 0 over kCarGripReturnSeconds. Box2D knows nothing
    // about tires, so the game keeps this number with the car between steps.
    float rearSlip = 0.0F;
};

// The car's speed along the way its nose points. Negative when it rolls
// backward.
[[nodiscard]] float forwardSpeed(Vec2 velocity, float heading);

// The car's speed across the way its nose points: how fast it slides.
// Positive when it slides to its left.
[[nodiscard]] float sidewaysSpeed(Vec2 velocity, float heading);

// The front wheels' largest angle at this forward speed, in radians.
// It is kCarMaxSteerAngle at rest and shrinks as the car speeds up.
// Driving backward fast shrinks it the same way.
[[nodiscard]] float maxSteerAngle(float speed);

// One simulation step of driving. It returns the velocity and turn rate to
// set on the car's body, and the rear slip to keep for the next step. The
// heading in the result is the one from `now`, because Box2D turns the
// body, not this function.
//
// - The input goes through clampDrive() first.
// - `brake` slows a car that rolls forward. On a car that has almost stopped,
//   it drives backward. `throttle` on a car that rolls backward brakes first,
//   then drives forward.
// - Both pedals at once: the brake wins. The car brakes to a stop and stays
//   there. It does not start in either direction.
// - Steering uses a "bicycle model": one front and one rear wheel, a
//   wheelbase apart. `steer` +1 (right) turns a forward-moving car
//   clockwise. In reverse the car turns the other way, as in a real car.
// - With no driver, the pedals and the wheel do nothing, and the parking
//   brake slows any push.
// - The turn rate moves toward the one the wheel asks for, by at most
//   kCarYawGrip per second. So a spin from a crash fades over a few steps.
// - The `handbrake` locks the rear wheels. The car slows, but it never
//   reverses. It turns faster for the same wheel, and it grips less
//   sideways, so it slides. The engine still pushes. A car that has almost
//   stopped stays stopped, whatever the pedals do. Parked cars ignore it.
// - The pedals never push the car's total speed past kCarTopSpeed, even in
//   a slide. A crash may throw a car faster. Then the pedals cannot make it
//   faster still, and the brakes and the grip slow it.
// - A motion with NaN gives a stopped car. A rear slip that is NaN or out
//   of 0 to 1 is made safe first. An input field with NaN counts as
//   a released pedal or a straight wheel (see clampDrive()). The result is
//   never NaN.
[[nodiscard]] CarMotion stepCarMotion(const CarMotion& now, DriveInput input, bool hasDriver,
                                      float dt);

} // namespace haganav::core
