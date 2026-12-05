#pragma once

#include "core/math.hpp"

namespace haganav::core {

// The driving controls for one simulation step. Core reads them while the
// player sits in a car. On foot it reads `InputState::move` instead.
// Each field is a float, not a bool, so a gamepad trigger or stick can ask
// for "a little" later. The keyboard only gives 0 or 1 (or -1).
// Core clamps the fields with clampDrive() when it reads them.
struct DriveInput {
    float throttle = 0.0F; // gas pedal: 0 (off) to 1 (floored)
    float brake = 0.0F;    // brake pedal: 0 to 1. On a stopped car it drives backward.
    float steer = 0.0F;    // -1 is full left, +1 is full right, 0 is straight
    // The handbrake: 0 (off) to 1 (pulled). It locks the rear wheels, so a
    // fast car in a turn slides. See stepCarMotion().
    float handbrake = 0.0F;
};

// Player input for one simulation step. The game fills this from the
// keyboard. Headless mode fills it from a script. Core logic only reads it,
// so the simulation never needs to know which keys were pressed.
struct InputState {
    // The direction the player wants to go. Each axis is -1 to +1.
    // x points east and y points north, like every ground vector.
    // In free camera it pans the camera instead.
    Vec2 move;
    bool run = false;  // true while the run key is held down
    float zoom = 0.0F; // wheel notches, positive zooms in
    // True for one step when the debug view key (F3) is pressed. It switches
    // between the follow camera and the free camera.
    bool toggleFreeCamera = false;
    // The pedals and the wheel. The keyboard fills them from the same keys
    // as `move`. Core reads `move` on foot and `drive` in a car.
    DriveInput drive;
    // True for one step when the get in / get out key (E) is pressed.
    bool enterExit = false;
};

// Caps the length of a move vector at 1.
// The keyboard gives -1, 0, or +1 on each axis. So a diagonal press is
// (1, 1), which is about 1.41 long. Without this cap, walking diagonally
// would be 41% faster than walking straight.
// Vectors shorter than 1 stay as they are, so a gentle push (from a gamepad
// stick later) still means "go slowly".
// A NaN or infinite value becomes the zero vector, so bad input stops the
// player instead of breaking the simulation.
[[nodiscard]] Vec2 clampMove(Vec2 move);

// Keeps each driving control in its range: throttle, brake and handbrake
// in 0 to 1, steer in -1 to +1. Each field is clamped on its own, because
// they are separate controls, not one vector like `move`.
// A NaN or infinite field becomes 0, so bad input lets go of that control.
[[nodiscard]] DriveInput clampDrive(DriveInput drive);

} // namespace haganav::core
