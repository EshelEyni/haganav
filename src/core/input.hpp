#pragma once

#include "core/math.hpp"

#include <optional>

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
    // True while the player wants to shoot: the left mouse button or F is down.
    bool fire = false;
    // The ground point the player shoots at. Only the mouse sets it. With no
    // aim point, the gun fires the way the player faces.
    std::optional<Vec2> aimPoint;
    // True for one step when the buy key (B) is pressed. It is not E, because
    // a car may stand next to a weapon spot.
    bool buy = false;
    // True for one step when the armor key (V) is pressed. It is not B, so
    // nobody pays for armor when they want ammo.
    bool buyArmor = false;
};

// How high above the ground the player aims, in meters: about chest height.
// The camera looks down from one point, so near the edge of the view a
// person's chest is drawn farther out than their feet. Aiming at the ground
// under the cursor would miss that person by up to about 1 m, in a corner.
inline constexpr float kAimHeight = 1.0F;

// Carries the input from drawn frames to simulation steps. The two do not run
// at the same rate. On a fast screen some frames run no step at all, and after
// a slow frame several steps run at once. So:
// - A press in a frame with no step waits for the next step. It is not lost.
// - A press acts in one step only, even when several steps run at once.
// - A held control (a direction, a pedal, fire) acts in every step.
// Use it like this: call addFrame() once per frame, then takeStep() once per step.
class InputBuffer {
public:
    // Adds the controls of one drawn frame. The one-step fields (zoom,
    // toggleFreeCamera, enterExit, buy, buyArmor) hold only what is new in
    // this frame.
    void addFrame(const InputState& frame);

    // The input for the next step.
    [[nodiscard]] InputState takeStep();

private:
    InputState held_;                   // the newest frame, without its one-step fields
    std::optional<InputState> waiting_; // what no step has used yet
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
