#pragma once

// The walk cycle of a person on foot: where the legs and arms are in their
// swing. The cycle moves with the distance walked, not with time. So a
// person who walks twice as far takes twice as many steps, and the feet do
// not slide on the ground.
//
// This is pure logic with no raylib.

#include "core/player.hpp"       // kWalkSpeed and kRunSpeed: the player's gait
#include "core/player_scale.hpp" // kPlayerFigureScale: the step length grows with it

namespace haganav::core {

// How far one full walk cycle carries a life-size person from
// buildPersonMesh(). One cycle is two steps: the left foot forward, then the
// right foot forward.
//
// The lengths come from the legs in person_mesh.cpp. The middle of a shoe
// hangs 0.85 m below the hip. At walk speed a leg swings 0.42 radians each
// way, and at run speed kRunStride (1.5) times that, 0.63 radians. So a
// foot moves 2 * 0.85 * sin(0.42), about 0.69 m, from its front point to
// its back point while walking. While running it moves 2 * 0.85 * sin(0.63),
// about 1.0 m. A foot stays on the ground for one step, from front to back.
// In that step the body must move the same distance, or the foot slides.
// Two steps make one cycle: about 1.39 m walking and 2.0 m running.
inline constexpr float kPersonWalkCycleMeters = 1.39F; // at walk speed
inline constexpr float kPersonRunCycleMeters = 2.0F;   // at run speed: a longer stride

// The same lengths for the player. Its figure is drawn kPlayerFigureScale
// (about 1.95) times as big as a life-size person, so its legs are that much
// longer, and so are its steps: about 2.7 m walking and 3.9 m running.
// If the figure scale changes, these lengths follow it, and the feet still
// do not slide. A faster speed needs no change here: the cycle moves with
// the distance, so a faster player simply takes more steps each second.
inline constexpr float kWalkCycleMeters = kPersonWalkCycleMeters * kPlayerFigureScale;
inline constexpr float kRunCycleMeters = kPersonRunCycleMeters * kPlayerFigureScale;

// How far the limbs swing at run speed. At walk speed they swing 1.
inline constexpr float kRunStride = 1.5F;

// How one kind of person walks: the length of a cycle and the speeds it
// belongs to. The player and the pedestrians are drawn at different sizes
// and move at different speeds, so each kind needs its own numbers.
struct Gait {
    float walkCycleMeters = 0.0F; // one cycle at walkSpeed and below
    float runCycleMeters = 0.0F;  // one cycle at runSpeed and above
    float walkSpeed = 0.0F;       // meters per second. The stride is 1 here.
    float runSpeed = 0.0F;        // meters per second. The stride is kRunStride here.
};

// The player's gait: today's numbers. It is the default argument of the
// functions below, so the player's calls need no change.
inline constexpr Gait kPlayerGait{kWalkCycleMeters, kRunCycleMeters, kWalkSpeed, kRunSpeed};

// The walk cycle's state. Two numbers are enough to pose the whole body.
struct WalkState {
    // Where in the cycle the person is, from 0 up to (not including) 1.
    // At 0 and 0.5 the legs pass each other. At 0.25 the left foot is
    // furthest forward. At 0.75 the right foot is.
    float phase = 0.0F;
    // How far the limbs swing: 0 when standing, 1 at walk speed, and
    // kRunStride at run speed. Standing gives the neutral pose at any phase.
    float stride = 0.0F;
};

// The length of one cycle at `speed` (meters per second). Up to the gait's
// walk speed it is the walk cycle. Between walk and run speed it grows to
// the run cycle, so running takes longer steps.
[[nodiscard]] float cycleMeters(float speed, Gait gait = kPlayerGait);

// How far the limbs swing at `speed`. It grows from 0 at a stop to 1 at the
// gait's walk speed, then on to kRunStride at its run speed.
[[nodiscard]] float strideAt(float speed, Gait gait = kPlayerGait);

// One simulation step of the cycle: the person moved `distance` meters in
// `dt` seconds. The phase moves on by the distance, so a person pushing
// into a wall (who moves nowhere) does not walk on the spot. Bad input
// (NaN, a negative distance, or no time) counts as standing still.
[[nodiscard]] WalkState advanceWalk(WalkState walk, float distance, float dt,
                                    Gait gait = kPlayerGait);

// The state between two simulation steps, for drawing. t = 0 gives `from`
// and t = 1 gives `to`. The phase only grows, so when `to` is smaller than
// `from`, the cycle wrapped past 1 between the steps. Then the phase keeps
// going forward through the wrap, not back the long way.
[[nodiscard]] WalkState lerpWalk(WalkState from, WalkState to, float t);

} // namespace haganav::core
