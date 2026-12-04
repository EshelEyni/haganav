#pragma once

// The walk cycle of a person on foot: where the legs and arms are in their
// swing. The cycle moves with the distance walked, not with time. So a
// person who walks twice as far takes twice as many steps, and the feet do
// not slide on the ground.
//
// This is pure logic with no raylib.

namespace haganav::core {

// How far one full walk cycle carries a person. One cycle is two steps: the
// left foot forward, then the right foot forward.
inline constexpr float kWalkCycleMeters = 2.0F; // at walk speed
inline constexpr float kRunCycleMeters = 3.6F;  // at run speed: a longer stride

// How far the limbs swing at run speed. At walk speed they swing 1.
inline constexpr float kRunStride = 1.5F;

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

// The length of one cycle at `speed` (meters per second). Up to walk speed
// it is kWalkCycleMeters. Between walk and run speed it grows to
// kRunCycleMeters, so running takes longer steps.
[[nodiscard]] float cycleMeters(float speed);

// How far the limbs swing at `speed`. It grows from 0 at a stop to 1 at walk
// speed, then on to kRunStride at run speed.
[[nodiscard]] float strideAt(float speed);

// One simulation step of the cycle: the person moved `distance` meters in
// `dt` seconds. The phase moves on by the distance, so a person pushing
// into a wall (who moves nowhere) does not walk on the spot. Bad input
// (NaN, a negative distance, or no time) counts as standing still.
[[nodiscard]] WalkState advanceWalk(WalkState walk, float distance, float dt);

// The state between two simulation steps, for drawing. t = 0 gives `from`
// and t = 1 gives `to`. The phase only grows, so when `to` is smaller than
// `from`, the cycle wrapped past 1 between the steps. Then the phase keeps
// going forward through the wrap, not back the long way.
[[nodiscard]] WalkState lerpWalk(WalkState from, WalkState to, float t);

} // namespace haganav::core
