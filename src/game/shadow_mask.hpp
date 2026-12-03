#pragma once

#include "game/gpu_resources.hpp"

#include <raylib.h>

#include <functional>

namespace haganav::game {

// The sun shadow mask from docs/art-direction.md ("Light and shadow").
//
// Every shadow is drawn into one texture first, as plain coverage: a pixel
// is in shade or it is not. Then blend() lays the mask over the screen once,
// in the shadow color. Two shadows that overlap only fill the same mask
// pixel twice, so they never make the ground darker.
//
// Use, once per frame, outside BeginMode3D:
//   1. render() the shadow shapes into the mask,
//   2. draw the ground,
//   3. blend() the mask,
//   4. draw the things that stand in the sun, such as buildings.
// The things drawn in step 4 cover the mask, so shadows fall on the ground only.
class ShadowMask {
public:
    // Clears the mask and draws the shadow shapes into it, seen by `camera`.
    // `drawShapes` draws them in 3D, in core::kShadowCoverage. Call it outside
    // BeginMode3D: it starts and ends its own 3D mode on the mask.
    void render(const Camera3D& camera, const std::function<void()>& drawShapes);

    // Darkens the screen under the mask once, in core::kShadowColor. Call it
    // outside BeginMode3D, after render() in the same frame.
    void blend() const;

private:
    RenderTarget target_; // RAII: owns the mask texture on the GPU
    bool ready_ = false;  // render() filled the mask this frame
};

} // namespace haganav::game
