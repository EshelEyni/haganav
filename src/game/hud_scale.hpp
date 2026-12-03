#pragma once

#include <raylib.h>

namespace haganav::game {

// The HUD sizes in docs/art-direction.md are pixels on a window this tall.
// The plate, the minimap and the map credit all scale from this one number,
// so they always grow and shrink together.
inline constexpr float kHudDesignHeight = 800.0F;

// How much to scale HUD sizes on the current window: 1.0 on an 800 pixel
// tall window, 0.9 on a 720 pixel one.
[[nodiscard]] inline float hudScale() {
    return static_cast<float>(GetScreenHeight()) / kHudDesignHeight;
}

} // namespace haganav::game
