#pragma once

#include "core/hud/status_panel.hpp"

#include <raylib.h>

namespace haganav::game {

// How much to scale HUD sizes on the current window: 1.0 on an 800 pixel
// tall window, 0.9 on a 720 pixel one. Every part of the HUD scales with this
// one number, so they always grow and shrink together.
[[nodiscard]] inline float hudScale() {
    return static_cast<float>(GetScreenHeight()) / core::kHudDesignHeight;
}

} // namespace haganav::game
