#pragma once

// The color type that all core code shares: map meshes, sun shadows and the
// painted textures. It has its own small header, so code that needs a color
// does not have to pull in the whole map mesh header.

#include <cstdint>

namespace haganav::core {

// An 8-bit RGBA color. Core code cannot use raylib's Color.
struct Rgba {
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;
    std::uint8_t a = 255;

    friend bool operator==(const Rgba&, const Rgba&) = default;
};

// The raylib layer copies arrays of Rgba straight into GPU buffers and
// images. That works only if one Rgba is exactly 4 bytes with no padding.
static_assert(sizeof(Rgba) == 4);

} // namespace haganav::core
