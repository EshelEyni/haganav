#pragma once

#include "core/math.hpp"

#include <string>
#include <vector>

namespace haganav::core {

// The word עצור ("stop"), painted on the road before a stop line.
//
// The letters are flat polygons, not a font texture. Their outlines come
// from the game's font, DejaVu Sans (assets/fonts/DejaVuSans.ttf), with each
// curve cut down to straight lines. So core can build the paint as plain
// triangles, with no font code and no GPU.

// The word in visual order: the order of its letters from left to right on
// the road. Hebrew reads right to left, so this is the logical order turned
// around.
[[nodiscard]] std::u32string stopWordVisualOrder();

// The letters of the word, one counter-clockwise polygon per letter, from
// left to right. The frame is local: x points to the reader's right, y
// points up the letters, toward where the driver is going. The word is
// `width` meters wide and its letters are `length` meters tall, centered on
// (0, 0). Road text is stretched along the road on purpose: the driver sees
// it at a low angle, so long letters read better.
[[nodiscard]] std::vector<std::vector<Vec2>> stopWordOutlines(float width, float length);

} // namespace haganav::core
