#pragma once

// Canopy pictures for trees, palms, bushes and bougainvillea, painted by
// code from a seed. Colors come from docs/art-direction.md ("Palette").
//
// All pictures sit side by side in one image, an "atlas". One texture then
// serves every plant, so all canopies draw with one draw call. Outside each
// canopy the pixels are see-through (alpha 0).

#include "core/art/image.hpp"
#include "core/map/plants.hpp"
#include "core/math.hpp"

#include <cstdint>

namespace haganav::core {

inline constexpr int kCanopyCellSize = 128; // pixels on each side of one picture
inline constexpr int kCanopyPictures = 2;   // pictures per plant kind

// One column per plant kind, one row per picture.
inline constexpr int kCanopyAtlasWidth = kCanopyCellSize * kPlantKindCount;
inline constexpr int kCanopyAtlasHeight = kCanopyCellSize * kCanopyPictures;

// A canopy reaches this share of the way from its cell's middle to the
// cell's edge. The rest is a see-through margin. It keeps one picture from
// bleeding into the next when the GPU blends nearby pixels.
inline constexpr float kCanopyFill = 0.9F;

// How many sizes of the atlas the GPU gets (see mipChain() in image.hpp):
// 128, 64 and 32 pixels per picture. A far-away canopy is drawn from the
// smallest one, never from a smaller copy.
//
// Why stop there? At 32 pixels, the see-through margin is still more than
// one pixel wide. The GPU blends each pixel it reads with its neighbors, so
// at a picture's edge it mixes two clear pixels: nothing from the next
// picture leaks in. At 16 pixels the margin is under one pixel, and at 4 a
// whole picture is one pixel. Then a tree would get a purple rim from the
// bougainvillea next to it in the atlas (#77).
inline constexpr int kCanopyMipLevels = 3;

// One picture in the atlas, as texture coordinates from 0 to 1. `min` is
// its top-left (north-west) corner, and `max` its bottom-right corner.
struct UvRect {
    Vec2 min;
    Vec2 max;
};

// Where the picture `picture` of `kind` is. A picture number past the last
// one wraps around.
[[nodiscard]] UvRect canopyCell(PlantKind kind, int picture);

// Paints the atlas. The same seed always gives the same pixels.
//
// Each picture is lit from the south-west, like the rest of the city: the
// light leaves sit on that side. Image row 0 is north.
[[nodiscard]] ImageRgba makeCanopyAtlas(std::uint32_t seed);

// The atlas in plain white, with the same alpha. The shadow mask draws the
// canopy shadows with it: a shadow needs only the canopy's outline.
[[nodiscard]] ImageRgba canopySilhouette(const ImageRgba& atlas);

} // namespace haganav::core
