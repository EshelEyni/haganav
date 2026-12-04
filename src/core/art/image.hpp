#pragma once

// A small RGBA picture in memory, and the painters that draw on it.
// Procedural textures (surface_textures.hpp) are painted with these.

#include "core/art/mulberry32.hpp"
#include "core/color.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// A position or a size in pixels. x points right and y points down, the way
// image rows run. Core's Vec2 means meters with y pointing north, so the
// painters take this type instead. Passing a Vec2 by mistake does not compile.
struct PixelVec {
    float x = 0.0F;
    float y = 0.0F;
};

// The raylib layer hands pixels() straight to the GPU, so Rgba must be
// exactly 4 bytes with no padding.
static_assert(sizeof(Rgba) == 4);

// A width x height picture. Row 0 is the top row, and pixel (x, y) is at
// index y * width + x. raylib's Image uses the same layout.
//
// An image is as opaque as its fill color. blend() mixes colors and keeps
// alpha as it is. Only setAlpha() and set() change it.
class ImageRgba {
public:
    // A picture filled with one color. A size below 1 becomes 1, so the
    // image is never empty.
    ImageRgba(int width, int height, Rgba fill);

    [[nodiscard]] int width() const { return width_; }
    [[nodiscard]] int height() const { return height_; }
    [[nodiscard]] std::span<const Rgba> pixels() const { return pixels_; }

    // The pixel at (x, y). Coordinates wrap around the edges, so x = -1 is
    // the last column and x = width is the first one again.
    [[nodiscard]] Rgba at(int x, int y) const;

    // Paint `color` over pixel (x, y). The color's alpha says how see-through
    // the paint is. `coverage` (0 to 1) says how much of the pixel the shape
    // covers. Coordinates wrap like at().
    //
    // Every painter below goes through here. A shape that runs off the right
    // edge comes back in on the left. That is why the textures tile with no seam.
    void blend(int x, int y, Rgba color, float coverage = 1.0F);

    // Sets how solid pixel (x, y) is, from 0 (see-through) to 255 (solid).
    // Its color stays. Coordinates wrap like at(). Canopy pictures use this
    // to cut out their outline (see canopy_textures.hpp).
    void setAlpha(int x, int y, std::uint8_t alpha);

    // Replaces pixel (x, y) with `color`, alpha too. Coordinates wrap like at().
    void set(int x, int y, Rgba color);

private:
    [[nodiscard]] std::size_t indexOf(int x, int y) const;

    int width_;
    int height_;
    std::vector<Rgba> pixels_;
};

// The image at half its width and height. Each new pixel is the average of
// a 2 x 2 block of old pixels, alpha too (a "box filter"). An odd last row
// or column is dropped, and a side of 1 pixel stays 1.
//
// A block never reaches across a multiple of 2 pixels. So when an image is
// made of pictures whose sides are powers of 2 (an atlas), each new pixel
// still comes from one picture only.
[[nodiscard]] ImageRgba halfSize(const ImageRgba& image);

// `image` and its smaller copies, biggest first: `levels` images in all,
// each half the size of the one before. The GPU calls these "mipmaps" and
// draws a far-away surface from a small copy, so it does not shimmer.
[[nodiscard]] std::vector<ImageRgba> mipChain(const ImageRgba& image, int levels);

// The painters. Positions and sizes are in pixels, and fractions are fine:
// a pixel that a shape only partly covers gets a lighter coat of paint
// (anti-aliasing).
//
// A shape that runs off one edge comes back in on the other (see blend()).
// A shape that is larger than the image is cut to the image size. It is not
// wrapped round a second time, so no painter ever paints the same pixel twice.

// A rectangle with its top-left corner at `topLeft`.
void fillRect(ImageRgba& image, PixelVec topLeft, PixelVec size, Rgba color);

// An ellipse with half-axes `radii`, turned by `angle` radians.
void fillEllipse(ImageRgba& image, PixelVec center, PixelVec radii, float angle, Rgba color);

// A line `width` pixels wide through all `points`, in order.
void strokePolyline(ImageRgba& image, std::span<const PixelVec> points, float width, Rgba color);

// `count` small square dots at random places. Each dot gets a random color
// from `colors` and a random size from minSize to maxSize.
void speckle(ImageRgba& image, Mulberry32& rng, int count, std::span<const Rgba> colors,
             float minSize, float maxSize);

} // namespace haganav::core
