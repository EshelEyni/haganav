#include "core/art/image.hpp"
#include "core/art/mulberry32.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <set>
#include <vector>

using namespace haganav::core;

namespace {

constexpr Rgba kBlack{0, 0, 0, 255};
constexpr Rgba kWhite{255, 255, 255, 255};

bool isBlack(Rgba c) {
    return c.r == 0 && c.g == 0 && c.b == 0;
}

int countNonBlack(const ImageRgba& image) {
    int count = 0;
    for (const Rgba& p : image.pixels()) {
        if (!isBlack(p)) {
            ++count;
        }
    }
    return count;
}

} // namespace

TEST_CASE("mulberry32 gives the same numbers as the mockup's JavaScript") {
    // Reference values from the rnd() function in docs/mockup/mock.html,
    // run in Node.js (the raw 32-bit number before dividing by 2^32).
    Mulberry32 mockup{20261203U};
    CHECK(mockup.nextU32() == 884858765U);
    CHECK(mockup.nextU32() == 4015385431U);
    CHECK(mockup.nextU32() == 1802700674U);
    CHECK(mockup.nextU32() == 220806481U);

    Mulberry32 zero{0U};
    CHECK(zero.nextU32() == 1144304738U);
    CHECK(zero.nextU32() == 1416247U);
    CHECK(zero.nextU32() == 958946056U);
}

TEST_CASE("mulberry32 numbers stay in their ranges") {
    Mulberry32 rng{42U};
    std::set<std::size_t> seen;
    for (int i = 0; i < 10000; ++i) {
        const float f = rng.nextFloat();
        CHECK(f >= 0.0F);
        CHECK(f < 1.0F);
        const float r = rng.range(2.0F, 5.0F);
        CHECK(r >= 2.0F);
        CHECK(r <= 5.0F); // rounding may very rarely give exactly 5 (see range())
        const std::size_t index = rng.below(7);
        CHECK(index < 7);
        seen.insert(index);
    }
    CHECK(seen.size() == 7); // every index shows up
}

TEST_CASE("an image starts filled with one color") {
    const ImageRgba image(4, 3, kWhite);
    CHECK(image.width() == 4);
    CHECK(image.height() == 3);
    REQUIRE(image.pixels().size() == 12);
    for (const Rgba& p : image.pixels()) {
        CHECK(p == kWhite);
    }

    const ImageRgba tiny(0, -5, kWhite); // sizes below 1 become 1
    CHECK(tiny.width() == 1);
    CHECK(tiny.height() == 1);
    CHECK(tiny.pixels().size() == 1);
}

TEST_CASE("pixel coordinates wrap around the edges") {
    ImageRgba image(4, 3, kBlack);
    image.blend(3, 2, kWhite);
    CHECK(image.at(3, 2) == kWhite);
    CHECK(image.at(-1, -1) == kWhite);
    CHECK(image.at(7, 5) == kWhite);
    CHECK(image.at(-5, 2) == kWhite);
    CHECK(countNonBlack(image) == 1);
}

TEST_CASE("blend mixes by the color's alpha and by coverage") {
    ImageRgba image(4, 1, kBlack);
    image.blend(0, 0, kWhite);
    image.blend(1, 0, Rgba{255, 255, 255, 128});
    image.blend(2, 0, kWhite, 0.5F);
    image.blend(3, 0, kWhite, 0.0F);
    CHECK(image.at(0, 0) == kWhite);
    CHECK(image.at(1, 0).r == 128);
    CHECK(image.at(2, 0).r == 128);
    CHECK(image.at(3, 0) == kBlack);
    for (const Rgba& p : image.pixels()) {
        CHECK(p.a == 255); // the image stays opaque
    }
}

TEST_CASE("fillRect paints whole pixels fully and part pixels partly") {
    ImageRgba image(8, 8, kBlack);
    fillRect(image, {2.0F, 2.0F}, {3.0F, 2.0F}, kWhite);
    CHECK(countNonBlack(image) == 6);
    CHECK(image.at(2, 2) == kWhite);
    CHECK(image.at(4, 3) == kWhite);
    CHECK(isBlack(image.at(5, 2)));
    CHECK(isBlack(image.at(2, 4)));

    ImageRgba half(8, 8, kBlack);
    fillRect(half, {0.5F, 0.0F}, {1.0F, 1.0F}, kWhite); // covers half of pixels 0 and 1
    CHECK(half.at(0, 0).r == 128);
    CHECK(half.at(1, 0).r == 128);
    CHECK(countNonBlack(half) == 2);
}

TEST_CASE("fillRect wraps across the right and bottom edges") {
    ImageRgba image(8, 8, kBlack);
    fillRect(image, {6.0F, 6.0F}, {4.0F, 4.0F}, kWhite); // runs 2 pixels past both edges
    CHECK(countNonBlack(image) == 16);
    for (const int x : {6, 7, 0, 1}) {
        for (const int y : {6, 7, 0, 1}) {
            CHECK(image.at(x, y) == kWhite);
        }
    }
    CHECK(isBlack(image.at(2, 2)));
    CHECK(isBlack(image.at(5, 5)));
}

TEST_CASE("a shape larger than the image paints each pixel only once") {
    ImageRgba image(4, 4, kBlack);
    fillRect(image, {-3.0F, -3.0F}, {10.0F, 10.0F}, Rgba{255, 255, 255, 128});
    for (const Rgba& p : image.pixels()) {
        CHECK(p.r == 128); // twice would give 192
    }
}

namespace {

// Paints a rectangle, a turned ellipse and a bent line. Each one runs over
// an edge of the image. `shift` moves all three.
//
// Every position is a whole number of quarter pixels. A float holds such a
// number exactly, also after adding the image size. So the float math gives
// the very same coverage at every shift, and the test can ask for equal
// pixels, not just close ones.
ImageRgba paintShapes(PixelVec shift) {
    ImageRgba image(24, 16, kBlack);      // not square, so mixing up W and H fails
    const Rgba paint{200, 150, 100, 160}; // see-through: paint twice and it shows
    const auto at = [shift](float x, float y) { return PixelVec{x + shift.x, y + shift.y}; };
    fillRect(image, at(21.25F, 13.5F), {5.5F, 4.75F}, paint);
    fillEllipse(image, at(1.5F, 14.75F), {4.25F, 2.5F}, 0.5F, paint);
    const std::array points{at(18.5F, 2.25F), at(26.75F, 5.5F), at(22.0F, 17.25F)};
    strokePolyline(image, points, 1.5F, paint);
    return image;
}

} // namespace

TEST_CASE("a shape one image width or height away paints the very same pixels") {
    // This is the seam test. A shape that runs off the right edge must come
    // back on the left exactly as if the image repeated. Then a texture
    // tiles with no seam, because every texture is painted only with these
    // painters (and its paver and tile grids fit the size exactly, see the
    // static_asserts in surface_textures.cpp).
    const ImageRgba base = paintShapes({0.0F, 0.0F});
    const std::array shifts{PixelVec{24.0F, 0.0F}, PixelVec{0.0F, 16.0F}, PixelVec{-24.0F, -16.0F}};
    for (const PixelVec shift : shifts) {
        INFO("shift: " << shift.x << ", " << shift.y);
        CHECK(std::ranges::equal(paintShapes(shift).pixels(), base.pixels()));
    }
    // A painter that cut shapes at the edge, instead of wrapping them, would
    // paint nothing at all at the shifted places. So the checks above fail.
    CHECK(countNonBlack(base) > 50);
}

TEST_CASE("fillEllipse fills its inside and wraps at the corners") {
    ImageRgba image(16, 16, kBlack);
    fillEllipse(image, {8.0F, 8.0F}, {3.0F, 2.0F}, 0.0F, kWhite);
    CHECK(image.at(8, 8) == kWhite);
    CHECK(image.at(6, 7) == kWhite);
    CHECK(isBlack(image.at(8, 11))); // 2 pixels is the vertical half-axis
    CHECK(isBlack(image.at(11, 8))); // 3 pixels is the horizontal half-axis

    // The same ellipse turned a quarter circle is tall instead of wide.
    ImageRgba turned(16, 16, kBlack);
    fillEllipse(turned, {8.0F, 8.0F}, {3.0F, 2.0F}, 1.5707964F, kWhite);
    CHECK(turned.at(8, 9) == kWhite);
    CHECK(!isBlack(turned.at(8, 10)));
    CHECK(isBlack(turned.at(10, 8)));

    ImageRgba corner(16, 16, kBlack);
    fillEllipse(corner, {0.0F, 0.0F}, {3.0F, 3.0F}, 0.0F, kWhite);
    CHECK(!isBlack(corner.at(0, 0)));
    CHECK(!isBlack(corner.at(15, 15)));
    CHECK(!isBlack(corner.at(15, 0)));
    CHECK(!isBlack(corner.at(0, 15)));
    CHECK(isBlack(corner.at(8, 8)));
}

TEST_CASE("strokePolyline draws through its points and wraps") {
    ImageRgba image(16, 16, kBlack);
    const std::array<PixelVec, 3> points{{{12.0F, 4.5F}, {20.5F, 4.5F}, {20.5F, 10.5F}}};
    strokePolyline(image, points, 1.0F, kWhite);
    CHECK(image.at(13, 4) == kWhite);
    CHECK(image.at(15, 4) == kWhite);
    CHECK(image.at(2, 4) == kWhite); // x = 18 wraps to 2
    CHECK(image.at(4, 8) == kWhite); // the second segment, at x = 20 wrapped
    CHECK(isBlack(image.at(8, 4)));
    CHECK(isBlack(image.at(13, 7)));
}

TEST_CASE("speckle only mixes the base with its colors, and repeats with its seed") {
    const std::array colors{kWhite};
    ImageRgba first(32, 32, kBlack);
    Mulberry32 rngA{9U};
    speckle(first, rngA, 200, colors, 1.0F, 2.0F);

    const int lit = countNonBlack(first);
    CHECK(lit > 100);
    CHECK(lit < 32 * 32);
    for (const Rgba& p : first.pixels()) {
        // Every pixel lies between black and white: some shade of gray.
        CHECK(p.r == p.g);
        CHECK(p.g == p.b);
    }

    ImageRgba second(32, 32, kBlack);
    Mulberry32 rngB{9U};
    speckle(second, rngB, 200, colors, 1.0F, 2.0F);
    CHECK(std::ranges::equal(first.pixels(), second.pixels()));
}

TEST_CASE("halfSize averages each 2 x 2 block, alpha too, and rounds") {
    ImageRgba image(4, 2, Rgba{0, 0, 0, 0});
    // The left block: two white pixels and two clear black ones.
    image.set(0, 0, kWhite);
    image.set(1, 1, kWhite);
    // The right block: one pixel of 3, the rest 0. 3 / 4 rounds to 1.
    image.set(3, 0, Rgba{3, 3, 3, 3});
    const ImageRgba half = halfSize(image);
    REQUIRE(half.width() == 2);
    REQUIRE(half.height() == 1);
    CHECK(half.at(0, 0) == Rgba{128, 128, 128, 128}); // (255 + 255 + 2) / 4
    CHECK(half.at(1, 0) == Rgba{1, 1, 1, 1});
}

TEST_CASE("halfSize keeps a side of 1 pixel and drops an odd last row") {
    ImageRgba line(4, 1, kBlack);
    line.set(0, 0, kWhite);
    const ImageRgba half = halfSize(line);
    CHECK(half.width() == 2);
    CHECK(half.height() == 1);
    CHECK(half.at(0, 0).r == 128); // white and black, each read twice
    const ImageRgba odd = halfSize(ImageRgba(3, 5, kWhite));
    CHECK(odd.width() == 1);
    CHECK(odd.height() == 2);
    CHECK(halfSize(ImageRgba(1, 1, kWhite)).at(0, 0) == kWhite);
}

TEST_CASE("mipChain starts with the image and halves it at each level") {
    ImageRgba image(8, 4, kBlack);
    image.set(5, 2, kWhite);
    const std::vector<ImageRgba> chain = mipChain(image, 3);
    REQUIRE(chain.size() == 3);
    CHECK(std::ranges::equal(chain[0].pixels(), image.pixels()));
    CHECK(chain[1].width() == 4);
    CHECK(chain[1].height() == 2);
    CHECK(chain[2].width() == 2);
    CHECK(chain[2].height() == 1);
    // The white pixel stays in its own corner of each smaller copy.
    CHECK(chain[1].at(2, 1).r > 0);
    CHECK(chain[2].at(0, 0).r == 0);
    CHECK(chain[2].at(1, 0).r > 0);
    CHECK(mipChain(image, 0).size() == 1); // always at least the image itself
}
