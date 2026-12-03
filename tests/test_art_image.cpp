#include "core/art/image.hpp"
#include "core/art/mulberry32.hpp"

#include <doctest/doctest.h>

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
        CHECK(r < 5.0F);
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
    const std::array<Vec2, 3> points{{{12.0F, 4.5F}, {20.5F, 4.5F}, {20.5F, 10.5F}}};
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
    const std::vector<Rgba> a(first.pixels().begin(), first.pixels().end());
    const std::vector<Rgba> b(second.pixels().begin(), second.pixels().end());
    CHECK(a == b);
}
