#include "core/color_grade.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

using namespace haganav::core::grade;

namespace {

void checkColor(Rgb actual, Rgb expected) {
    CHECK(actual.r == doctest::Approx(expected.r));
    CHECK(actual.g == doctest::Approx(expected.g));
    CHECK(actual.b == doctest::Approx(expected.b));
}

constexpr ScreenSize kScreen{1280, 800};

// One of the four pixels that meet at the center of kScreen. Its own center
// is half a pixel right of and half a pixel above the true center, so the
// vignette there is zero.
constexpr Pixel kCenter{640, 400};

} // namespace

TEST_CASE("the grade constants match the art doc") {
    // #e2dbcf
    checkColor(kTint, Rgb{226.0F / 255.0F, 219.0F / 255.0F, 207.0F / 255.0F});
    checkColor(kVignetteColor, Rgb{15.0F / 255.0F, 12.0F / 255.0F, 10.0F / 255.0F});
    CHECK(kDesaturateAmount == doctest::Approx(0.25F));
    CHECK(kGrainStrength == doctest::Approx(0.35F));
    CHECK(kGrainMid * 255.0F == doctest::Approx(128.0F));
    CHECK(kGrainSpread * 255.0F == doctest::Approx(35.0F));
    CHECK(kVignetteStart == doctest::Approx(0.40F));
    CHECK(kVignetteEnd == doctest::Approx(0.95F));
    CHECK(kVignetteAlpha == doctest::Approx(0.4F));
}

TEST_CASE("desaturate moves a color part of the way toward its gray") {
    // A gray is its own gray, so it does not change.
    checkColor(desaturate(Rgb{0.4F, 0.4F, 0.4F}, 0.25F), Rgb{0.4F, 0.4F, 0.4F});
    // Pure red looks as bright as a gray of 0.30.
    CHECK(luminance(Rgb{1.0F, 0.0F, 0.0F}) == doctest::Approx(0.30F));
    // 25% of the way from (1, 0, 0) to (0.3, 0.3, 0.3).
    checkColor(desaturate(Rgb{1.0F, 0.0F, 0.0F}, 0.25F), Rgb{0.825F, 0.075F, 0.075F});
    // Amount 0 changes nothing, amount 1 gives the gray.
    checkColor(desaturate(Rgb{0.2F, 0.6F, 0.9F}, 0.0F), Rgb{0.2F, 0.6F, 0.9F});
    const float gray = luminance(Rgb{0.2F, 0.6F, 0.9F});
    checkColor(desaturate(Rgb{0.2F, 0.6F, 0.9F}, 1.0F), Rgb{gray, gray, gray});
}

TEST_CASE("multiply by the tint keeps black and turns white into the tint") {
    checkColor(multiply(Rgb{1.0F, 1.0F, 1.0F}, kTint), kTint);
    checkColor(multiply(Rgb{0.0F, 0.0F, 0.0F}, kTint), Rgb{0.0F, 0.0F, 0.0F});
    checkColor(multiply(Rgb{0.5F, 0.5F, 0.5F}, Rgb{0.5F, 1.0F, 0.0F}), Rgb{0.25F, 0.5F, 0.0F});
}

TEST_CASE("overlay with mid gray changes nothing") {
    for (int i = 0; i <= 10; ++i) {
        const float base = static_cast<float>(i) / 10.0F;
        CHECK(overlay(base, 0.5F) == doctest::Approx(base));
    }
}

TEST_CASE("overlay brightens with a light layer and darkens with a dark one") {
    CHECK(overlay(0.25F, 0.7F) > 0.25F);
    CHECK(overlay(0.75F, 0.7F) > 0.75F);
    CHECK(overlay(0.25F, 0.3F) < 0.25F);
    CHECK(overlay(0.75F, 0.3F) < 0.75F);
    // Black stays black and white stays white.
    CHECK(overlay(0.0F, 0.7F) == doctest::Approx(0.0F));
    CHECK(overlay(1.0F, 0.3F) == doctest::Approx(1.0F));
    // Both halves of the formula meet at base = 0.5, with no jump.
    CHECK(overlay(0.5F, 0.6F) == doctest::Approx(overlay(0.5001F, 0.6F)).epsilon(0.001));
}

TEST_CASE("grain is blended in at the given strength") {
    const Rgb c{0.2F, 0.5F, 0.8F};
    checkColor(addGrain(c, 0.6F, 0.0F), c);
    checkColor(addGrain(c, 0.5F, 0.35F), c); // mid gray is neutral
    const Rgb full{overlay(0.2F, 0.6F), overlay(0.5F, 0.6F), overlay(0.8F, 0.6F)};
    checkColor(addGrain(c, 0.6F, 1.0F), full);
    checkColor(addGrain(c, 0.6F, 0.35F), mix(c, full, 0.35F));
}

TEST_CASE("the grain hash is fixed and mixes its input well") {
    // Known values pin the function down. The shader must give the same.
    CHECK(hash32(0U) == 0U);
    CHECK(hash32(1U) == 0x688990C0U);
    CHECK(hash32(2U) == 0xD1132181U);
    CHECK(hash32(12345U) == 0x912EFCF7U);
    // Flipping one input bit should flip about half of the 32 output bits.
    int flipped = 0;
    constexpr std::uint32_t kSamples = 1000;
    for (std::uint32_t i = 0; i < kSamples; ++i) {
        std::uint32_t diff = hash32(i) ^ hash32(i ^ 1U);
        while (diff != 0U) {
            flipped += static_cast<int>(diff & 1U);
            diff >>= 1U;
        }
    }
    const double average = static_cast<double>(flipped) / kSamples;
    CHECK(average == doctest::Approx(16.0).epsilon(0.1));
}

TEST_CASE("the grain stays within 128 +/- 35 and is spread evenly") {
    // Four equal bins over the range. An even spread puts a quarter in each.
    std::array<int, 4> bins{};
    double sum = 0.0;
    constexpr std::uint32_t kSide = 256;
    for (std::uint32_t y = 0; y < kSide; ++y) {
        for (std::uint32_t x = 0; x < kSide; ++x) {
            const float g = grainValue(x, y, 7U) * 255.0F;
            // A tiny margin: float rounding can land a hair outside.
            REQUIRE(g >= 92.999F);
            REQUIRE(g <= 163.001F);
            sum += g;
            const int bin = std::clamp(static_cast<int>((g - 93.0F) / 17.5F), 0, 3);
            ++bins.at(static_cast<std::size_t>(bin));
        }
    }
    constexpr int kTotal = static_cast<int>(kSide * kSide);
    CHECK(sum / kTotal == doctest::Approx(128.0).epsilon(0.01));
    for (const int count : bins) {
        CHECK(count == doctest::Approx(kTotal / 4.0).epsilon(0.05));
    }
}

TEST_CASE("the grain is the same for the same frame and new for the next frame") {
    int changed = 0;
    constexpr std::uint32_t kSide = 64;
    for (std::uint32_t y = 0; y < kSide; ++y) {
        for (std::uint32_t x = 0; x < kSide; ++x) {
            CHECK(grainValue(x, y, 30U) == grainValue(x, y, 30U));
            if (grainValue(x, y, 30U) != grainValue(x, y, 31U)) {
                ++changed;
            }
        }
    }
    // Almost every pixel changes between frames. A few may match by chance.
    CHECK(changed > static_cast<int>(kSide * kSide * 99 / 100));
}

TEST_CASE("neighboring pixels get unrelated grain") {
    // If grain leaked from pixel to pixel, neighbors would be close in value.
    // Unrelated values differ by a third of the range on average.
    double totalStep = 0.0;
    constexpr std::uint32_t kCount = 4096;
    for (std::uint32_t x = 0; x < kCount; ++x) {
        const float a = grainValue(x, 10U, 3U);
        const float b = grainValue(x + 1U, 10U, 3U);
        totalStep += (a > b ? a - b : b - a) / (2.0F * kGrainSpread);
    }
    CHECK(totalStep / kCount == doctest::Approx(1.0 / 3.0).epsilon(0.05));
}

TEST_CASE("distance from the center is measured in screen heights") {
    // kCenter is half a pixel off on each axis: sqrt(0.5^2 + 0.5^2) = 0.707
    // pixels out. Approx allows a difference of epsilon * (scale + value).
    // The default scale is 1, which suits values near 1. This value is tiny,
    // so scale(0.0) makes the allowed difference a tiny part of the value.
    const float centerOffset = std::sqrt((0.5F * 0.5F) + (0.5F * 0.5F)) / 800.0F;
    CHECK(distanceFromCenter(kCenter, kScreen) == doctest::Approx(centerOffset).scale(0.0));
    // Half a screen height straight up from the center.
    CHECK(distanceFromCenter(Pixel{640, 800}, kScreen) ==
          doctest::Approx(400.5F / 800.0F).epsilon(0.0001));
    // The bottom-left corner pixel is about 0.94 screen heights out.
    const float corner = std::sqrt((639.5F * 639.5F) + (399.5F * 399.5F)) / 800.0F;
    CHECK(distanceFromCenter(Pixel{0, 0}, kScreen) == doctest::Approx(corner));
}

TEST_CASE("the vignette is clear near the center and full at the far edge") {
    CHECK(vignetteAlpha(0.0F) == doctest::Approx(0.0F));
    CHECK(vignetteAlpha(0.40F) == doctest::Approx(0.0F));
    CHECK(vignetteAlpha(0.675F) == doctest::Approx(0.2F)); // halfway
    CHECK(vignetteAlpha(0.95F) == doctest::Approx(0.4F));
    CHECK(vignetteAlpha(1.5F) == doctest::Approx(0.4F)); // stays there
}

TEST_CASE("grading a pixel runs the four steps in the art doc's order") {
    const Rgb color{0.6F, 0.4F, 0.3F};
    constexpr std::uint32_t kFrame = 12;

    // At the center there is no vignette, so three steps remain.
    Rgb expected = multiply(desaturate(color, kDesaturateAmount), kTint);
    expected = addGrain(expected, grainValue(kCenter.x, kCenter.y, kFrame), kGrainStrength);
    checkColor(gradePixel(color, kCenter, kScreen, kFrame), expected);

    // In the corner the vignette color is mixed in as well.
    const Pixel corner{0, 0};
    Rgb cornerExpected = multiply(desaturate(color, kDesaturateAmount), kTint);
    cornerExpected =
        addGrain(cornerExpected, grainValue(corner.x, corner.y, kFrame), kGrainStrength);
    cornerExpected =
        mix(cornerExpected, kVignetteColor, vignetteAlpha(distanceFromCenter(corner, kScreen)));
    checkColor(gradePixel(color, corner, kScreen, kFrame), cornerExpected);
}

TEST_CASE("the grade darkens and warms a white image") {
    // With mid-gray grain, white at the center ends up close to the tint.
    const Rgb white{1.0F, 1.0F, 1.0F};
    const Rgb graded =
        addGrain(multiply(desaturate(white, kDesaturateAmount), kTint), kGrainMid, kGrainStrength);
    CHECK(graded.r < 1.0F);
    CHECK(graded.r > graded.g); // warm: more red than green
    CHECK(graded.g > graded.b); // and more green than blue
}
