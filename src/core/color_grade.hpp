#pragma once

#include <cstdint>

// The color grade from docs/art-direction.md, written as plain math.
//
// The GPU runs the same steps in assets/shaders/color_grade.fs, once per
// screen pixel. The functions here are the reference version: the tests
// check them, and the shader copies them step by step. If you change one,
// change the other the same way.
//
// Colors are red, green and blue from 0 to 1. They are the screen's own
// values: the 0-255 numbers from the art doc, divided by 255. The browser
// mockup blends colors on those same values, so the results match it.
namespace haganav::core::grade {

struct Rgb {
    float r = 0.0F;
    float g = 0.0F;
    float b = 0.0F;
};

// Builds a color from 0-255 channel values, like the art doc writes them.
[[nodiscard]] constexpr Rgb fromBytes(int r, int g, int b) {
    constexpr float kMax = 255.0F;
    return {static_cast<float>(r) / kMax, static_cast<float>(g) / kMax,
            static_cast<float>(b) / kMax};
}

// Step 1: move each pixel 25% of the way toward its own gray.
inline constexpr float kDesaturateAmount = 0.25F;

// Step 2: multiply by a warm, hazy tint, #e2dbcf.
inline constexpr Rgb kTint = fromBytes(0xE2, 0xDB, 0xCF);

// Step 3: film grain. Each pixel gets a gray of 128 plus or minus 35
// (out of 255), blended in as "overlay" at 35% strength.
inline constexpr float kGrainMid = 128.0F / 255.0F;
inline constexpr float kGrainSpread = 35.0F / 255.0F;
inline constexpr float kGrainStrength = 0.35F;

// Step 4: vignette, a dark fade toward the window edges. Distances are in
// window heights from the window center. Inside kVignetteStart the image
// is clear. At kVignetteEnd and beyond, the vignette color covers it at
// kVignetteAlpha.
inline constexpr float kVignetteStart = 0.40F;
inline constexpr float kVignetteEnd = 0.95F;
inline constexpr Rgb kVignetteColor = fromBytes(15, 12, 10);
inline constexpr float kVignetteAlpha = 0.4F;

// Straight-line mix: t = 0 gives a, t = 1 gives b.
[[nodiscard]] Rgb mix(Rgb a, Rgb b, float t);

// How bright a color looks, as one gray value. The weights (0.30, 0.59,
// 0.11) are the ones the web's "saturation" blend mode uses. The mockup
// desaturates with that blend mode, so we use the same weights.
[[nodiscard]] float luminance(Rgb c);

// Moves `c` toward its own gray by `amount` (0 = no change, 1 = all gray).
[[nodiscard]] Rgb desaturate(Rgb c, float amount);

// Multiplies two colors channel by channel. Multiplying by a color a bit
// below white darkens the image a little and tints it.
[[nodiscard]] Rgb multiply(Rgb a, Rgb b);

// The "overlay" blend mode for one channel. `base` is the image and
// `blend` is the layer on top. A blend of exactly 0.5 changes nothing.
// Above 0.5 it brightens, below 0.5 it darkens. Dark and bright parts of
// the image move less than the midtones, so the grain never turns black
// into gray or white into gray.
[[nodiscard]] float overlay(float base, float blend);

// Blends a grain gray over `c` as overlay, at `strength` (0 to 1).
[[nodiscard]] Rgb addGrain(Rgb c, float grain, float strength);

// Scrambles the bits of `x`. Nearby inputs give unrelated outputs.
// It is the "lowbias32" integer hash by Chris Wellons (public domain).
[[nodiscard]] std::uint32_t hash32(std::uint32_t x);

// The film grain gray for one pixel in one rendered frame, from 0 to 1.
// It is spread evenly over 128 +/- 35 (out of 255). The same pixel and frame
// always give the same value. The next frame gives a new pattern.
[[nodiscard]] float grainValue(std::uint32_t x, std::uint32_t y, std::uint32_t frame);

// A pixel on the screen. Counts start at 0 in the bottom-left corner, like
// OpenGL's gl_FragCoord.
struct Pixel {
    std::uint32_t x = 0;
    std::uint32_t y = 0;
};

// The size of the image being graded, in pixels.
struct ScreenSize {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
};

// How far the center of `pixel` is from the screen center, in screen heights.
[[nodiscard]] float distanceFromCenter(Pixel pixel, ScreenSize screen);

// How strongly the vignette color covers a pixel `distance` screen heights
// from the center: 0 up to kVignetteStart, rising in a straight line to
// kVignetteAlpha at kVignetteEnd, then staying there.
[[nodiscard]] float vignetteAlpha(float distance);

// All four steps, in the art doc's order, for one pixel of one frame.
[[nodiscard]] Rgb gradePixel(Rgb color, Pixel pixel, ScreenSize screen, std::uint32_t frame);

} // namespace haganav::core::grade
