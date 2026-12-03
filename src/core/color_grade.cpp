#include "core/color_grade.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core::grade {

Rgb mix(Rgb a, Rgb b, float t) {
    return {a.r + ((b.r - a.r) * t), a.g + ((b.g - a.g) * t), a.b + ((b.b - a.b) * t)};
}

float luminance(Rgb c) {
    return (0.30F * c.r) + (0.59F * c.g) + (0.11F * c.b);
}

Rgb desaturate(Rgb c, float amount) {
    const float gray = luminance(c);
    return mix(c, Rgb{gray, gray, gray}, amount);
}

Rgb multiply(Rgb a, Rgb b) {
    return {a.r * b.r, a.g * b.g, a.b * b.b};
}

float overlay(float base, float blend) {
    // Dark half: multiply. Bright half: "screen", the mirror image of
    // multiply. Both halves give the same value at base = 0.5, so there is
    // no jump between them.
    if (base <= 0.5F) {
        return 2.0F * base * blend;
    }
    return 1.0F - (2.0F * (1.0F - base) * (1.0F - blend));
}

Rgb addGrain(Rgb c, float grain, float strength) {
    const Rgb blended{overlay(c.r, grain), overlay(c.g, grain), overlay(c.b, grain)};
    return mix(c, blended, strength);
}

std::uint32_t hash32(std::uint32_t x) {
    // Unsigned math wraps around at 2^32 instead of overflowing, so these
    // multiplications are well defined. The shader does the same with uint.
    x ^= x >> 16U;
    x *= 0x7FEB352DU;
    x ^= x >> 15U;
    x *= 0x846CA68BU;
    x ^= x >> 16U;
    return x;
}

float grainValue(std::uint32_t x, std::uint32_t y, std::uint32_t frame) {
    // Hash the frame, then the row, then the column. Each step mixes in one
    // more input, so every (x, y, frame) gets its own random-looking number.
    const std::uint32_t h = hash32(x + hash32(y + hash32(frame)));
    // Keep the top 24 bits. A float holds any 24-bit whole number exactly,
    // so `unit` is exact and evenly spread over [0, 1).
    constexpr float kTwoPow24 = 16777216.0F;
    const float unit = static_cast<float>(h >> 8U) / kTwoPow24;
    return kGrainMid + (((2.0F * unit) - 1.0F) * kGrainSpread);
}

float distanceFromCenter(Pixel pixel, ScreenSize screen) {
    // A pixel's center is half a pixel in from its corner. The shader's
    // gl_FragCoord is that same center point.
    const auto height = static_cast<float>(screen.height);
    const float dx =
        (static_cast<float>(pixel.x) + 0.5F) - (static_cast<float>(screen.width) / 2.0F);
    const float dy = (static_cast<float>(pixel.y) + 0.5F) - (height / 2.0F);
    return std::sqrt((dx * dx) + (dy * dy)) / height;
}

float vignetteAlpha(float distance) {
    const float ramp = (distance - kVignetteStart) / (kVignetteEnd - kVignetteStart);
    return kVignetteAlpha * std::clamp(ramp, 0.0F, 1.0F);
}

Rgb gradePixel(Rgb color, Pixel pixel, ScreenSize screen, std::uint32_t frame) {
    Rgb c = desaturate(color, kDesaturateAmount);
    c = multiply(c, kTint);
    c = addGrain(c, grainValue(pixel.x, pixel.y, frame), kGrainStrength);
    c = mix(c, kVignetteColor, vignetteAlpha(distanceFromCenter(pixel, screen)));
    return c;
}

} // namespace haganav::core::grade
