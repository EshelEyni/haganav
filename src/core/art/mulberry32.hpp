#pragma once

#include <cstddef>
#include <cstdint>

namespace haganav::core {

// A tiny pseudo-random number generator called mulberry32.
// The look mockup (docs/mockup/mock.html) uses the same one.
//
// "Pseudo-random" means the numbers only look random. A fixed formula makes
// them from a starting number, the seed. The same seed always gives the same
// numbers. That is what textures need: seed 7 paints the same asphalt every
// time. Never seed it from the clock.
class Mulberry32 {
public:
    explicit constexpr Mulberry32(std::uint32_t seed) : state_(seed) {}

    // The next raw number, from 0 to 2^32 - 1.
    constexpr std::uint32_t nextU32() {
        // Every value here is a std::uint32_t on purpose. Unsigned math wraps
        // around at 2^32, and the formula relies on that. With a signed int,
        // the same overflow would be undefined behavior.
        state_ += 0x6D2B79F5U;
        std::uint32_t t = state_;
        t = (t ^ (t >> 15U)) * (t | 1U);
        t ^= t + ((t ^ (t >> 7U)) * (t | 61U));
        return t ^ (t >> 14U);
    }

    // A number from 0 up to, but not including, 1.
    constexpr float nextFloat() {
        // A float holds 24 bits exactly. Keeping the top 24 bits makes every
        // result exact, so rounding can never turn it into 1.0.
        return static_cast<float>(nextU32() >> 8U) * (1.0F / 16777216.0F);
    }

    // A number from low to high. nextFloat() is always below 1, but the
    // multiply and add here round to the nearest float. So the result can
    // round up to exactly high, about once in 2^24 draws. Every caller uses
    // it for a size, a place, an angle or a shade. Texture places wrap around
    // the image edge, so even x = width is safe. Hitting high is harmless.
    constexpr float range(float low, float high) { return low + ((high - low) * nextFloat()); }

    // A whole number from 0 to count - 1. Count must be at least 1.
    constexpr std::size_t below(std::size_t count) {
        // Multiply, then keep the top 32 bits. This spreads all 2^32 raw
        // numbers evenly over 0 .. count - 1, with no division and no floats.
        return static_cast<std::size_t>((std::uint64_t{nextU32()} * count) >> 32U);
    }

private:
    std::uint32_t state_;
};

} // namespace haganav::core
