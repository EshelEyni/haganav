#include "core/drawn_height.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <limits>

using namespace haganav::core;

TEST_CASE("drawn height: low buildings keep their real height") {
    // A plain loop, because doctest here has no GENERATE.
    for (int tenths = 0; tenths <= 120; ++tenths) {
        const float height = static_cast<float>(tenths) / 10.0F;
        CAPTURE(height);
        CHECK(drawnHeight(height) == height);
    }
    CHECK(drawnHeight(kFullHeightLimit) == kFullHeightLimit);
}

TEST_CASE("drawn height: tall buildings are squeezed and stay under the cap") {
    for (int meters = 13; meters <= 2000; ++meters) {
        const float height = static_cast<float>(meters);
        CAPTURE(height);
        CHECK(drawnHeight(height) < height);
        CHECK(drawnHeight(height) > kFullHeightLimit);
        CHECK(drawnHeight(height) <= kMaxDrawnHeight);
    }
    CHECK(drawnHeight(std::numeric_limits<float>::max()) <= kMaxDrawnHeight);
    CHECK(drawnHeight(std::numeric_limits<float>::infinity()) <= kMaxDrawnHeight);

    // The heights in the Rosh HaAyin map, and what gets drawn for them.
    CHECK(drawnHeight(15.0F) == doctest::Approx(14.8F).epsilon(0.01));
    CHECK(drawnHeight(30.0F) == doctest::Approx(23.4F).epsilon(0.01));
    CHECK(drawnHeight(48.0F) == doctest::Approx(27.6F).epsilon(0.01));
    CHECK(drawnHeight(66.0F) == doctest::Approx(29.1F).epsilon(0.01));

    // Just above the limit the curve has no kink: it still grows almost
    // meter for meter.
    CHECK(drawnHeight(kFullHeightLimit + 0.5F) ==
          doctest::Approx(kFullHeightLimit + 0.5F).epsilon(0.001));
}

TEST_CASE("drawn height keeps the order of heights") {
    // Every step up in real height is a step up in drawn height, across all
    // heights a real building can have.
    float previous = drawnHeight(0.0F);
    for (int tenths = 1; tenths <= 1500; ++tenths) {
        const float height = static_cast<float>(tenths) / 10.0F;
        CAPTURE(height);
        const float drawn = drawnHeight(height);
        CHECK(drawn > previous);
        previous = drawn;
    }
    // Far above any real building, float runs out of digits. The order can
    // then tie, but it never flips.
    for (int meters = 150; meters <= 10000; ++meters) {
        const float drawn = drawnHeight(static_cast<float>(meters));
        CHECK(drawn >= previous);
        previous = drawn;
    }
    // The towers stay clearly taller than the 30 m blocks near them.
    CHECK(drawnHeight(66.0F) - drawnHeight(30.0F) > 5.0F);
}

TEST_CASE("drawn height of NaN is NaN") {
    // The map loader rejects NaN heights, so this never happens in the game.
    // The test pins the promise in the header: NaN in gives NaN out, never
    // a believable height that would hide the bad input.
    CHECK(std::isnan(drawnHeight(std::numeric_limits<float>::quiet_NaN())));
}
