#include "core/fixed_timestep.hpp"

#include <doctest/doctest.h>

#include <limits>

using haganav::core::FixedTimestep;
using haganav::core::kSimStepSeconds;

TEST_CASE("one frame of exactly one step runs one step") {
    FixedTimestep ts;
    CHECK(ts.advance(kSimStepSeconds) == 1);
    CHECK(ts.alpha() == doctest::Approx(0.0));
}

TEST_CASE("short frames add up until a full step is ready") {
    FixedTimestep ts;
    CHECK(ts.advance(kSimStepSeconds * 0.5) == 0);
    CHECK(ts.alpha() == doctest::Approx(0.5));
    CHECK(ts.advance(kSimStepSeconds * 0.5) == 1);
}

TEST_CASE("a frame of two and a half steps runs two and keeps the half") {
    FixedTimestep ts;
    CHECK(ts.advance(kSimStepSeconds * 2.5) == 2);
    CHECK(ts.alpha() == doctest::Approx(0.5));
}

TEST_CASE("a very long frame is capped and the extra time is dropped") {
    FixedTimestep ts(kSimStepSeconds, 8);
    CHECK(ts.advance(10.0) == 8);
    // The extra whole steps are gone, so the next tiny frame runs nothing.
    CHECK(ts.advance(0.0) == 0);
    CHECK(ts.alpha() < 1.0);
}

TEST_CASE("alpha always stays in [0, 1)") {
    FixedTimestep ts;
    for (int i = 0; i < 1000; ++i) {
        (void)ts.advance(0.0071 * (i % 7));
        CHECK(ts.alpha() >= 0.0);
        CHECK(ts.alpha() < 1.0);
    }
}

TEST_CASE("negative and non-finite frame times count as zero") {
    FixedTimestep ts;
    CHECK(ts.advance(-1.0) == 0);
    CHECK(ts.advance(std::numeric_limits<double>::quiet_NaN()) == 0);
    CHECK(ts.advance(std::numeric_limits<double>::infinity()) == 0);
    CHECK(ts.alpha() == doctest::Approx(0.0));
}

TEST_CASE("sixty frames at 60 fps run sixty steps") {
    FixedTimestep ts;
    int total = 0;
    for (int i = 0; i < 60; ++i) {
        total += ts.advance(1.0 / 60.0);
    }
    CHECK(total == 60);
}
