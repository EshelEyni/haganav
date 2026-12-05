#include "core/player.hpp"
#include "core/walk_cycle.hpp"

#include <doctest/doctest.h>

#include <limits>

using namespace haganav::core;

namespace {

constexpr float kDt = 1.0F / 60.0F;

} // namespace

TEST_CASE("the stride grows from standing to walking to running") {
    CHECK(strideAt(0.0F) == 0.0F);
    CHECK(strideAt(kWalkSpeed / 2.0F) == doctest::Approx(0.5F));
    CHECK(strideAt(kWalkSpeed) == doctest::Approx(1.0F));
    CHECK(strideAt(kRunSpeed) == doctest::Approx(kRunStride));
    CHECK(strideAt(kRunSpeed * 2.0F) == doctest::Approx(kRunStride)); // capped
    CHECK(strideAt(-1.0F) == 0.0F);
    CHECK(strideAt(std::numeric_limits<float>::quiet_NaN()) == 0.0F);
}

TEST_CASE("running takes longer steps than walking") {
    CHECK(cycleMeters(0.5F) == doctest::Approx(kWalkCycleMeters));
    CHECK(cycleMeters(kWalkSpeed) == doctest::Approx(kWalkCycleMeters));
    CHECK(cycleMeters(kRunSpeed) == doctest::Approx(kRunCycleMeters));
    CHECK(kRunCycleMeters > kWalkCycleMeters);
}

TEST_CASE("the phase grows with the distance walked, not with time") {
    // 100 steps of an 80th of a cycle each: one and a quarter cycles. Below
    // walk speed, a cycle is kWalkCycleMeters long.
    WalkState walk;
    const float perStep = kWalkCycleMeters / 80.0F;
    REQUIRE(perStep / kDt < kWalkSpeed);
    for (int i = 0; i < 100; ++i) {
        walk = advanceWalk(walk, perStep, kDt);
    }
    CHECK(walk.phase == doctest::Approx(0.25F).epsilon(1e-3));
    CHECK(walk.stride == doctest::Approx(strideAt(perStep / kDt)));

    // The same distance in half the time is a run: the phase grows less,
    // because a running step is longer. Run speed is twice walk speed.
    const float distance = kWalkSpeed * kDt * 2.0F;
    const WalkState slow = advanceWalk({}, distance, kDt * 2.0F);
    const WalkState fast = advanceWalk({}, distance, kDt);
    CHECK(fast.phase < slow.phase);
    CHECK(fast.stride > slow.stride);
}

TEST_CASE("the phase wraps and stays in 0 to 1") {
    WalkState walk;
    for (int i = 0; i < 10000; ++i) {
        walk = advanceWalk(walk, kRunSpeed * kDt, kDt);
        REQUIRE(walk.phase >= 0.0F);
        REQUIRE(walk.phase < 1.0F);
    }
}

TEST_CASE("standing still keeps the phase and drops the swing") {
    const WalkState moving{0.3F, 1.0F};
    const WalkState still = advanceWalk(moving, 0.0F, kDt);
    CHECK(still.phase == moving.phase);
    CHECK(still.stride == 0.0F);
    // Bad input counts as standing.
    CHECK(advanceWalk(moving, std::numeric_limits<float>::quiet_NaN(), kDt).stride == 0.0F);
    CHECK(advanceWalk(moving, -1.0F, kDt).phase == moving.phase);
    CHECK(advanceWalk(moving, 0.1F, 0.0F).stride == 0.0F);
}

TEST_CASE("lerpWalk goes forward through the wrap") {
    const WalkState mid = lerpWalk({0.2F, 0.0F}, {0.4F, 1.0F}, 0.5F);
    CHECK(mid.phase == doctest::Approx(0.3F));
    CHECK(mid.stride == doctest::Approx(0.5F));
    // 0.9 to 0.1 crossed 1: halfway is 0 (or 1), not 0.5.
    const WalkState wrapped = lerpWalk({0.9F, 1.0F}, {0.1F, 1.0F}, 0.5F);
    CHECK(wrapped.phase == doctest::Approx(0.0F).epsilon(1e-5));
    const WalkState late = lerpWalk({0.9F, 1.0F}, {0.1F, 1.0F}, 0.75F);
    CHECK(late.phase == doctest::Approx(0.05F));
    CHECK(lerpWalk({0.9F, 1.0F}, {0.1F, 1.0F}, 0.0F).phase == doctest::Approx(0.9F));
}
