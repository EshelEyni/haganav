#include "core/headless.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

using namespace haganav::core;

TEST_CASE("a short headless run is ok and runs every frame") {
    World world;
    const HeadlessReport report = runHeadless(world, 600);
    CHECK(report.ok);
    CHECK(report.framesRun == 600);
    CHECK(report.violations.empty());
    CHECK(world.tick() == 600);
}

TEST_CASE("headless runs are deterministic") {
    World a;
    World b;
    const HeadlessReport ra = runHeadless(a, 1200);
    const HeadlessReport rb = runHeadless(b, 1200);
    // Exact float equality on purpose: the same inputs must give the same bits.
    REQUIRE(ra.finalCratePosition);
    REQUIRE(rb.finalCratePosition);
    CHECK(ra.finalCratePosition->x == rb.finalCratePosition->x);
    CHECK(ra.finalCratePosition->y == rb.finalCratePosition->y);
    CHECK(ra.finalCameraFocus.x == rb.finalCameraFocus.x);
    CHECK(ra.finalCameraFocus.y == rb.finalCameraFocus.y);
    CHECK(toJson(ra) == toJson(rb));
}

TEST_CASE("the JSON summary has the key fields") {
    World world;
    const std::string json = toJson(runHeadless(world, 10));
    CHECK(json.find("\"ok\":true") != std::string::npos);
    CHECK(json.find("\"frames_run\":10") != std::string::npos);
    CHECK(json.front() == '{');
    CHECK(json.back() == '}');
}

TEST_CASE("scripted input walks, runs, and sometimes zooms") {
    CHECK(scriptedInput(0).move.x == doctest::Approx(1.0F));
    CHECK(scriptedInput(0).zoom != 0.0F);
    CHECK(scriptedInput(1).zoom == 0.0F);
    // The first lap of the square (8 s) walks. The second one runs.
    CHECK_FALSE(scriptedInput(0).run);
    CHECK(scriptedInput(std::uint64_t{8} * 60).run);
}

TEST_CASE("non-finite positions become null, so the JSON stays valid") {
    HeadlessReport report;
    report.finalCratePosition = Vec2{std::numeric_limits<float>::quiet_NaN(), 1.0F};
    const std::string json = toJson(report);
    CHECK(json.find("\"crate\":[null,1.000]") != std::string::npos);
    CHECK(json.find("nan") == std::string::npos);
}

TEST_CASE("headless mode stops at the first broken invariant") {
    World world;
    constexpr std::uint64_t kBreakFrame = 42;
    int calls = 0;
    // This check breaks on purpose at one known frame.
    const ExtraCheck breakAtFrame = [&calls](const World& /*world*/, std::uint64_t frame) {
        ++calls;
        std::vector<std::string> broken;
        if (frame == kBreakFrame) {
            broken.emplace_back("test rule broken");
        }
        return broken;
    };

    const HeadlessReport report = runHeadless(world, 600, breakAtFrame);

    CHECK_FALSE(report.ok);
    CHECK(report.framesRequested == 600);
    CHECK(report.framesRun == kBreakFrame + 1); // frames 0..42 ran, then it stopped
    CHECK(world.tick() == kBreakFrame + 1);
    CHECK(calls == static_cast<int>(kBreakFrame) + 1); // no frame ran after the break
    REQUIRE(report.violations.size() == 1);
    CHECK(report.violations.front() == "frame 42: test rule broken");
    CHECK(toJson(report).find(R"("ok":false)") != std::string::npos);
}

TEST_CASE("an extra check that never fails keeps the run ok") {
    World world;
    const HeadlessReport report = runHeadless(
        world, 120, [](const World&, std::uint64_t) { return std::vector<std::string>{}; });
    CHECK(report.ok);
    CHECK(report.framesRun == 120);
}
