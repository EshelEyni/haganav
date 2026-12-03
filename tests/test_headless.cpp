#include "core/headless.hpp"

#include <doctest/doctest.h>

#include <limits>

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
    CHECK(ra.finalCratePosition.x == rb.finalCratePosition.x);
    CHECK(ra.finalCratePosition.y == rb.finalCratePosition.y);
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

TEST_CASE("scripted input pans and sometimes zooms") {
    CHECK(scriptedInput(0).panX == doctest::Approx(1.0F));
    CHECK(scriptedInput(0).zoom != 0.0F);
    CHECK(scriptedInput(1).zoom == 0.0F);
}

TEST_CASE("non-finite positions become null, so the JSON stays valid") {
    HeadlessReport report;
    report.finalCratePosition = {std::numeric_limits<float>::quiet_NaN(), 1.0F};
    const std::string json = toJson(report);
    CHECK(json.find("\"crate\":[null,1.000]") != std::string::npos);
    CHECK(json.find("nan") == std::string::npos);
}
