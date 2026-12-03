#include "core/headless.hpp"

#include <doctest/doctest.h>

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
