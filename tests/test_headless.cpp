#include "core/headless.hpp"
#include "core/map/city_map.hpp"
#include "core/player.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

} // namespace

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
    CHECK(ra.finalPlayerPosition.x == rb.finalPlayerPosition.x);
    CHECK(ra.finalPlayerPosition.y == rb.finalPlayerPosition.y);
    CHECK(toJson(ra) == toJson(rb));
}

TEST_CASE("headless city runs are deterministic too") {
    const CityMap map = sampleMap();
    World a(map);
    World b(map);
    const HeadlessReport ra = runHeadless(a, 1200);
    const HeadlessReport rb = runHeadless(b, 1200);
    CHECK(ra.ok);
    CHECK(ra.finalPlayerPosition.x == rb.finalPlayerPosition.x);
    CHECK(ra.finalPlayerPosition.y == rb.finalPlayerPosition.y);
}

TEST_CASE("the JSON summary has the key fields") {
    World world;
    const std::string json = toJson(runHeadless(world, 10));
    CHECK(json.find("\"ok\":true") != std::string::npos);
    CHECK(json.find("\"frames_run\":10") != std::string::npos);
    CHECK(json.find("\"camera\":[") != std::string::npos);
    CHECK(json.find("\"player\":[") != std::string::npos);
    CHECK(json.find("\"crate\":[") != std::string::npos);
    CHECK(json.front() == '{');
    CHECK(json.back() == '}');
}

TEST_CASE("scripted input walks, runs, pushes, and sometimes zooms") {
    CHECK(scriptedInput(0).move.x == doctest::Approx(1.0F));
    CHECK(scriptedInput(0).zoom != 0.0F);
    CHECK(scriptedInput(1).zoom == 0.0F);
    // The first lap of the square (8 s) walks. The second one runs.
    CHECK_FALSE(scriptedInput(0).run);
    CHECK(scriptedInput(std::uint64_t{8} * 60).run);
    // Then it runs north for 3 s, and back south for 3 s.
    const InputState north = scriptedInput(std::uint64_t{16} * 60);
    CHECK(north.move.y == doctest::Approx(1.0F));
    CHECK(north.run);
    const InputState south = scriptedInput(std::uint64_t{19} * 60);
    CHECK(south.move.y == doctest::Approx(-1.0F));
    CHECK(south.run);
    // Then the cycle starts again.
    CHECK(scriptedInput(kScriptCycleFrames).move.x == doctest::Approx(1.0F));
    CHECK_FALSE(scriptedInput(kScriptCycleFrames).run);
    // The next push goes west, then back east.
    CHECK(scriptedInput(kScriptCycleFrames + (16 * 60)).move.x == doctest::Approx(-1.0F));
    CHECK(scriptedInput(kScriptCycleFrames + (19 * 60)).move.x == doctest::Approx(1.0F));
}

TEST_CASE("the scripted run pushes the player into a building, and the invariants hold") {
    // The check records whether the player ever touched a solid. A circle a
    // little bigger than the player catches a player that rests on a wall.
    bool touched = false;
    const ExtraCheck watch = [&touched](const World& world, std::uint64_t /*frame*/) {
        touched = touched || world.touchesSolid(world.playerPosition(), kPlayerRadius + 0.02F);
        return std::vector<std::string>{};
    };
    SUBCASE("the test scene") {
        World world;
        const HeadlessReport report = runHeadless(world, kScriptCycleFrames, watch);
        CHECK(report.ok);
        CHECK(touched);
    }
    SUBCASE("the sample city") {
        World world(sampleMap());
        const HeadlessReport report = runHeadless(world, kScriptCycleFrames, watch);
        CHECK(report.ok);
        CHECK(touched);
    }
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
