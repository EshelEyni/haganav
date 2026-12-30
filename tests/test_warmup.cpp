#include "core/headless.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/police/wanted.hpp"
#include "core/warmup.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <filesystem>
#include <format>
#include <string>
#include <utility>

using namespace haganav::core;

namespace {

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// An open spot in the sample city, far from every street.
constexpr Vec2 kOpenSpot{60.0F, 40.0F};

} // namespace

TEST_CASE("a warmup runs its steps, and the player stands still") {
    World world{sampleMap()};
    world.placePlayer(kOpenSpot);
    world.startWanted(3);
    runWarmup(world, 300);
    CHECK(world.tick() == 300);
    CHECK(world.playerPosition().x == doctest::Approx(kOpenSpot.x));
    CHECK(world.playerPosition().y == doctest::Approx(kOpenSpot.y));
    CHECK(world.wanted().level() == 3); // nobody hides from a search in 5 s
    CHECK(world.checkInvariants().empty());

    // The line shows the world as it is after the steps.
    REQUIRE(world.activePedestrianCount() > 0);
    CHECK(warmupLine(world, 300) ==
          std::format("warmup: 300 steps, wanted level 3, {} AI cars, {} people, "
                      "player at 60.00,40.00",
                      world.activeTrafficCount(), world.activePedestrianCount()));
}

TEST_CASE("a warmup of 0 steps changes nothing") {
    World world;
    runWarmup(world, 0);
    CHECK(world.tick() == 0);
    CHECK(warmupLine(world, 0).starts_with(
        "warmup: 0 steps, wanted level 0, 0 AI cars, 0 people, player at "));
}

TEST_CASE("two warmups from the same start end in the same state") {
    const auto warmedUp = [] {
        World world{sampleMap()};
        world.startWanted(5);
        runWarmup(world, 1200);
        const std::string line = warmupLine(world, 1200);
        // The line rounds, and it leaves much out. The numbers after some more
        // steps would show a difference that it hides.
        return line + toJson(runHeadless(world, 300, {}, false));
    };
    CHECK(warmedUp() == warmedUp());
}
