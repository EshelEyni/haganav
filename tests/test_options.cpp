#include "core/options.hpp"

#include <doctest/doctest.h>

#include <string_view>
#include <vector>

using haganav::core::parseOptions;

namespace {
haganav::core::ParseResult parse(std::vector<std::string_view> args) {
    return parseOptions(args);
}
} // namespace

TEST_CASE("no arguments means windowed mode") {
    const auto result = parse({});
    REQUIRE(result.options);
    CHECK_FALSE(result.options->headless);
    CHECK(result.error.empty());
}

TEST_CASE("--headless --frames N is parsed") {
    const auto result = parse({"--headless", "--frames", "1234"});
    REQUIRE(result.options);
    CHECK(result.options->headless);
    CHECK(result.options->frames == 1234);
}

TEST_CASE("--headless alone uses the default frame count") {
    const auto result = parse({"--headless"});
    REQUIRE(result.options);
    CHECK(result.options->frames == 600);
}

TEST_CASE("bad frame counts are rejected") {
    CHECK_FALSE(parse({"--headless", "--frames"}).options);
    CHECK_FALSE(parse({"--headless", "--frames", "0"}).options);
    CHECK_FALSE(parse({"--headless", "--frames", "-5"}).options);
    CHECK_FALSE(parse({"--headless", "--frames", "12abc"}).options);
    CHECK_FALSE(parse({"--headless", "--frames", ""}).options);
}

TEST_CASE("--frames without --headless is an error") {
    const auto result = parse({"--frames", "10"});
    CHECK_FALSE(result.options);
    CHECK_FALSE(result.error.empty());
}

TEST_CASE("unknown options are rejected with a message") {
    const auto result = parse({"--fly"});
    CHECK_FALSE(result.options);
    CHECK(result.error.find("--fly") != std::string::npos);
}

TEST_CASE("--help is recognized") {
    const auto result = parse({"--help"});
    REQUIRE(result.options);
    CHECK(result.options->showHelp);
}

TEST_CASE("--map PATH and --test-scene are parsed") {
    const auto withMap = parse({"--map", "data/city.json", "--headless"});
    REQUIRE(withMap.options);
    CHECK(withMap.options->mapPath == "data/city.json");
    CHECK_FALSE(withMap.options->testScene);

    const auto test = parse({"--test-scene"});
    REQUIRE(test.options);
    CHECK(test.options->testScene);
    CHECK(test.options->mapPath.empty());
}

TEST_CASE("--map needs a path and cannot be mixed with --test-scene") {
    CHECK_FALSE(parse({"--map"}).options);
    CHECK_FALSE(parse({"--map", ""}).options);
    CHECK_FALSE(parse({"--map", "a.json", "--test-scene"}).options);
}

TEST_CASE("--screenshot PATH is parsed and needs a window") {
    const auto shot = parse({"--screenshot", "city.png"});
    REQUIRE(shot.options);
    CHECK(shot.options->screenshotPath == "city.png");
    CHECK_FALSE(parse({"--screenshot"}).options);
    CHECK_FALSE(parse({"--screenshot", "a.png", "--headless"}).options);
}
