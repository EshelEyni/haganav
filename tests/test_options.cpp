#include "core/camera_rig.hpp"
#include "core/combat/weapon.hpp"
#include "core/options.hpp"
#include "core/police/wanted.hpp"
#include "core/warmup.hpp"

#include <doctest/doctest.h>

#include <format>
#include <string>
#include <string_view>
#include <utility>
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

TEST_CASE("without camera options the camera and timing stay as usual") {
    const auto result = parse({"--screenshot", "city.png"});
    REQUIRE(result.options);
    CHECK_FALSE(result.options->lookAt);
    CHECK_FALSE(result.options->cameraHeight);
    CHECK(result.options->benchFrames == 0);
}

TEST_CASE("--look-at X,Y is parsed as a ground point") {
    const auto junction = parse({"--look-at", "-156.8,134.7"});
    REQUIRE(junction.options);
    REQUIRE(junction.options->lookAt);
    CHECK(junction.options->lookAt->x == doctest::Approx(-156.8F));
    CHECK(junction.options->lookAt->y == doctest::Approx(134.7F));

    // Whole numbers and exponents are numbers too. It works without --screenshot.
    const auto other = parse({"--look-at", "12,-3e2", "--headless"});
    REQUIRE(other.options);
    REQUIRE(other.options->lookAt);
    CHECK(other.options->lookAt->x == doctest::Approx(12.0F));
    CHECK(other.options->lookAt->y == doctest::Approx(-300.0F));
}

TEST_CASE("bad --look-at points are rejected") {
    CHECK_FALSE(parse({"--look-at"}).options);          // missing
    CHECK_FALSE(parse({"--look-at", ""}).options);      // empty
    CHECK_FALSE(parse({"--look-at", "12"}).options);    // no comma
    CHECK_FALSE(parse({"--look-at", "12,"}).options);   // no y
    CHECK_FALSE(parse({"--look-at", ",5"}).options);    // no x
    CHECK_FALSE(parse({"--look-at", "a,b"}).options);   // not numbers
    CHECK_FALSE(parse({"--look-at", "1,2,3"}).options); // too many
    CHECK_FALSE(parse({"--look-at", "1, 2"}).options);  // a space
    CHECK_FALSE(parse({"--look-at", "1m,2m"}).options); // junk after the number
    CHECK_FALSE(parse({"--look-at", "nan,0"}).options); // not finite
    CHECK_FALSE(parse({"--look-at", "0,inf"}).options); // not finite
    const auto result = parse({"--look-at", "north"});
    CHECK(result.error.find("north") != std::string::npos); // the message quotes the bad value
}

TEST_CASE("--camera-height H is parsed") {
    const auto result = parse({"--camera-height", "52.5"});
    REQUIRE(result.options);
    REQUIRE(result.options->cameraHeight);
    CHECK(*result.options->cameraHeight == doctest::Approx(52.5F));

    // Heights outside the zoom limits are not errors. The world clamps them.
    const auto low = parse({"--camera-height", "10"});
    REQUIRE(low.options);
    CHECK(*low.options->cameraHeight == doctest::Approx(10.0F));
}

TEST_CASE("bad --camera-height values are rejected") {
    CHECK_FALSE(parse({"--camera-height"}).options);
    CHECK_FALSE(parse({"--camera-height", ""}).options);
    CHECK_FALSE(parse({"--camera-height", "high"}).options);
    CHECK_FALSE(parse({"--camera-height", "70m"}).options);
    CHECK_FALSE(parse({"--camera-height", "0"}).options);
    CHECK_FALSE(parse({"--camera-height", "-70"}).options);
    CHECK_FALSE(parse({"--camera-height", "inf"}).options);
    CHECK_FALSE(parse({"--camera-height", "nan"}).options);
}

TEST_CASE("--bench N is parsed with --screenshot") {
    const auto result = parse({"--screenshot", "shot.png", "--bench", "600"});
    REQUIRE(result.options);
    CHECK(result.options->benchFrames == 600);
    CHECK(result.options->screenshotPath == "shot.png");

    // The order of the options does not matter.
    const auto reversed = parse({"--bench", "1", "--screenshot", "shot.png"});
    REQUIRE(reversed.options);
    CHECK(reversed.options->benchFrames == 1);

    const auto most =
        parse({"--screenshot", "s.png", "--bench", std::to_string(haganav::core::kMaxBenchFrames)});
    REQUIRE(most.options);
    CHECK(most.options->benchFrames == haganav::core::kMaxBenchFrames);
}

TEST_CASE("bad --bench values are rejected") {
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench"}).options);
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench", ""}).options);
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench", "0"}).options);
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench", "-5"}).options);
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench", "fast"}).options);
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench", "1.5"}).options);
    const std::string tooMany = std::to_string(haganav::core::kMaxBenchFrames + 1);
    CHECK_FALSE(parse({"--screenshot", "s.png", "--bench", tooMany}).options);
}

TEST_CASE("--bench without --screenshot is an error") {
    const auto result = parse({"--bench", "600"});
    CHECK_FALSE(result.options);
    CHECK(result.error.find("--screenshot") != std::string::npos);
    CHECK_FALSE(parse({"--bench", "600", "--headless"}).options);
}

TEST_CASE("the help text shows the real camera limits") {
    using namespace haganav::core;
    const std::string_view help = usageText();
    CHECK(help.find("--look-at") != std::string_view::npos);
    CHECK(help.find("--bench") != std::string_view::npos);
    // If a camera constant changes, this test reminds us to fix the help text.
    CHECK(help.find(std::format("default {:g}", kCameraStartDistance)) != std::string_view::npos);
    CHECK(help.find(std::format("({:g} to {:g})", kCameraMinDistance, kCameraMaxDistance)) !=
          std::string_view::npos);
}

TEST_CASE("--player-at X,Y is parsed as a ground point") {
    CHECK_FALSE(parse({}).options->playerAt); // not given: the usual start
    const auto result = parse({"--player-at", "15,10", "--headless"});
    REQUIRE(result.options);
    REQUIRE(result.options->playerAt);
    CHECK(result.options->playerAt->x == doctest::Approx(15.0F));
    CHECK(result.options->playerAt->y == doctest::Approx(10.0F));

    CHECK_FALSE(parse({"--player-at"}).options);        // missing
    CHECK_FALSE(parse({"--player-at", "12"}).options);  // no comma
    CHECK_FALSE(parse({"--player-at", "a,b"}).options); // not numbers
    CHECK(haganav::core::usageText().find("--player-at X,Y") != std::string_view::npos);
}

TEST_CASE("--armed is parsed and is in the help text") {
    CHECK_FALSE(parse({}).options->armed);
    const auto result = parse({"--armed", "--test-scene"});
    REQUIRE(result.options);
    CHECK(result.options->armed);
    // If the ammo cap changes, this line reminds us to fix the help text.
    const std::string_view help = haganav::core::usageText();
    CHECK(help.find("--armed") != std::string_view::npos);
    CHECK(help.find(std::format("({} shots)", haganav::core::kMaxAmmo)) != std::string_view::npos);
}

TEST_CASE("--unarmed is parsed and cannot be mixed with --armed") {
    CHECK_FALSE(parse({}).options->unarmed);
    const auto result = parse({"--unarmed"});
    REQUIRE(result.options);
    CHECK(result.options->unarmed);
    CHECK(haganav::core::usageText().find("--unarmed") != std::string_view::npos);

    const auto both = parse({"--armed", "--unarmed"});
    CHECK_FALSE(both.options);
    CHECK(both.error.find("--unarmed") != std::string::npos);
}

TEST_CASE("only a normal game in a window starts with the gun by default") {
    // The options for these arguments, and what startsArmed() makes of them.
    const auto armedWith = [](std::vector<std::string_view> args) {
        const auto result = parse(std::move(args));
        REQUIRE(result.options);
        return haganav::core::startsArmed(*result.options);
    };
    CHECK(armedWith({}) == haganav::core::kGameStartsArmed);
    CHECK(armedWith({"--test-scene"}) == haganav::core::kGameStartsArmed);
    CHECK_FALSE(armedWith({"--headless"}));
    CHECK_FALSE(armedWith({"--screenshot", "shot.png"}));

    // An option from the user always wins.
    CHECK_FALSE(armedWith({"--unarmed"}));
    CHECK(armedWith({"--armed"}));
    CHECK(armedWith({"--headless", "--armed"}));
    CHECK(armedWith({"--screenshot", "shot.png", "--armed"}));
}

TEST_CASE("--wanted N is parsed, with and without a window") {
    CHECK(parse({}).options->wantedLevel == 0);
    for (int level = 0; level <= haganav::core::kMaxLevel; ++level) {
        CAPTURE(level);
        const std::string text = std::to_string(level);
        const auto window = parse({"--wanted", text});
        REQUIRE(window.options);
        CHECK(window.options->wantedLevel == level);
        const auto headless = parse({"--headless", "--wanted", text});
        REQUIRE(headless.options);
        CHECK(headless.options->wantedLevel == level);
    }
}

TEST_CASE("bad --wanted values are rejected") {
    CHECK(parse({"--wanted"}).error.find("--wanted") != std::string::npos);
    for (const std::string_view bad : {"", "6", "-1", "2.5", "3x", "high", "99999999999"}) {
        CAPTURE(bad);
        const auto result = parse({"--wanted", bad});
        CHECK_FALSE(result.options);
        CHECK(result.error == std::format("--wanted needs a level from 0 to {}, got '{}'",
                                          haganav::core::kMaxLevel, bad));
    }
}

TEST_CASE("--warmup N is parsed with --screenshot") {
    CHECK_FALSE(parse({"--screenshot", "s.png"}).options->warmupSteps); // not given
    for (const int steps : {0, 1, 1200, haganav::core::kMaxWarmupSteps}) {
        CAPTURE(steps);
        const std::string text = std::to_string(steps);
        const auto result = parse({"--warmup", text, "--screenshot", "s.png", "--bench", "10"});
        REQUIRE(result.options);
        CHECK(result.options->warmupSteps == steps);
        CHECK(result.options->benchFrames == 10);
    }
}

TEST_CASE("bad --warmup values are rejected") {
    CHECK(parse({"--screenshot", "s.png", "--warmup"}).error.find("--warmup") != std::string::npos);
    const std::string tooMany = std::to_string(haganav::core::kMaxWarmupSteps + 1);
    for (const std::string_view bad :
         {std::string_view(""), std::string_view("-5"), std::string_view("1.5"),
          std::string_view("10s"), std::string_view("99999999999"), std::string_view(tooMany)}) {
        CAPTURE(bad);
        const auto result = parse({"--screenshot", "s.png", "--warmup", bad});
        CHECK_FALSE(result.options);
        CHECK(result.error == std::format("--warmup needs a whole number from 0 to {}, got '{}'",
                                          haganav::core::kMaxWarmupSteps, bad));
    }
}

TEST_CASE("--warmup without --screenshot is an error") {
    const auto result = parse({"--warmup", "600"});
    CHECK_FALSE(result.options);
    CHECK(result.error == "--warmup only works with --screenshot");
    CHECK_FALSE(parse({"--warmup", "0"}).options);
    CHECK_FALSE(parse({"--warmup", "600", "--headless"}).options);
}

TEST_CASE("the help text shows the real limits of --wanted and --warmup") {
    const std::string_view help = haganav::core::usageText();
    CHECK(help.find("--wanted N") != std::string_view::npos);
    CHECK(help.find("--warmup N") != std::string_view::npos);
    CHECK(help.find(std::format("from 0 to {}.", haganav::core::kMaxLevel)) !=
          std::string_view::npos);
    CHECK(help.find(std::format("(0 to {})", haganav::core::kMaxWarmupSteps)) !=
          std::string_view::npos);
}
