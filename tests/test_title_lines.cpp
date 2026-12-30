#include "core/hud/title_lines.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cstdint>
#include <limits>
#include <ostream> // CAPTURE() prints a string_view, and MSVC needs this for it
#include <string>
#include <string_view>

using namespace haganav::core;

TEST_CASE("The title line names the game, the place and the tick") {
    const TitleLines lines = makeTitleLines("Rosh HaAyin", 42);
    CHECK(lines.title == "Haganav - Rosh HaAyin   tick 42");
}

TEST_CASE("The controls hints name every key, on their own lines") {
    // One line with both parts ran under the street plate (issue #126).
    const TitleLines lines = makeTitleLines("Rosh HaAyin", 42);
    std::string hints;
    for (const std::string_view hint : lines.hints) {
        hints += hint;
        hints += '\n';
    }
    // Every key that window_app.cpp reads. A new control goes here too.
    constexpr std::array<std::string_view, 13> kKeys{
        "WASD",  "arrows", "Shift run", "E get in", "Space handbrake",
        "Click", "F fire", "B buy",     "V armor",  "wheel zoom",
        "F2",    "F3",     "Esc quit"};
    for (const std::string_view key : kKeys) {
        CAPTURE(key);
        CHECK(hints.find(key) != std::string::npos);
        CHECK(lines.title.find(key) == std::string::npos);
    }
}

TEST_CASE("Every line is short enough to fit beside the street plate") {
    // The biggest tick has the most digits, so it makes the longest title.
    const TitleLines lines =
        makeTitleLines("Rosh HaAyin", std::numeric_limits<std::uint64_t>::max());
    CHECK(lines.title.size() <= kTitleLineMaxChars);
    for (const std::string_view hint : lines.hints) {
        CAPTURE(hint);
        CHECK_FALSE(hint.empty());
        CHECK(hint.size() <= kTitleLineMaxChars);
    }
}
