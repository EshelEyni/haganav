#include "core/hud/title_lines.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cstdint>
#include <limits>
#include <string>

using namespace haganav::core;

TEST_CASE("The title line names the game, the place and the tick") {
    const TitleLines lines = makeTitleLines("Rosh HaAyin", 42);
    CHECK(lines.title == "Haganav - Rosh HaAyin   tick 42");
}

TEST_CASE("The controls hint is its own line") {
    // One line with both parts ran under the street plate (issue #126).
    const TitleLines lines = makeTitleLines("Rosh HaAyin", 42);
    constexpr std::array<const char*, 7> kKeys{"WASD", "Shift", "E get in",       "wheel",
                                               "F2",   "F3",    "Space handbrake"};
    for (const char* key : kKeys) {
        CAPTURE(key);
        CHECK(lines.hint.find(key) != std::string::npos);
        CHECK(lines.title.find(key) == std::string::npos);
    }
}

TEST_CASE("Both lines are short enough to fit beside the street plate") {
    // The biggest tick has the most digits, so it makes the longest title.
    const TitleLines lines =
        makeTitleLines("Rosh HaAyin", std::numeric_limits<std::uint64_t>::max());
    CHECK(lines.title.size() <= kTitleLineMaxChars);
    CHECK(lines.hint.size() <= kTitleLineMaxChars);
}
