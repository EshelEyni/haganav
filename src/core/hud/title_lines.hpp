#pragma once

// The plain text in the window's corner: a title line and a controls hint.
// The game shows it only in the debug view (F3).
// They used to be one long line. At 1280 x 800 that line reached back under
// the street-name plate (issue #126). Two short lines stay clear of it.

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace haganav::core {

struct TitleLines {
    std::string title; // the game, the place and the sim tick
    std::string hint;  // the keys the player can press
};

// The longest line, in characters, that still fits beside the plate.
// raylib's built-in font at 20 px is about 11 px per character, so 80
// characters are about 880 px. On a 1280 px window such a line starts near
// x = 390, right of the plate (it ends near x = 320).
inline constexpr std::size_t kTitleLineMaxChars = 80;

[[nodiscard]] TitleLines makeTitleLines(std::string_view place, std::uint64_t tick);

} // namespace haganav::core
