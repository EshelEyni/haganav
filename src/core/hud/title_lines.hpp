#pragma once

// The plain text in the window's corner: a title line and the controls hints.
// The game shows it only in the debug view (F3).
// It used to be one long line. At 1280 x 800 that line reached back under
// the street-name plate (issue #126). Short lines stay clear of it.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

namespace haganav::core {

struct TitleLines {
    std::string title; // the game, the place and the sim tick
    // The keys the player can press, line by line. A string_view only points at
    // letters that something else owns. So these must stay string literals,
    // which live as long as the program. A view of a std::string made in
    // makeTitleLines() would point at letters that are already gone.
    std::array<std::string_view, 2> hints;
};

// The longest line, in characters, that still fits beside the plate.
// raylib's built-in font at 20 px is about 11 px per character, so 80
// characters are about 880 px. On a 1280 px window such a line starts near
// x = 390, right of the plate (it ends near x = 320).
inline constexpr std::size_t kTitleLineMaxChars = 80;

[[nodiscard]] TitleLines makeTitleLines(std::string_view place, std::uint64_t tick);

} // namespace haganav::core
