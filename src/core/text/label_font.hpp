#pragma once

#include <string_view>
#include <vector>

namespace haganav::core {

// The characters the label font (assets/fonts/DejaVuSans.ttf) loads.
//
// raylib bakes one small picture (a "glyph") for each code point we ask for.
// It warns when the font file has no glyph for a code point we asked for.
// So this list holds only code points that DejaVu Sans really has:
//   - printable ASCII (U+0020 to U+007E),
//   - the copyright sign © (U+00A9), for the map credit,
//   - the Hebrew vowel points and marks the font has, including maqaf ־,
//   - the Hebrew letters alef to tav,
//   - the Yiddish ligatures, geresh ׳ and gershayim ״,
//   - the shekel sign ₪ (U+20AA), for prices.
// It leaves out the gaps in the Hebrew block (code points Unicode never gave a
// character) and three Hebrew marks DejaVu Sans does not draw: the upper
// dot U+05C4, the lower dot U+05C5, and the yod triangle U+05EF.
//
// The list is sorted and has no repeats.
[[nodiscard]] std::vector<char32_t> labelFontCodepoints();

// The characters of an amount of cash: the digits, the comma, the minus sign,
// the space and ₪. The cash in the HUD is much bigger than any label, so it
// gets its own, larger glyphs. With so few of them, they need little memory.
// The list is sorted and has no repeats.
[[nodiscard]] std::vector<char32_t> cashFontCodepoints();

// True if the label font has a glyph for every character of `utf8`. Pass the
// text exactly as it will be drawn: after toVisualOrder(), which drops the
// invisible direction marks. A name in a script the font does not cover,
// such as Arabic, gives false. raylib would draw each such letter as "?".
[[nodiscard]] bool labelFontCanDraw(std::string_view utf8);

} // namespace haganav::core
