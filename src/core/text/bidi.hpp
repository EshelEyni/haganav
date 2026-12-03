#pragma once

#include <string>
#include <string_view>

namespace haganav::core {

// Text helpers for right-to-left (RTL) scripts such as Hebrew.
//
// Text is stored in "logical" order: the order a person types it. raylib
// draws codepoints left to right, in the order it gets them. So Hebrew must
// be turned into "visual" order before drawing: the order the letters appear
// on screen from left to right.
//
// This is a small, simplified version of the Unicode Bidirectional
// Algorithm. It is enough for street names: Hebrew words, spaces, digits,
// some Latin letters and punctuation. It does not handle embedding marks.

// Decodes UTF-8 into Unicode codepoints. Bad bytes become U+FFFD.
[[nodiscard]] std::u32string decodeUtf8(std::string_view text);

// Encodes Unicode codepoints as UTF-8.
[[nodiscard]] std::string encodeUtf8(std::u32string_view text);

// True for letters of a right-to-left script (Hebrew block and Hebrew
// presentation forms).
[[nodiscard]] bool isRtlLetter(char32_t c);

// Reorders one line of text, in an RTL paragraph, from logical to visual
// order. Hebrew runs are reversed. Runs of digits and Latin letters keep
// their left-to-right order. Brackets inside RTL runs are mirrored.
[[nodiscard]] std::u32string toVisualOrderRtl(std::u32string_view logical);

// The same, for UTF-8 text in and out.
[[nodiscard]] std::string toVisualOrderRtl(std::string_view logicalUtf8);

} // namespace haganav::core
