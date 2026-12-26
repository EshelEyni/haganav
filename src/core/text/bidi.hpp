#pragma once

#include <cstdint>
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
// some Latin letters and punctuation. It understands the two invisible
// direction marks, LRM (U+200E) and RLM (U+200F). It does not handle the
// embedding and isolate controls (U+202A to U+202E, U+2066 to U+2069).

// Decodes UTF-8 into Unicode codepoints. Bad bytes become U+FFFD.
[[nodiscard]] std::u32string decodeUtf8(std::string_view text);

// Encodes Unicode codepoints as UTF-8.
[[nodiscard]] std::string encodeUtf8(std::u32string_view text);

// True for letters of a right-to-left script (Hebrew block and Hebrew
// presentation forms).
[[nodiscard]] bool isRtlLetter(char32_t c);

// The base direction of a line of text.
enum class TextDirection : std::uint8_t {
    Ltr, // left to right, like English
    Rtl, // right to left, like Hebrew
};

// The direction of the first "strong" letter: a Hebrew letter or RLM gives
// RTL, a Latin letter or LRM gives LTR. Digits and punctuation are not
// strong, so "12 הרצל" is RTL. Text with no strong letter at all is LTR, as
// in the Unicode rules.
[[nodiscard]] TextDirection paragraphDirection(std::u32string_view text);

// Reorders one line of text from logical to visual order. The line's base
// direction comes from paragraphDirection(). Hebrew runs are reversed. Runs
// of digits and Latin letters keep their left-to-right order. A number with
// one separator inside, such as 1.5 or 12:30, stays whole. A sign that
// touches a number, such as 50% or ₪1,500, stays on its side of the number.
// Brackets in Hebrew runs are mirrored. LRM and RLM steer the order, then
// are dropped: the font has no picture for them, so they would draw as boxes.
[[nodiscard]] std::u32string toVisualOrder(std::u32string_view logical);

// The same, for UTF-8 text in and out.
[[nodiscard]] std::string toVisualOrder(std::string_view logicalUtf8);

} // namespace haganav::core
