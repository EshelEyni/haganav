#include "core/text/bidi.hpp"

#include <doctest/doctest.h>

#include <string>

using namespace haganav::core;

// This file holds raw Hebrew letters, saved as UTF-8. That is safe because
// the build passes /utf-8 to the compiler (see cmake/Warnings.cmake), so the
// compiler reads the source as UTF-8 whatever the system code page is.
// The invisible direction marks are written as \u escapes, so they show.
// alef=א bet=ב gimel=ג dalet=ד

TEST_CASE("UTF-8 round trip keeps every codepoint") {
    const std::u32string text = U"a©א€\U0001F600";
    const std::string utf8 = encodeUtf8(text);
    CHECK(utf8.size() == 1 + 2 + 2 + 3 + 4);
    CHECK(decodeUtf8(utf8) == text);
}

TEST_CASE("bad UTF-8 becomes the replacement character") {
    CHECK(decodeUtf8("\xFF") == U"�");
    CHECK(decodeUtf8("a\xC3") == U"a�");         // cut off in the middle
    CHECK(decodeUtf8("\xC0\xAF") == U"��");      // overlong form of '/'
    CHECK(decodeUtf8("\xED\xA0\x80") == U"���"); // a UTF-16 surrogate
}

TEST_CASE("only Hebrew letters count as RTL") {
    CHECK(isRtlLetter(U'א'));
    CHECK(isRtlLetter(U'ת'));
    CHECK_FALSE(isRtlLetter(U'a'));
    CHECK_FALSE(isRtlLetter(U'1'));
    CHECK_FALSE(isRtlLetter(U' '));
}

TEST_CASE("a Hebrew word is reversed") {
    CHECK(toVisualOrder(std::u32string_view(U"אבג")) == U"גבא");
}

TEST_CASE("Hebrew words swap places, spaces stay between them") {
    // logical: alef-bet SPACE gimel-dalet -> visual: dalet-gimel SPACE bet-alef
    CHECK(toVisualOrder(std::u32string_view(U"אב גד")) == U"דג בא");
}

TEST_CASE("numbers inside Hebrew keep their own order") {
    // "alef-bet 12" reads 12 on the left, digits still 1 then 2.
    CHECK(toVisualOrder(std::u32string_view(U"אב 12")) == U"12 בא");
    // A number in the middle: "alef 1948 bet".
    CHECK(toVisualOrder(std::u32string_view(U"א 1948 ב")) == U"ב 1948 א");
}

TEST_CASE("one separator between two digits keeps the number whole") {
    // Before this rule, the dot turned RTL and cut "1.5" into "5.1".
    CHECK(toVisualOrder(std::u32string_view(U"א 1.5")) == U"1.5 א");
    CHECK(toVisualOrder(std::u32string_view(U"אב 1-3")) == U"1-3 בא");
    CHECK(toVisualOrder(std::u32string_view(U"שעה 12:30")) == U"12:30 העש");
    CHECK(toVisualOrder(std::u32string_view(U"א 1/2 ב")) == U"ב 1/2 א");
    CHECK(toVisualOrder(std::u32string_view(U"אב 1,500")) == U"1,500 בא");
    CHECK(toVisualOrder(std::u32string_view(U"אב 1,500,000")) == U"1,500,000 בא");
    // The same inside Hebrew in an LTR line, and in Latin text.
    CHECK(toVisualOrder(std::u32string_view(U"Hi אב 1.5 גד")) == U"Hi דג 1.5 בא");
    CHECK(toVisualOrder(std::u32string_view(U"Route 1.5")) == U"Route 1.5");
}

TEST_CASE("a separator that is not between two digits stays neutral") {
    // The dash touches a Hebrew letter, so it follows the Hebrew text.
    CHECK(toVisualOrder(std::u32string_view(U"אב-12")) == U"12-בא");
    // Two separators in a row do not join, as in the Unicode rules.
    CHECK(toVisualOrder(std::u32string_view(U"א 1..5")) == U"5..1 א");
    // A dot at the end of a number is the end of the sentence.
    CHECK(toVisualOrder(std::u32string_view(U"אב 12.")) == U".12 בא");
}

TEST_CASE("a sign that touches a number stays with it") {
    // Before this rule, the sign turned RTL and jumped to the other side: "%50".
    CHECK(toVisualOrder(std::u32string_view(U"אב 50%")) == U"50% בא");
    CHECK(toVisualOrder(std::u32string_view(U"א 50% ב")) == U"ב 50% א");
    CHECK(toVisualOrder(std::u32string_view(U"אב ₪1,500")) == U"₪1,500 בא");
    CHECK(toVisualOrder(std::u32string_view(U"א 1,500₪ ב")) == U"ב 1,500₪ א");
    CHECK(toVisualOrder(std::u32string_view(U"₪40 אב")) == U"בא ₪40");
    CHECK(toVisualOrder(std::u32string_view(U"אב (50%)")) == U"(50%) בא");
    // Other signs of the same kind.
    CHECK(toVisualOrder(std::u32string_view(U"אב $5")) == U"$5 בא");
    CHECK(toVisualOrder(std::u32string_view(U"אב 20°")) == U"20° בא");
    // A whole run of signs joins the number.
    CHECK(toVisualOrder(std::u32string_view(U"אב $₪5%%")) == U"$₪5%% בא");
    // The same inside Hebrew in an LTR line.
    CHECK(toVisualOrder(std::u32string_view(U"Hi אב ₪1,500 גד")) == U"Hi דג ₪1,500 בא");
}

TEST_CASE("a dash between two signs does not join the numbers") {
    // Read from the right: alef-bet, then 5%, then 10%. The dash touches the
    // signs, not two digits, so 5% and 10% stay two separate numbers.
    // This fails if the signs join their numbers before the separators do.
    CHECK(toVisualOrder(std::u32string_view(U"אב 5%-10%")) == U"10%-5% בא");
}

TEST_CASE("a sign with a space before it follows the text around it") {
    // Read from the right: alef-bet, then 1,500, then the shekel sign.
    CHECK(toVisualOrder(std::u32string_view(U"אב 1,500 ₪")) == U"₪ 1,500 בא");
    CHECK(toVisualOrder(std::u32string_view(U"א 1,500 ₪ ב")) == U"ב ₪ 1,500 א");
    // A sign with no number at all turns around with the Hebrew text.
    CHECK(toVisualOrder(std::u32string_view(U"אב%")) == U"%בא");
}

TEST_CASE("signs next to numbers leave Latin text unchanged") {
    for (const std::u32string_view text :
         {U"Main 50%", U"Pay ₪1,500 now", U"Pay 1,500 ₪", U"50%", U"₪1,500", U"1,500 ₪"}) {
        CHECK(toVisualOrder(text) == text);
    }
}

TEST_CASE("Latin words inside Hebrew keep their order, with the spaces between them") {
    CHECK(toVisualOrder(std::u32string_view(U"א New York ב")) == U"ב New York א");
}

TEST_CASE("brackets in Hebrew text are mirrored") {
    // logical: alef ( bet ) -> visual: ( bet ) alef, drawn with the right shapes.
    CHECK(toVisualOrder(std::u32string_view(U"א (ב)")) == U"(ב) א");
}

TEST_CASE("pure Latin text is unchanged") {
    CHECK(toVisualOrder(std::u32string_view(U"Main St 5")) == U"Main St 5");
    // The final dot used to jump to the left: ".Main St".
    CHECK(toVisualOrder(std::u32string_view(U"Main St.")) == U"Main St.");
    CHECK(toVisualOrder(std::u32string_view(U"(Route 66)")) == U"(Route 66)");
}

TEST_CASE("the first strong letter picks the paragraph direction") {
    CHECK(paragraphDirection(U"אב") == TextDirection::Rtl);
    CHECK(paragraphDirection(U"Main St.") == TextDirection::Ltr);
    // Digits and punctuation are not strong: the Hebrew letter decides.
    CHECK(paragraphDirection(U"12 - אב") == TextDirection::Rtl);
    CHECK(paragraphDirection(U"Herzl אב") == TextDirection::Ltr);
    // No strong letter at all: LTR, as in the Unicode rules.
    CHECK(paragraphDirection(U"12 - 34") == TextDirection::Ltr);
    CHECK(paragraphDirection(U"") == TextDirection::Ltr);
}

TEST_CASE("punctuation at the end goes to the paragraph's end") {
    // An RTL line ends on the left, so the dot is drawn on the left.
    CHECK(toVisualOrder(std::u32string_view(U"אב.")) == U".בא");
    // An LTR line ends on the right.
    CHECK(toVisualOrder(std::u32string_view(U"Main אב.")) == U"Main בא.");
}

TEST_CASE("Hebrew inside an LTR line is reversed in place, with its numbers") {
    // The Hebrew run "alef-bet 12 gimel-dalet" turns around as one piece.
    // The number inside it keeps its own left-to-right order.
    CHECK(toVisualOrder(std::u32string_view(U"Hi אב 12 גד")) == U"Hi דג 12 בא");
}

TEST_CASE("LRM and RLM steer the order and are then dropped") {
    // The marks have no glyph in the font, so they must never be drawn.
    CHECK(toVisualOrder(std::u32string_view(U"\u200Fאב\u200F")) == U"בא");
    CHECK(toVisualOrder(std::u32string_view(U"\u200E")).empty());
    // RLM counts as a Hebrew letter. It makes this Latin line RTL, so the
    // final dot moves to the left.
    CHECK(paragraphDirection(U"\u200FMain St.") == TextDirection::Rtl);
    CHECK(toVisualOrder(std::u32string_view(U"\u200FMain St.")) == U".Main St");
    // LRM counts as a Latin letter. It makes this Hebrew line LTR.
    CHECK(paragraphDirection(U"\u200Eאב.") == TextDirection::Ltr);
    CHECK(toVisualOrder(std::u32string_view(U"\u200Eאב.")) == U"בא.");
}

TEST_CASE("the UTF-8 overload gives the same result") {
    const std::string logical = encodeUtf8(U"אב 12");
    CHECK(toVisualOrder(std::string_view(logical)) == encodeUtf8(U"12 בא"));
    CHECK(toVisualOrder(std::string_view("")).empty());
    // A mark in UTF-8 (E2 80 8F) is dropped too.
    CHECK(toVisualOrder(std::string_view("Main St.\xE2\x80\x8F")) == "Main St.");
}
