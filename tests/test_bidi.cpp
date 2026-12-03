#include "core/text/bidi.hpp"

#include <doctest/doctest.h>

#include <string>

using namespace haganav::core;

// Hebrew letters are written with \u escapes, so this file stays plain ASCII
// and the test does not depend on the editor's encoding.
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
    CHECK(toVisualOrderRtl(std::u32string_view(U"אבג")) == U"גבא");
}

TEST_CASE("Hebrew words swap places, spaces stay between them") {
    // logical: alef-bet SPACE gimel-dalet -> visual: dalet-gimel SPACE bet-alef
    CHECK(toVisualOrderRtl(std::u32string_view(U"אב גד")) == U"דג בא");
}

TEST_CASE("numbers inside Hebrew keep their own order") {
    // "alef-bet 12" reads 12 on the left, digits still 1 then 2.
    CHECK(toVisualOrderRtl(std::u32string_view(U"אב 12")) == U"12 בא");
    // A number in the middle: "alef 1948 bet".
    CHECK(toVisualOrderRtl(std::u32string_view(U"א 1948 ב")) == U"ב 1948 א");
}

TEST_CASE("Latin words inside Hebrew keep their order, with the spaces between them") {
    CHECK(toVisualOrderRtl(std::u32string_view(U"א New York ב")) == U"ב New York א");
}

TEST_CASE("brackets in Hebrew text are mirrored") {
    // logical: alef ( bet ) -> visual: ( bet ) alef, drawn with the right shapes.
    CHECK(toVisualOrderRtl(std::u32string_view(U"א (ב)")) == U"(ב) א");
}

TEST_CASE("pure Latin text is unchanged") {
    CHECK(toVisualOrderRtl(std::u32string_view(U"Main St 5")) == U"Main St 5");
}

TEST_CASE("the UTF-8 overload gives the same result") {
    const std::string logical = encodeUtf8(U"אב 12");
    CHECK(toVisualOrderRtl(std::string_view(logical)) == encodeUtf8(U"12 בא"));
    CHECK(toVisualOrderRtl(std::string_view("")).empty());
}
