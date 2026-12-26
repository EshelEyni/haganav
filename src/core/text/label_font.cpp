#include "core/text/label_font.hpp"

#include "core/text/bidi.hpp"

#include <algorithm>
#include <array>
#include <string>
#include <string_view>

namespace haganav::core {

namespace {

// A run of code points, both ends included.
struct CodepointRange {
    char32_t first;
    char32_t last;
};

// Kept in increasing order, so the list built from it is sorted. We checked
// each range against the font file's character table (its "cmap").
constexpr std::array kLabelFontRanges{
    CodepointRange{0x0020, 0x007E}, // printable ASCII
    CodepointRange{0x00A9, 0x00A9}, // ©
    CodepointRange{0x05B0, 0x05C3}, // Hebrew points, maqaf, paseq, sof pasuq
    CodepointRange{0x05C6, 0x05C7}, // nun hafukha, qamats qatan
    CodepointRange{0x05D0, 0x05EA}, // Hebrew letters alef to tav
    CodepointRange{0x05F0, 0x05F4}, // Yiddish ligatures, geresh, gershayim
    CodepointRange{0x20AA, 0x20AA}, // ₪
};

bool inLabelFont(char32_t c) {
    return std::ranges::any_of(kLabelFontRanges, [c](const CodepointRange& range) {
        return c >= range.first && c <= range.last;
    });
}

} // namespace

std::vector<char32_t> labelFontCodepoints() {
    std::vector<char32_t> codepoints;
    for (const CodepointRange& range : kLabelFontRanges) {
        for (char32_t c = range.first; c <= range.last; ++c) {
            codepoints.push_back(c);
        }
    }
    return codepoints;
}

std::vector<char32_t> cashFontCodepoints() {
    constexpr std::u32string_view kCharacters = U" ,-0123456789₪";
    return {kCharacters.begin(), kCharacters.end()};
}

bool labelFontCanDraw(std::string_view utf8) {
    // Bad UTF-8 bytes decode to U+FFFD, which is not in the font. So broken
    // text gives false too.
    const std::u32string text = decodeUtf8(utf8);
    return std::ranges::all_of(text, inLabelFont);
}

} // namespace haganav::core
