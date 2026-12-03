#include "core/map/stop_word.hpp"

#include "core/text/bidi.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace haganav::core {

namespace {

// A point of a letter outline, in font units. The font has 2048 units per
// em. The baseline is y = 0, and the tops of the letters are at y = 1120.
struct GlyphPoint {
    int x = 0;
    int y = 0;
};

constexpr int kCapHeight = 1120;

// The outlines, copied from DejaVu Sans and turned counter-clockwise.
// (TrueType fonts store outer outlines clockwise.)
constexpr std::array<GlyphPoint, 18> kAyin{{
    {869, 485},
    {762, 278},
    {558, 146},
    {282, 1120},
    {88, 1120},
    {388, 83},
    {96, -21},
    {96, -190},
    {480, -51},
    {707, 49},
    {872, 166},
    {984, 297},
    {1052, 452},
    {1086, 629},
    {1096, 836},
    {1096, 1120},
    {904, 1120},
    {904, 836},
}};
constexpr std::array<GlyphPoint, 24> kTsadi{{
    {88, 142},    {88, 0},     {1029, 0},  {1029, 71},  {770, 441},  {818, 468},
    {866, 502},   {916, 548},  {958, 610}, {994, 692},  {1016, 798}, {1025, 935},
    {1025, 1120}, {841, 1120}, {841, 852}, {832, 752},  {810, 680},  {776, 626},
    {741, 589},   {704, 561},  {693, 553}, {306, 1120}, {88, 1120},  {756, 142},
}};
constexpr std::array<GlyphPoint, 4> kVav{{{186, 1120}, {186, 0}, {372, 0}, {372, 1120}}};
constexpr std::array<GlyphPoint, 16> kResh{{
    {954, 752},
    {900, 904},
    {801, 1020},
    {644, 1094},
    {423, 1120},
    {88, 1120},
    {88, 977},
    {424, 977},
    {569, 956},
    {672, 901},
    {738, 814},
    {774, 702},
    {784, 570},
    {784, 0},
    {970, 0},
    {970, 570},
}};

// One letter: its outline, and how far the pen moves after it.
struct Glyph {
    char32_t codepoint = 0;
    int advance = 0;
    std::span<const GlyphPoint> outline;
};

constexpr std::array<Glyph, 4> kGlyphs{{
    {U'ע', 1282, kAyin},  // ע
    {U'צ', 1215, kTsadi}, // צ
    {U'ו', 558, kVav},    // ו
    {U'ר', 1156, kResh},  // ר
}};

const Glyph* findGlyph(char32_t codepoint) {
    const auto found = std::ranges::find(kGlyphs, codepoint, &Glyph::codepoint);
    return found == kGlyphs.end() ? nullptr : &*found;
}

} // namespace

std::u32string stopWordVisualOrder() {
    // Ayin, tsadi, vav, resh: the word as it is typed (logical order).
    return toVisualOrderRtl(std::u32string_view{U"עצור"});
}

std::vector<std::vector<Vec2>> stopWordOutlines(float width, float length) {
    // 1. Lay the letters out left to right in font units, like a printer.
    std::vector<std::vector<Vec2>> letters;
    float pen = 0.0F;
    float inkLeft = std::numeric_limits<float>::max();
    float inkRight = std::numeric_limits<float>::lowest();
    for (const char32_t c : stopWordVisualOrder()) {
        const Glyph* glyph = findGlyph(c);
        if (glyph == nullptr) {
            continue; // cannot happen: the table has every letter of the word
        }
        std::vector<Vec2>& letter = letters.emplace_back();
        for (const GlyphPoint p : glyph->outline) {
            const float x = pen + static_cast<float>(p.x);
            letter.push_back({x, static_cast<float>(p.y)});
            inkLeft = std::min(inkLeft, x);
            inkRight = std::max(inkRight, x);
        }
        pen += static_cast<float>(glyph->advance);
    }
    // 2. Scale x and y on their own, so the word fills width x length, and
    // move its middle to (0, 0). A positive scale keeps every outline
    // counter-clockwise.
    const float scaleX = width / (inkRight - inkLeft);
    const float scaleY = length / static_cast<float>(kCapHeight);
    const float middleX = (inkLeft + inkRight) / 2.0F;
    const float middleY = static_cast<float>(kCapHeight) / 2.0F;
    for (std::vector<Vec2>& letter : letters) {
        for (Vec2& p : letter) {
            p = {(p.x - middleX) * scaleX, (p.y - middleY) * scaleY};
        }
    }
    return letters;
}

} // namespace haganav::core
