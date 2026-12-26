#include "core/text/bidi.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace haganav::core {

namespace {

constexpr char32_t kReplacement = 0xFFFD;
constexpr char32_t kLeftToRightMark = 0x200E; // LRM: invisible, acts as a Latin letter
constexpr char32_t kRightToLeftMark = 0x200F; // RLM: invisible, acts as a Hebrew letter

// The direction class of one character, simplified.
enum class Direction : std::uint8_t {
    Rtl,     // Hebrew letters and RLM
    Ltr,     // Latin letters and LRM
    Number,  // digits: always read left to right, but they can sit inside Hebrew
    Neutral, // spaces and punctuation: take the direction of their neighbors
};

bool isAsciiLetter(char32_t c) {
    return (c >= U'a' && c <= U'z') || (c >= U'A' && c <= U'Z');
}

bool isDirectionMark(char32_t c) {
    return c == kLeftToRightMark || c == kRightToLeftMark;
}

// Characters that can sit inside a number: 1.5, 1,500, 12:30, 1/2, 1-3.
bool isNumberSeparator(char32_t c) {
    return c == U'.' || c == U',' || c == U':' || c == U'/' || c == U'+' || c == U'-';
}

// Signs that belong to the number they touch: 50%, ₪1,500, 20°.
// Unicode calls them "European number terminators" (class ET). This list
// leaves out the signs of scripts the game does not use, such as Thai.
bool isNumberTerminator(char32_t c) {
    return c == U'#' || c == U'$' || c == U'%' ||
           (c >= 0x00A2 && c <= 0x00A5) || // cent, pound, currency sign, yen
           c == 0x00B0 || c == 0x00B1 ||   // degree, plus-minus
           (c >= 0x2030 && c <= 0x2034) || // per mille and prime marks
           (c >= 0x20A0 && c <= 0x20CF) || // currency signs, with the shekel ₪
           c == 0x212E || c == 0x2213;     // estimated sign, minus-plus
}

Direction directionOf(char32_t c) {
    if (isRtlLetter(c) || c == kRightToLeftMark) {
        return Direction::Rtl;
    }
    if (isAsciiLetter(c) || c == kLeftToRightMark) {
        return Direction::Ltr;
    }
    if (c >= U'0' && c <= U'9') {
        return Direction::Number;
    }
    // Other letters above ASCII (Latin with accents, Cyrillic, ...) are LTR.
    // Below U+00C0 are mostly symbols and punctuation, so they are neutral.
    if (c >= 0x00C0 && c < 0x2000) {
        return Direction::Ltr;
    }
    return Direction::Neutral;
}

Direction toDirection(TextDirection d) {
    return d == TextDirection::Rtl ? Direction::Rtl : Direction::Ltr;
}

// The "embedding level" of a character. Even levels run left to right, odd
// levels right to left. A higher level sits inside a lower one: digits in
// Hebrew text are a small left-to-right island in a right-to-left line.
int levelOf(Direction d, Direction paragraph) {
    if (paragraph == Direction::Ltr) {
        switch (d) {
        case Direction::Rtl:
            return 1;
        case Direction::Number:
            return 2; // a number inside Hebrew inside an LTR line
        default:
            return 0;
        }
    }
    return d == Direction::Rtl ? 1 : 2;
}

// Reverses every run of characters whose level is at least minLevel. The
// levels move with their characters, so a later pass still sees them.
void reverseRuns(std::u32string& text, std::vector<int>& levels, int minLevel) {
    std::size_t i = 0;
    while (i < text.size()) {
        if (levels[i] < minLevel) {
            ++i;
            continue;
        }
        std::size_t end = i;
        while (end < text.size() && levels[end] >= minLevel) {
            ++end;
        }
        std::reverse(text.begin() + static_cast<std::ptrdiff_t>(i),
                     text.begin() + static_cast<std::ptrdiff_t>(end));
        std::reverse(levels.begin() + static_cast<std::ptrdiff_t>(i),
                     levels.begin() + static_cast<std::ptrdiff_t>(end));
        i = end;
    }
}

char32_t mirrored(char32_t c) {
    switch (c) {
    case U'(':
        return U')';
    case U')':
        return U'(';
    case U'[':
        return U']';
    case U']':
        return U'[';
    case U'{':
        return U'}';
    case U'}':
        return U'{';
    case U'<':
        return U'>';
    case U'>':
        return U'<';
    default:
        return c;
    }
}

// How many bytes a UTF-8 sequence has, from its first byte. 0 means invalid.
int sequenceLength(unsigned char lead) {
    if (lead < 0x80) {
        return 1;
    }
    if (lead >= 0xC2 && lead <= 0xDF) {
        return 2;
    }
    if (lead >= 0xE0 && lead <= 0xEF) {
        return 3;
    }
    if (lead >= 0xF0 && lead <= 0xF4) {
        return 4;
    }
    return 0;
}

} // namespace

bool isRtlLetter(char32_t c) {
    return (c >= 0x0590 && c <= 0x05FF) || (c >= 0xFB1D && c <= 0xFB4F);
}

std::u32string decodeUtf8(std::string_view text) {
    std::u32string out;
    out.reserve(text.size());
    std::size_t i = 0;
    while (i < text.size()) {
        const auto lead = static_cast<unsigned char>(text[i]);
        const int length = sequenceLength(lead);
        if (length == 0 || i + static_cast<std::size_t>(length) > text.size()) {
            out.push_back(kReplacement);
            ++i;
            continue;
        }
        if (length == 1) {
            out.push_back(lead);
            ++i;
            continue;
        }
        // The lead byte keeps 7 - length payload bits.
        char32_t value = lead & (0x7FU >> static_cast<unsigned>(length));
        bool valid = true;
        for (int k = 1; k < length; ++k) {
            const auto next = static_cast<unsigned char>(text[i + static_cast<std::size_t>(k)]);
            if ((next & 0xC0U) != 0x80U) { // every follow byte looks like 10xxxxxx
                valid = false;
                break;
            }
            value = (value << 6U) | (next & 0x3FU);
        }
        // Reject overlong forms, UTF-16 surrogates, and values past U+10FFFF.
        constexpr std::array<char32_t, 5> kMinForLength{0, 0, 0x80, 0x800, 0x10000};
        if (!valid || value < kMinForLength.at(static_cast<std::size_t>(length)) ||
            (value >= 0xD800 && value <= 0xDFFF) || value > 0x10FFFF) {
            out.push_back(kReplacement);
            ++i;
            continue;
        }
        out.push_back(value);
        i += static_cast<std::size_t>(length);
    }
    return out;
}

std::string encodeUtf8(std::u32string_view text) {
    std::string out;
    out.reserve(text.size() * 2);
    const auto put = [&out](char32_t byte) { out.push_back(static_cast<char>(byte)); };
    for (char32_t c : text) {
        if (c > 0x10FFFF || (c >= 0xD800 && c <= 0xDFFF)) {
            c = kReplacement;
        }
        if (c < 0x80) {
            put(c);
        } else if (c < 0x800) {
            put(0xC0U | (c >> 6U));
            put(0x80U | (c & 0x3FU));
        } else if (c < 0x10000) {
            put(0xE0U | (c >> 12U));
            put(0x80U | ((c >> 6U) & 0x3FU));
            put(0x80U | (c & 0x3FU));
        } else {
            put(0xF0U | (c >> 18U));
            put(0x80U | ((c >> 12U) & 0x3FU));
            put(0x80U | ((c >> 6U) & 0x3FU));
            put(0x80U | (c & 0x3FU));
        }
    }
    return out;
}

TextDirection paragraphDirection(std::u32string_view text) {
    for (const char32_t c : text) {
        const Direction d = directionOf(c);
        if (d == Direction::Rtl) {
            return TextDirection::Rtl;
        }
        if (d == Direction::Ltr) {
            return TextDirection::Ltr;
        }
    }
    return TextDirection::Ltr;
}

std::u32string toVisualOrder(std::u32string_view logical) {
    const std::size_t n = logical.size();
    const Direction paragraph = toDirection(paragraphDirection(logical));
    std::vector<Direction> dirs(n);
    std::ranges::transform(logical, dirs.begin(), directionOf);

    // Step 1: one separator between two digits is part of the number, as in
    // 1.5, 1,500 or 12:30. Without this, the dot would be a neutral. Inside
    // Hebrew it would turn RTL and cut the number in two, so "1.5" would
    // draw as "5.1". Two separators in a row ("1..5") do not join.
    for (std::size_t k = 1; k + 1 < n; ++k) {
        if (dirs[k - 1] == Direction::Number && dirs[k + 1] == Direction::Number &&
            isNumberSeparator(logical[k])) {
            dirs[k] = Direction::Number;
        }
    }

    // Step 2: a run of terminators that touches a number, before or after it,
    // is part of the number (Unicode rule W5). Without this, "50%" inside
    // Hebrew would draw as "%50". In "1,500 ₪" the space keeps the two
    // apart, so there the sign follows the text around it.
    // This must come after step 1, which joins a separator only between two
    // digits. If the signs counted as numbers already, the dash in "5%-10%"
    // would join too, and the two numbers would trade places.
    std::size_t t = 0;
    while (t < n) {
        if (!isNumberTerminator(logical[t])) {
            ++t;
            continue;
        }
        std::size_t end = t; // [t, end) is a run of terminators
        while (end < n && isNumberTerminator(logical[end])) {
            ++end;
        }
        const bool numberBefore = t > 0 && dirs[t - 1] == Direction::Number;
        const bool numberAfter = end < n && dirs[end] == Direction::Number;
        if (numberBefore || numberAfter) {
            std::fill(dirs.begin() + static_cast<std::ptrdiff_t>(t),
                      dirs.begin() + static_cast<std::ptrdiff_t>(end), Direction::Number);
        }
        t = end;
    }

    // Step 3: a number after a Latin letter belongs to the Latin text, as in
    // "Route 66". The start of the line counts as a letter of the paragraph
    // direction.
    Direction lastLetter = paragraph;
    for (Direction& d : dirs) {
        if (d == Direction::Rtl || d == Direction::Ltr) {
            lastLetter = d;
        } else if (d == Direction::Number && lastLetter == Direction::Ltr) {
            d = Direction::Ltr;
        }
    }

    // Step 4: a run of neutral characters takes the direction of the
    // characters on both sides, if they agree. Otherwise it takes the
    // paragraph direction. Past either end of the line, the paragraph
    // direction counts as the neighbor. So in "Main St." the final dot sits
    // between a Latin letter and the end of an LTR line: it stays LTR.
    // A number not taken by Latin text in step 3 counts as RTL here, as in
    // the Unicode rules.
    const auto asNeighbor = [](Direction d) { return d == Direction::Number ? Direction::Rtl : d; };
    std::size_t i = 0;
    while (i < n) {
        if (dirs[i] != Direction::Neutral) {
            ++i;
            continue;
        }
        std::size_t end = i; // [i, end) is a run of neutrals
        while (end < n && dirs[end] == Direction::Neutral) {
            ++end;
        }
        const Direction left = i > 0 ? asNeighbor(dirs[i - 1]) : paragraph;
        const Direction right = end < n ? asNeighbor(dirs[end]) : paragraph;
        std::fill(dirs.begin() + static_cast<std::ptrdiff_t>(i),
                  dirs.begin() + static_cast<std::ptrdiff_t>(end),
                  left == right ? left : paragraph);
        i = end;
    }

    // Step 5: give every character a level. Mirror brackets on odd (RTL)
    // levels: "(" in Hebrew text must be drawn as ")" once reversed. Drop
    // the direction marks: their work is done, and they have no glyph.
    std::u32string visual;
    std::vector<int> levels;
    visual.reserve(n);
    levels.reserve(n);
    for (std::size_t k = 0; k < n; ++k) {
        if (isDirectionMark(logical[k])) {
            continue;
        }
        const int level = levelOf(dirs[k], paragraph);
        visual.push_back(level % 2 == 1 ? mirrored(logical[k]) : logical[k]);
        levels.push_back(level);
    }

    // Step 6: reverse from the highest level down to level 1. Reversing the
    // level-2 islands first means the level-1 pass flips them back, so they
    // end up in their own left-to-right order.
    reverseRuns(visual, levels, 2);
    reverseRuns(visual, levels, 1);
    return visual;
}

std::string toVisualOrder(std::string_view logicalUtf8) {
    return encodeUtf8(toVisualOrder(decodeUtf8(logicalUtf8)));
}

} // namespace haganav::core
