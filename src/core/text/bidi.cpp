#include "core/text/bidi.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace haganav::core {

namespace {

constexpr char32_t kReplacement = 0xFFFD;

// The direction class of one character, simplified.
enum class Direction : std::uint8_t {
    Rtl,     // Hebrew letters
    Ltr,     // Latin letters and digits: keep left-to-right order
    Neutral, // spaces and punctuation: take the direction of their neighbors
};

bool isAsciiAlnum(char32_t c) {
    return (c >= U'0' && c <= U'9') || (c >= U'a' && c <= U'z') || (c >= U'A' && c <= U'Z');
}

Direction directionOf(char32_t c) {
    if (isRtlLetter(c)) {
        return Direction::Rtl;
    }
    if (isAsciiAlnum(c)) {
        return Direction::Ltr;
    }
    // Other letters above ASCII (Latin with accents, Cyrillic, ...) are LTR.
    // Below U+00C0 are mostly symbols and punctuation, so they are neutral.
    if (c >= 0x00C0 && c < 0x2000) {
        return Direction::Ltr;
    }
    return Direction::Neutral;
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

std::u32string toVisualOrderRtl(std::u32string_view logical) {
    const std::size_t n = logical.size();

    // Step 1: decide the direction of every character. A neutral character
    // is LTR only when the nearest strong characters on both sides are LTR.
    // Otherwise it follows the paragraph, which is RTL.
    std::vector<Direction> dirs(n);
    std::ranges::transform(logical, dirs.begin(), directionOf);
    std::vector<bool> ltr(n, false);
    for (std::size_t i = 0; i < n; ++i) {
        if (dirs[i] == Direction::Ltr) {
            ltr[i] = true;
        }
    }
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
        const bool leftLtr = i > 0 && dirs[i - 1] == Direction::Ltr;
        const bool rightLtr = end < n && dirs[end] == Direction::Ltr;
        if (leftLtr && rightLtr) {
            std::fill(ltr.begin() + static_cast<std::ptrdiff_t>(i),
                      ltr.begin() + static_cast<std::ptrdiff_t>(end), true);
        }
        i = end;
    }

    // Step 2: reverse the whole line. RTL text is now in visual order, but
    // each LTR run is backwards too.
    std::u32string visual(logical.rbegin(), logical.rend());
    std::vector<bool> visualLtr(ltr.rbegin(), ltr.rend());

    // Step 3: flip each LTR run back, and mirror brackets in RTL parts.
    i = 0;
    while (i < n) {
        if (!visualLtr[i]) {
            visual[i] = mirrored(visual[i]);
            ++i;
            continue;
        }
        std::size_t end = i;
        while (end < n && visualLtr[end]) {
            ++end;
        }
        std::reverse(visual.begin() + static_cast<std::ptrdiff_t>(i),
                     visual.begin() + static_cast<std::ptrdiff_t>(end));
        i = end;
    }
    return visual;
}

std::string toVisualOrderRtl(std::string_view logicalUtf8) {
    return encodeUtf8(toVisualOrderRtl(decodeUtf8(logicalUtf8)));
}

} // namespace haganav::core
