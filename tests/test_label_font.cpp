#include "core/map/city_map.hpp"
#include "core/text/bidi.hpp"
#include "core/text/label_font.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <filesystem>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

bool hasCodepoint(const std::vector<char32_t>& list, char32_t c) {
    return std::ranges::binary_search(list, c);
}

} // namespace

TEST_CASE("the label font list is sorted, has no repeats, and has 151 entries") {
    const std::vector<char32_t> list = labelFontCodepoints();
    CHECK(std::ranges::is_sorted(list));
    CHECK(std::ranges::adjacent_find(list) == list.end());
    // raylib found 150 of these in DejaVuSans.ttf before this list was
    // trimmed. Now we ask for exactly those 150, and the shekel sign.
    CHECK(list.size() == 151);
}

TEST_CASE("the label font list has the characters street names use") {
    const std::vector<char32_t> list = labelFontCodepoints();
    CHECK(hasCodepoint(list, U'A'));
    CHECK(hasCodepoint(list, U'\''));
    CHECK(hasCodepoint(list, U'"'));
    CHECK(hasCodepoint(list, 0x00A9)); // ©
    CHECK(hasCodepoint(list, 0x05D0)); // alef
    CHECK(hasCodepoint(list, 0x05EA)); // tav
    CHECK(hasCodepoint(list, 0x05BE)); // maqaf ־
    CHECK(hasCodepoint(list, 0x05F3)); // geresh ׳
    CHECK(hasCodepoint(list, 0x05F4)); // gershayim ״
    CHECK(hasCodepoint(list, 0x20AA)); // the shekel sign ₪
}

TEST_CASE("the label font list skips what DejaVu Sans cannot draw") {
    const std::vector<char32_t> list = labelFontCodepoints();
    CHECK_FALSE(hasCodepoint(list, 0x05C4)); // upper dot
    CHECK_FALSE(hasCodepoint(list, 0x05C5)); // lower dot
    CHECK_FALSE(hasCodepoint(list, 0x05C8)); // a gap: no character here
    CHECK_FALSE(hasCodepoint(list, 0x05EB)); // a gap: no character here
    CHECK_FALSE(hasCodepoint(list, 0x05EF)); // yod triangle
}

TEST_CASE("labelFontCanDraw accepts Hebrew with a geresh and rejects other scripts") {
    CHECK(labelFontCanDraw(encodeUtf8(U"ז׳בוטינסקי")));
    CHECK(labelFontCanDraw("Map data \xC2\xA9 OpenStreetMap contributors, ODbL"));
    CHECK(labelFontCanDraw(""));
    CHECK_FALSE(labelFontCanDraw(encodeUtf8(U"دوار"))); // Arabic
    CHECK_FALSE(labelFontCanDraw("\xFF"));              // broken UTF-8
}

// The real city: every Hebrew street name must draw with no "?" marks.
// A name with no Hebrew letter at all (one road is named only in Arabic) is
// not drawn, so it is left out here.
// This test is skipped by default, like the other whole-city tests. Loading
// the big map file takes about 3 s in a debug build, and the suite must stay
// fast. Run it after the map file changes:
//   haganav_tests --no-skip --test-case="*Rosh HaAyin*"
TEST_CASE("every Hebrew street name in Rosh HaAyin draws with the label font" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    int checked = 0;
    for (const Road& road : loaded.map->roads) {
        const std::u32string name = decodeUtf8(road.nameHe);
        if (std::ranges::none_of(name, isRtlLetter)) {
            continue;
        }
        const std::string drawn = toVisualOrder(road.nameHe);
        CHECK_MESSAGE(labelFontCanDraw(drawn), "street name: " << road.nameHe);
        ++checked;
    }
    // The map has hundreds of named road pieces. Guard against a test that
    // silently checks nothing.
    CHECK(checked > 100);
}
