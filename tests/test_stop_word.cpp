#include "core/map/stop_word.hpp"
#include "core/map/triangulate.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cstddef>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

float meanX(const std::vector<Vec2>& outline) {
    float sum = 0.0F;
    for (const Vec2 p : outline) {
        sum += p.x;
    }
    return sum / static_cast<float>(outline.size());
}

float lowestY(const std::vector<Vec2>& outline) {
    return std::ranges::min(outline, {}, &Vec2::y).y;
}

} // namespace

TEST_CASE("the stop word is in visual order: resh, vav, tsadi, ayin from left to right") {
    // Typed (logical) order is ayin, tsadi, vav, resh. Hebrew reads right to
    // left, so the first letter typed is the last one from the left.
    CHECK(stopWordVisualOrder() == std::u32string{U'ר', U'ו', U'צ', U'ע'});
}

TEST_CASE("the stop word fills its box, one counter-clockwise outline per letter") {
    constexpr float kWidth = 2.4F;
    constexpr float kLength = 1.6F;
    const std::vector<std::vector<Vec2>> letters = stopWordOutlines(kWidth, kLength);
    REQUIRE(letters.size() == 4);

    float left = 1e9F;
    float right = -1e9F;
    float top = -1e9F;
    for (const std::vector<Vec2>& letter : letters) {
        CHECK(letter.size() >= 4);
        CHECK(signedArea2(letter) > 0.0F); // counter-clockwise: faces up on the ground
        for (const Vec2 p : letter) {
            left = std::min(left, p.x);
            right = std::max(right, p.x);
            top = std::max(top, p.y);
        }
    }
    CHECK(left == doctest::Approx(-kWidth / 2.0F));
    CHECK(right == doctest::Approx(kWidth / 2.0F));
    CHECK(top == doctest::Approx(kLength / 2.0F)); // the tops of the letters
}

TEST_CASE("the letters run left to right, and ayin is on the right") {
    const std::vector<std::vector<Vec2>> letters = stopWordOutlines(2.4F, 1.6F);
    REQUIRE(letters.size() == 4);
    for (std::size_t i = 1; i < letters.size(); ++i) {
        CHECK(meanX(letters[i - 1]) < meanX(letters[i]));
    }
    // Ayin is the only letter with a tail below the line. It must be the
    // rightmost one, where a reader of Hebrew starts.
    CHECK(lowestY(letters[3]) < -0.8F);
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(lowestY(letters[i]) == doctest::Approx(-0.8F));
    }
}
