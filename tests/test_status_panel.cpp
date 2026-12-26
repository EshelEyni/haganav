#include "core/car.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/hud/status_panel.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/text/bidi.hpp"
#include "core/text/label_font.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

using namespace haganav::core;

namespace {

CityMap sampleMap() {
    const MapLoadResult result =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE_MESSAGE(result.map, result.error);
    return *result.map;
}

// A Hebrew word as it is drawn from left to right: the last letter comes first.
// The expected lines below are put together from such words, in the order they
// have on screen. So the source shows them the same in every editor.
std::string drawn(std::u32string_view word) {
    return encodeUtf8(std::u32string(word.rbegin(), word.rend()));
}

Wallet walletWith(int cash) {
    return Wallet{.startCash = cash};
}

bool inside(const HudBox& inner, const HudBox& outer) {
    return inner.x >= outer.x && inner.y >= outer.y && inner.right() <= outer.right() + 0.001F &&
           inner.bottom() <= outer.bottom() + 0.001F;
}

} // namespace

TEST_CASE("the health bar rounds up, so a living player always sees a lit segment") {
    CHECK(litHealthSegments(0.0F) == 0);
    CHECK(litHealthSegments(0.01F) == 1);
    CHECK(litHealthSegments(1.0F) == 1);
    CHECK(litHealthSegments(50.0F) == 6);
    CHECK(litHealthSegments(51.0F) == 7);
    CHECK(litHealthSegments(99.0F) == 12);
    CHECK(litHealthSegments(kMaxHealth) == 12);
    // Each segment is worth a twelfth, so three quarters light nine.
    CHECK(litHealthSegments(75.0F) == 9);
}

TEST_CASE("broken health never lights a segment that is not there") {
    CHECK(litHealthSegments(-5.0F) == 0);
    CHECK(litHealthSegments(std::numeric_limits<float>::quiet_NaN()) == 0);
    CHECK(litHealthSegments(1000.0F) == kHealthSegments);
    CHECK(litHealthSegments(std::numeric_limits<float>::infinity()) == kHealthSegments);
}

TEST_CASE("without a gun, the spot sells the gun with 60 shots for 100 shekels") {
    const std::string line = weaponSpotLine(walletWith(kGunPrice), Weapon{});
    CHECK(line == "₪ 100-" + drawn(U"ב") + " " + drawn(U"כדורים") + " 60-" + drawn(U"ו") + " " +
                      drawn(U"מקלע") + "-" + drawn(U"תת") + " " + drawn(U"לקניית") + " B " +
                      drawn(U"לחצו"));
    CHECK(labelFontCanDraw(line));
}

TEST_CASE("with a gun, the spot sells 60 shots for 40 shekels") {
    const std::string line =
        weaponSpotLine(walletWith(kAmmoPrice), Weapon{.hasGun = true, .ammo = 0});
    CHECK(line == "₪ 40-" + drawn(U"ב") + " " + drawn(U"כדורים") + " 60 " + drawn(U"לקניית") +
                      " B " + drawn(U"לחצו"));
    CHECK(labelFontCanDraw(line));
}

TEST_CASE("with too little cash, the line says so and names the price") {
    const std::string notEnough =
        ":" + drawn(U"מזומן") + " " + drawn(U"מספיק") + " " + drawn(U"אין");
    const std::string gun = weaponSpotLine(walletWith(kGunPrice - 1), Weapon{});
    CHECK(gun ==
          "₪ 100 " + drawn(U"עולה") + " " + drawn(U"מקלע") + "-" + drawn(U"תת") + " " + notEnough);
    CHECK(labelFontCanDraw(gun));

    const std::string ammo =
        weaponSpotLine(walletWith(kAmmoPrice - 1), Weapon{.hasGun = true, .ammo = 5});
    CHECK(ammo == "₪ 40 " + drawn(U"עולים") + " " + drawn(U"כדורים") + " 60 " + notEnough);
    CHECK(labelFontCanDraw(ammo));
}

TEST_CASE("when a pack does not fit, the line says so, with cash or without") {
    const std::string full =
        drawn(U"כדורים") + " 60 " + drawn(U"לעוד") + " " + drawn(U"מקום") + " " + drawn(U"אין");
    const Weapon oneTooMany{.hasGun = true, .ammo = kMaxAmmo - kAmmoPack + 1};
    CHECK(weaponSpotLine(walletWith(kStartCash), oneTooMany) == full);
    CHECK(weaponSpotLine(walletWith(0), oneTooMany) == full);
    CHECK(labelFontCanDraw(full));
    const Weapon justFits{.hasGun = true, .ammo = kMaxAmmo - kAmmoPack};
    CHECK_FALSE(weaponSpotLine(walletWith(kStartCash), justFits) == full);
}

TEST_CASE("the labels of the panel can be drawn") {
    CHECK(toVisualOrder(kHealthLabel) == drawn(U"חיים"));
    CHECK(toVisualOrder(kAmmoLabel) == drawn(U"תחמושת"));
    CHECK(labelFontCanDraw(toVisualOrder(kHealthLabel)));
    CHECK(labelFontCanDraw(toVisualOrder(kAmmoLabel)));
}

TEST_CASE("the ammo row and the aim mark come with the gun") {
    World world(sampleMap());
    const PlayerStatus before = playerStatus(world);
    CHECK(before.cash == "₪ 200");
    CHECK(before.litSegments == kHealthSegments);
    CHECK_FALSE(before.ammo);
    CHECK_FALSE(before.aimMark);

    world.giveWeapon(0); // a gun with no shots still has its row
    world.setPlayerHealth({.points = 1.0F});
    const PlayerStatus after = playerStatus(world);
    CHECK(after.ammo == "0");
    CHECK(after.aimMark);
    CHECK(after.litSegments == 1);
}

TEST_CASE("the aim mark hides where the gun cannot fire") {
    World world;
    world.giveWeapon(kAmmoPack);
    REQUIRE(playerStatus(world).aimMark);

    SUBCASE("in the free camera") {
        world.setFreeCamera(true);
    }
    SUBCASE("while the player lies on the ground") {
        world.setPlayerDownSteps(0);
    }
    SUBCASE("in a car") {
        const Vec2 car = world.carPosition(0);
        world.placeCar(0, car, 0.0F);
        world.placePlayer({car.x, car.y + kCarHalfSize.y + 0.6F});
        InputState press;
        press.enterExit = true;
        world.update(press);
        REQUIRE(world.playerCar());
    }
    CHECK_FALSE(playerStatus(world).aimMark);
    CHECK(playerStatus(world).ammo == "60"); // the gun is still theirs
}

TEST_CASE("the line shows at a weapon spot, and follows what the player buys") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    const Vec2 spot = world.weaponSpots()[0];
    world.placePlayer({spot.x + kBuyReach + 0.1F, spot.y});
    CHECK_FALSE(playerStatus(world).spotLine);

    world.placePlayer(spot);
    CHECK(playerStatus(world).spotLine == weaponSpotLine(walletWith(kStartCash), Weapon{}));
    // To show the line is not to buy.
    CHECK(world.cash() == kStartCash);
    CHECK_FALSE(world.weapon().hasGun);

    InputState buy;
    buy.buy = true;
    world.update(buy);
    CHECK(playerStatus(world).cash == "₪ 100");
    CHECK(playerStatus(world).spotLine == weaponSpotLine(walletWith(100), world.weapon()));

    // The buy key does nothing in these two, so the line offers nothing.
    world.setFreeCamera(true);
    CHECK_FALSE(playerStatus(world).spotLine);
    world.setFreeCamera(false);
    world.setPlayerDownSteps(0);
    CHECK_FALSE(playerStatus(world).spotLine);
}

TEST_CASE("every part of the status panel is inside it, and none overlap") {
    for (const bool withAmmo : {false, true}) {
        CAPTURE(withAmmo);
        const StatusPanelLayout layout = layoutStatusPanel(withAmmo);
        std::vector<HudBox> parts(layout.segments.begin(), layout.segments.end());
        parts.push_back(layout.healthLabel);
        REQUIRE(layout.ammo.has_value() == withAmmo);
        if (layout.ammo) {
            parts.push_back(*layout.ammo);
        }
        for (std::size_t i = 0; i < parts.size(); ++i) {
            CAPTURE(i);
            CHECK(parts[i].width > 0.0F);
            CHECK(inside(parts[i], layout.panel));
            for (std::size_t k = i + 1; k < parts.size(); ++k) {
                const bool apart = parts[i].right() < parts[k].x || parts[k].right() < parts[i].x ||
                                   parts[i].bottom() < parts[k].y || parts[k].bottom() < parts[i].y;
                CHECK(apart);
            }
        }
    }
}

TEST_CASE("the ammo row goes under the health bar, and the panel grows upward") {
    const StatusPanelLayout without = layoutStatusPanel(false);
    const StatusPanelLayout with = layoutStatusPanel(true);
    REQUIRE(with.ammo);
    CHECK(with.ammo->y > with.segments[0].bottom());
    CHECK(with.panel.bottom() == doctest::Approx(without.panel.bottom()));
    CHECK(with.panel.bottom() < kHudDesignHeight);
    CHECK(with.panel.y < without.panel.y);
}

TEST_CASE("the line at a weapon spot keeps clear of both bottom corners") {
    constexpr float kLineWidth = 330.0F;
    const HudBox panel = layoutStatusPanel(true).panel;
    // A box for the minimap, in the right corner of a window this wide.
    const auto minimapIn = [](float windowWidth) {
        return HudBox{.x = windowWidth - 199.0F, .y = 601.0F, .width = 181.0F, .height = 181.0F};
    };
    const auto apart = [](const HudBox& a, const HudBox& b) {
        return a.right() < b.x || b.right() < a.x || a.bottom() < b.y || b.bottom() < a.y;
    };
    // The normal window, 1280 x 800. The line is at the bottom, above the credit.
    const HudBox normal = placeSpotLine(1280.0F, kLineWidth, std::array{panel, minimapIn(1280.0F)});
    CHECK(normal.x == doctest::Approx((1280.0F - kLineWidth) / 2.0F));
    CHECK(normal.bottom() == doctest::Approx(kHudDesignHeight - kSpotLineRise));

    // 800 x 1200 is 533 design pixels wide. Then it covers a part of both.
    for (const float windowWidth : {1280.0F, 1000.0F, 900.0F, 800.0F, 533.0F}) {
        CAPTURE(windowWidth);
        const HudBox minimap = minimapIn(windowWidth);
        const HudBox line = placeSpotLine(windowWidth, kLineWidth, std::array{panel, minimap});
        CHECK(line.width == kLineWidth);
        CHECK(line.height == kSpotLineHeight);
        CHECK(line.x == doctest::Approx((windowWidth - kLineWidth) / 2.0F));
        CHECK(apart(line, panel));
        CHECK(apart(line, minimap));
        CHECK(line.y > kHudDesignHeight / 2.0F); // still in the lower half
    }
    // It goes no higher than it must: above the panel alone, if it only meets that.
    const HudBox abovePanel = placeSpotLine(900.0F, kLineWidth, std::array{panel});
    CHECK(abovePanel.bottom() < panel.y);
    CHECK(abovePanel.bottom() > panel.y - 20.0F);
}

TEST_CASE("the big cash font has every character of every amount") {
    const std::vector<char32_t> font = cashFontCodepoints();
    CHECK(std::ranges::is_sorted(font));
    CHECK(std::ranges::adjacent_find(font) == font.end());
    for (const int amount : {0, 1234567890, -1000, std::numeric_limits<int>::max()}) {
        const std::string text = formatCash(amount);
        CAPTURE(text);
        for (const char32_t c : decodeUtf8(text)) {
            CHECK(std::ranges::binary_search(font, c));
        }
        CHECK(labelFontCanDraw(text));
    }
}
