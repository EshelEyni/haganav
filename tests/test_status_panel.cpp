#include "core/car.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/fixed_timestep.hpp"
#include "core/hud/status_panel.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/police/orders.hpp"
#include "core/police/wanted.hpp"
#include "core/text/bidi.hpp"
#include "core/text/label_font.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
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

bool apart(const HudBox& a, const HudBox& b) {
    return a.right() < b.x || b.right() < a.x || a.bottom() < b.y || b.bottom() < a.y;
}

std::size_t countLit(const PlayerStatus& status) {
    const std::array<ChaseLight, kChaseLights> lights = chaseLights(status);
    return static_cast<std::size_t>(std::ranges::count_if(
        lights, [](const ChaseLight& light) { return light.brightness > 0.0F; }));
}

// Every mix of the rows that come and go.
std::vector<PanelRows> allRowMixes() {
    std::vector<PanelRows> mixes;
    for (const bool chase : {false, true}) {
        for (const bool armor : {false, true}) {
            for (const bool ammo : {false, true}) {
                mixes.push_back({.chase = chase, .armor = armor, .ammo = ammo});
            }
        }
    }
    return mixes;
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

TEST_CASE("below full armor, the second line sells armor for 150 shekels") {
    const std::string line = armorSpotLine(walletWith(kArmorPrice), Armor{});
    CHECK(line == "₪ 150-" + drawn(U"ב") + " " + drawn(U"מגן") + " " + drawn(U"אפוד") + " " +
                      drawn(U"לקניית") + " V " + drawn(U"לחצו"));
    CHECK(labelFontCanDraw(line));
    // One missing point is enough.
    CHECK(armorSpotLine(walletWith(kArmorPrice), Armor{.points = kMaxArmor - 1.0F}) == line);
}

TEST_CASE("with too little cash for armor, the second line says so and names the price") {
    const std::string line = armorSpotLine(walletWith(kArmorPrice - 1), Armor{.points = 40.0F});
    CHECK(line == "₪ 150 " + drawn(U"עולה") + " " + drawn(U"מגן") + " " + drawn(U"אפוד") + " :" +
                      drawn(U"מזומן") + " " + drawn(U"מספיק") + " " + drawn(U"אין"));
    CHECK(labelFontCanDraw(line));
}

TEST_CASE("with full armor, the second line says so, with cash or without") {
    const std::string full = drawn(U"מלא") + " " + drawn(U"כבר") + " " + drawn(U"השריון");
    const Armor armor{.points = kMaxArmor};
    CHECK(armorSpotLine(walletWith(kStartCash), armor) == full);
    CHECK(armorSpotLine(walletWith(0), armor) == full);
    CHECK(labelFontCanDraw(full));
}

TEST_CASE("as many chase lights are lit as the wanted level") {
    for (int level = 0; level <= kMaxLevel; ++level) {
        CAPTURE(level);
        World world;
        world.startWanted(level);
        const PlayerStatus status = playerStatus(world);
        CHECK(status.wantedLevel == level);
        CHECK(countLit(status) == static_cast<std::size_t>(level));

        const std::array<ChaseLight, kChaseLights> lights = chaseLights(status);
        for (std::size_t i = 0; i < lights.size(); ++i) {
            CAPTURE(i);
            // From the left. The first, third and fifth light are blue.
            CHECK((lights.at(i).brightness > 0.0F) == (i < static_cast<std::size_t>(level)));
            CHECK(lights.at(i).color == (i % 2 == 0 ? LightColor::Blue : LightColor::Red));
        }
    }
}

TEST_CASE("the chase row shows only while the player is wanted") {
    World world(sampleMap());
    const auto showsRow = [&world] {
        const PanelRows rows = panelRows(playerStatus(world));
        CHECK(layoutStatusPanel(rows).chase.has_value() == rows.chase);
        return rows.chase;
    };
    CHECK_FALSE(showsRow());

    // At level 0 the other rows may come, but never this one.
    world.giveWeapon(kAmmoPack);
    world.setArmor({.points = kMaxArmor});
    world.startWanted(0);
    CHECK_FALSE(showsRow());
    CHECK(countLit(playerStatus(world)) == 0);

    for (int level = 1; level <= kMaxLevel; ++level) {
        CAPTURE(level);
        world.startWanted(level);
        CHECK(showsRow());
    }
    // The police go on looking for a player who lies on the ground.
    world.setPlayerDownSteps(0);
    CHECK(showsRow());
}

TEST_CASE("the chase row goes away in the step in which the search ends") {
    World world;
    world.startWanted(1);
    Wanted nearlyOver = world.wanted();
    nearlyOver.policeArrived = true;
    nearlyOver.unseenSteps = atLevel(kHidingSteps, 1) - 2;
    world.setWanted(nearlyOver);

    world.update({});
    CHECK(panelRows(playerStatus(world)).chase);
    CHECK(countLit(playerStatus(world)) == 1);
    world.update({});
    CHECK(world.chasesEscaped() == 1);
    CHECK_FALSE(panelRows(playerStatus(world)).chase);
    CHECK(countLit(playerStatus(world)) == 0);
}

TEST_CASE("in a search the lit lights dim and brighten once a second") {
    CHECK(chaseBrightness(ChasePhase::Search, 0) == doctest::Approx(1.0F));
    CHECK(chaseBrightness(ChasePhase::Search, 15) == doctest::Approx(0.75F));
    CHECK(chaseBrightness(ChasePhase::Search, 30) == doctest::Approx(0.5F));
    CHECK(chaseBrightness(ChasePhase::Search, 45) == doctest::Approx(0.75F));
    CHECK(chaseBrightness(ChasePhase::Search, 60) == doctest::Approx(1.0F));

    // Two full seconds: never too dark, never too bright, and never a jump.
    // A year of play later it must still be the same.
    constexpr std::uint64_t kYear = std::uint64_t{365} * 24 * 3600 * kSimHz;
    for (std::uint64_t tick = 0; tick < 2 * kSimHz; ++tick) {
        CAPTURE(tick);
        const float now = chaseBrightness(ChasePhase::Search, tick);
        CHECK(now >= kChaseDimmest);
        CHECK(now <= 1.0F);
        CHECK(std::abs(chaseBrightness(ChasePhase::Search, tick + 1) - now) < 0.03F);
        CHECK(chaseBrightness(ChasePhase::Search, tick + kYear) == now);
        // In a chase they stay fully bright.
        CHECK(chaseBrightness(ChasePhase::Chase, tick) == 1.0F);
    }
}

TEST_CASE("the panel takes the brightness from the phase and the clock of the world") {
    World world;
    world.startWanted(3);
    REQUIRE(world.wanted().phase == ChasePhase::Search);
    for (int i = 0; i < kChasePulseSteps / 2; ++i) {
        world.update({});
    }
    const PlayerStatus search = playerStatus(world);
    CHECK(search.chaseBrightness == doctest::Approx(kChaseDimmest));
    CHECK(countLit(search) == 3); // still easy to count
    CHECK(chaseLights(search)[0].brightness == search.chaseBrightness);

    Wanted seen = world.wanted();
    seen.phase = ChasePhase::Chase;
    world.setWanted(seen);
    CHECK(playerStatus(world).chaseBrightness == 1.0F);
    CHECK(countLit(playerStatus(world)) == 3);
}

TEST_CASE("the labels of the panel can be drawn") {
    CHECK(toVisualOrder(kChaseLabel) == drawn(U"מרדף"));
    CHECK(labelFontCanDraw(toVisualOrder(kChaseLabel)));
    CHECK(toVisualOrder(kArmorLabel) == drawn(U"שריון"));
    CHECK(labelFontCanDraw(toVisualOrder(kArmorLabel)));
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

TEST_CASE("the armor row shows only with armor above 0") {
    World world(sampleMap());
    CHECK_FALSE(playerStatus(world).armorSegments);
    CHECK_FALSE(panelRows(playerStatus(world)).armor);

    world.setArmor({.points = 0.5F}); // nearly gone, but still there
    CHECK(playerStatus(world).armorSegments == 1);
    CHECK(panelRows(playerStatus(world)).armor);
    CHECK_FALSE(panelRows(playerStatus(world)).ammo);

    world.setArmor({.points = kMaxArmor});
    CHECK(playerStatus(world).armorSegments == kHealthSegments);
    CHECK(playerStatus(world).litSegments == kHealthSegments); // the health has its own bar

    world.giveWeapon(0);
    CHECK(panelRows(playerStatus(world)).armor);
    CHECK(panelRows(playerStatus(world)).ammo);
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

TEST_CASE("both lines show at a weapon spot, and follow what the player buys") {
    World world(sampleMap());
    REQUIRE_FALSE(world.weaponSpots().empty());
    const Vec2 spot = world.weaponSpots()[0];
    world.placePlayer({spot.x + kBuyReach + 0.1F, spot.y});
    CHECK_FALSE(playerStatus(world).spotLines);

    world.placePlayer(spot);
    std::optional<SpotLines> lines = playerStatus(world).spotLines;
    REQUIRE(lines);
    CHECK(lines->weapon == weaponSpotLine(walletWith(kStartCash), Weapon{}));
    CHECK(lines->armor == armorSpotLine(walletWith(kStartCash), Armor{}));
    // To show the lines is not to buy.
    CHECK(world.cash() == kStartCash);
    CHECK_FALSE(world.weapon().hasGun);
    CHECK(world.armor().points == 0.0F);

    // The armor leaves 50 shekels. So both lines change: the armor is full, and
    // the gun costs too much now.
    InputState buy;
    buy.buyArmor = true;
    world.update(buy);
    CHECK(playerStatus(world).cash == "₪ 50");
    lines = playerStatus(world).spotLines;
    REQUIRE(lines);
    CHECK(lines->weapon == weaponSpotLine(walletWith(50), Weapon{}));
    CHECK(lines->armor == armorSpotLine(walletWith(50), Armor{.points = kMaxArmor}));

    // The buy keys do nothing in these two, so the lines offer nothing.
    world.setFreeCamera(true);
    CHECK_FALSE(playerStatus(world).spotLines);
    world.setFreeCamera(false);
    world.setPlayerDownSteps(0);
    CHECK_FALSE(playerStatus(world).spotLines);
}

TEST_CASE("every part of the status panel is inside it, and none overlap") {
    for (const PanelRows rows : allRowMixes()) {
        CAPTURE(rows.chase);
        CAPTURE(rows.armor);
        CAPTURE(rows.ammo);
        const StatusPanelLayout layout = layoutStatusPanel(rows);
        REQUIRE(layout.chase.has_value() == rows.chase);
        REQUIRE(layout.armor.has_value() == rows.armor);
        REQUIRE(layout.ammo.has_value() == rows.ammo);

        // From top to bottom, but the segments of a bar are side by side.
        std::vector<HudBox> parts;
        const auto addBar = [&parts](const BarRow& row) {
            parts.push_back(row.label);
            parts.insert(parts.end(), row.segments.begin(), row.segments.end());
        };
        if (layout.chase) {
            parts.push_back(layout.chase->label);
            parts.insert(parts.end(), layout.chase->lights.begin(), layout.chase->lights.end());
        }
        addBar(layout.health);
        if (layout.armor) {
            addBar(*layout.armor);
        }
        if (layout.ammo) {
            parts.push_back(*layout.ammo);
        }
        for (std::size_t i = 0; i < parts.size(); ++i) {
            CAPTURE(i);
            CHECK(parts[i].width > 0.0F);
            CHECK(parts[i].height > 0.0F);
            CHECK(inside(parts[i], layout.panel));
            for (std::size_t k = i + 1; k < parts.size(); ++k) {
                CHECK(apart(parts[i], parts[k]));
                CHECK(parts[i].y <= parts[k].y); // so the rows are in the right order
            }
        }
    }
}

TEST_CASE("the chase lights are round, and stand in one row with even gaps") {
    const std::optional<ChaseRow> row = layoutStatusPanel({.chase = true}).chase;
    REQUIRE(row);
    const float step = row->lights[1].x - row->lights[0].x;
    CHECK(row->lights[0].x == row->label.x);
    for (std::size_t i = 0; i < row->lights.size(); ++i) {
        CAPTURE(i);
        const HudBox& light = row->lights.at(i);
        CHECK(light.width == light.height);
        CHECK(light.y == row->lights[0].y);
        CHECK(light.x == doctest::Approx(row->lights[0].x + (step * static_cast<float>(i))));
    }
}

TEST_CASE("each new row makes the panel grow upward, and the bottom edge stays") {
    const HudBox smallest = layoutStatusPanel({}).panel;
    CHECK(smallest.bottom() < kHudDesignHeight);
    for (const PanelRows rows : allRowMixes()) {
        CAPTURE(rows.chase);
        CAPTURE(rows.armor);
        CAPTURE(rows.ammo);
        const HudBox panel = layoutStatusPanel(rows).panel;
        CHECK(panel.x == smallest.x);
        CHECK(panel.width == smallest.width);
        CHECK(panel.bottom() == doctest::Approx(smallest.bottom()));
        if (!rows.chase) {
            CHECK(
                layoutStatusPanel({.chase = true, .armor = rows.armor, .ammo = rows.ammo}).panel.y <
                panel.y);
        }
        if (!rows.armor) {
            CHECK(
                layoutStatusPanel({.chase = rows.chase, .armor = true, .ammo = rows.ammo}).panel.y <
                panel.y);
        }
        if (!rows.ammo) {
            CHECK(layoutStatusPanel({.chase = rows.chase, .armor = rows.armor, .ammo = true})
                      .panel.y < panel.y);
        }
    }
}

TEST_CASE("the lines at a weapon spot keep clear of each other and of both bottom corners") {
    // A box for the minimap, in the right corner of a window this wide.
    const auto minimapIn = [](float windowWidth) {
        return HudBox{.x = windowWidth - 199.0F, .y = 601.0F, .width = 181.0F, .height = 181.0F};
    };
    // The widths of the two texts. Either line can be the longer one.
    for (const std::array<float, 2> widths : {std::array{330.0F, 250.0F}, {120.0F, 300.0F}}) {
        CAPTURE(widths[0]);
        // 800 x 1200 is 533 design pixels wide. Then the panel covers a part of both corners.
        for (const float windowWidth : {1280.0F, 1000.0F, 900.0F, 800.0F, 533.0F}) {
            CAPTURE(windowWidth);
            const HudBox minimap = minimapIn(windowWidth);
            for (const PanelRows rows : allRowMixes()) {
                CAPTURE(rows.chase);
                CAPTURE(rows.armor);
                CAPTURE(rows.ammo);
                const HudBox status = layoutStatusPanel(rows).panel;
                const SpotLinesLayout layout =
                    placeSpotLines(windowWidth, widths, std::array{status, minimap});
                CHECK(apart(layout.panel, status));
                CHECK(apart(layout.panel, minimap));
                CHECK(layout.panel.y > kHudDesignHeight / 2.0F); // still in the lower half
                // The map credit is in the lowest kSpotLinesRise pixels.
                CHECK(layout.panel.bottom() <= kHudDesignHeight - kSpotLinesRise + 0.001F);

                CHECK(layout.lines[0].bottom() < layout.lines[1].y);
                for (std::size_t i = 0; i < layout.lines.size(); ++i) {
                    CAPTURE(i);
                    CHECK(inside(layout.lines.at(i), layout.panel));
                    CHECK(layout.lines.at(i).width == widths.at(i));
                    CHECK(layout.lines.at(i).height == kSpotLineHeight);
                    CHECK(layout.lines.at(i).x ==
                          doctest::Approx((windowWidth - widths.at(i)) / 2.0F));
                }
            }
        }
    }
}

TEST_CASE("the lines at a weapon spot go no higher than they must") {
    constexpr std::array<float, 2> kWidths{330.0F, 250.0F};
    const HudBox status = layoutStatusPanel({.armor = true, .ammo = true}).panel;
    // The normal window, 1280 x 800. There is room beside the status panel.
    const HudBox wide = placeSpotLines(1280.0F, kWidths, std::array{status}).panel;
    CHECK(wide.bottom() == doctest::Approx(kHudDesignHeight - kSpotLinesRise));
    // A narrow one: just above the status panel.
    const HudBox narrow = placeSpotLines(900.0F, kWidths, std::array{status}).panel;
    CHECK(narrow.bottom() < status.y);
    CHECK(narrow.bottom() > status.y - 20.0F);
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
