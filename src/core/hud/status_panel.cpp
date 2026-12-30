#include "core/hud/status_panel.hpp"

#include "core/combat/health.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/police/orders.hpp"
#include "core/text/bidi.hpp"
#include "core/world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace haganav::core {

namespace {

// The panel, from the art doc's mockup.
constexpr float kPanelLeft = 20.0F;
constexpr float kPanelBottom = kHudDesignHeight - 20.0F;
constexpr float kPanelWidth = 300.0F; // as wide as the street plate's panel
constexpr float kPadSide = 14.0F;     // between the panel's edge and its rows
constexpr float kPadTop = 9.0F;
constexpr float kPadBottom = 12.0F;
constexpr float kLabelHeight = 14.0F;
constexpr float kLabelGap = 4.0F; // between the label and its bar
constexpr float kBarHeight = 16.0F;
constexpr float kSegmentGap = 3.0F;
constexpr float kRowGap = 9.0F;     // between two rows
constexpr float kLightSize = 24.0F; // the dark socket of a chase light
constexpr float kLightGap = 6.0F;   // between two sockets
constexpr float kRowLeft = kPanelLeft + kPadSide;
constexpr float kRowWidth = kPanelWidth - (2.0F * kPadSide);
constexpr float kBarRowHeight = kLabelHeight + kLabelGap + kBarHeight;
constexpr float kChaseRowHeight = kLabelHeight + kLabelGap + kLightSize;

// The panel with the lines at a weapon spot.
constexpr float kSpotPadSide = 14.0F;  // between the panel's edge and the longer line
constexpr float kSpotPadTop = 6.0F;    // above the first line and under the second
constexpr float kSpotLineGap = 7.0F;   // between the two lines
constexpr float kSpotCornerGap = 8.0F; // between the panel and the boxes in the corners

// litHealthSegments() counts the armor too, so both must have the same maximum.
static_assert(kMaxArmor == kMaxHealth);

// What the buy key would say now. The two parameters are copies, not
// references. So this tries out the real rule, and the player pays nothing.
BuyAnswer tryToBuy(Wallet wallet, Weapon weapon) {
    return buyGunOrAmmo(wallet, weapon);
}

// The same for the armor key.
ArmorAnswer tryToBuyArmor(Wallet wallet, Armor armor) {
    return buyArmor(wallet, armor);
}

// A label and its bar, with the top edge at `y`.
BarRow barRowAt(float y) {
    constexpr auto kCount = static_cast<float>(kHealthSegments);
    constexpr float kSegmentWidth = (kRowWidth - ((kCount - 1.0F) * kSegmentGap)) / kCount;

    BarRow row;
    row.label = {.x = kRowLeft, .y = y, .width = kRowWidth, .height = kLabelHeight};
    float x = kRowLeft;
    for (HudBox& segment : row.segments) {
        segment = {.x = x,
                   .y = y + kLabelHeight + kLabelGap,
                   .width = kSegmentWidth,
                   .height = kBarHeight};
        x += kSegmentWidth + kSegmentGap;
    }
    return row;
}

// The chase label and its lights, with the top edge at `y`.
ChaseRow chaseRowAt(float y) {
    ChaseRow row;
    row.label = {.x = kRowLeft, .y = y, .width = kRowWidth, .height = kLabelHeight};
    float x = kRowLeft;
    for (HudBox& light : row.lights) {
        light = {
            .x = x, .y = y + kLabelHeight + kLabelGap, .width = kLightSize, .height = kLightSize};
        x += kLightSize + kLightGap;
    }
    return row;
}

} // namespace

std::size_t litHealthSegments(float points) {
    // Written as "not above 0", so NaN gives an empty bar too.
    if (!(points > 0.0F)) {
        return 0;
    }
    const float part = std::min(points / kMaxHealth, 1.0F);
    return static_cast<std::size_t>(std::ceil(part * static_cast<float>(kHealthSegments)));
}

float chaseBrightness(ChasePhase phase, std::uint64_t tick) {
    if (phase != ChasePhase::Search) {
        return 1.0F;
    }
    // Take the rest of the division first, while the number is whole. A float
    // cannot hold a big tick exactly, so the pulse would get jumpy after hours.
    const auto step = static_cast<float>(tick % kChasePulseSteps);
    const float angle = 2.0F * std::numbers::pi_v<float> * step / kChasePulseSteps;
    // The cosine runs from 1 down to -1 and back. This moves it to 1 down to
    // kChaseDimmest and back.
    constexpr float kMiddle = (1.0F + kChaseDimmest) / 2.0F;
    return kMiddle + ((1.0F - kMiddle) * std::cos(angle));
}

std::string weaponSpotLine(const Wallet& wallet, const Weapon& weapon) {
    const int price = weapon.hasGun ? kAmmoPrice : kGunPrice;
    const std::string cost = formatPriceInHebrew(price);
    std::string line;
    switch (tryToBuy(wallet, weapon)) {
    case BuyAnswer::Bought:
        // "Press B to buy a submachine gun and 60 bullets for 100 shekels".
        // A Hebrew word must stand between the B and the first number.
        // Otherwise the number would join the Latin letter (see bidi.cpp).
        line = weapon.hasGun
                   ? std::format("לחצו B לקניית {} כדורים ב-{}", kAmmoPack, cost)
                   : std::format("לחצו B לקניית תת-מקלע ו-{} כדורים ב-{}", kAmmoPack, cost);
        break;
    case BuyAnswer::TooLittleCash:
        // "Not enough cash: a submachine gun costs 100 shekels".
        line = weapon.hasGun ? std::format("אין מספיק מזומן: {} כדורים עולים {}", kAmmoPack, cost)
                             : std::format("אין מספיק מזומן: תת-מקלע עולה {}", cost);
        break;
    case BuyAnswer::AmmoFull:
        // "No room for 60 more bullets". The player may have a few less than
        // kMaxAmmo, because only a whole pack is sold.
        line = std::format("אין מקום לעוד {} כדורים", kAmmoPack);
        break;
    }
    return toVisualOrder(std::string_view(line));
}

std::string armorSpotLine(const Wallet& wallet, const Armor& armor) {
    const std::string cost = formatPriceInHebrew(kArmorPrice);
    std::string line;
    switch (tryToBuyArmor(wallet, armor)) {
    case ArmorAnswer::Bought:
        // "Press V to buy a protective vest for 150 shekels". Hebrew words
        // stand between the V and the number, as in weaponSpotLine().
        line = std::format("לחצו V לקניית אפוד מגן ב-{}", cost);
        break;
    case ArmorAnswer::TooLittleCash:
        // "Not enough cash: a protective vest costs 150 shekels".
        line = std::format("אין מספיק מזומן: אפוד מגן עולה {}", cost);
        break;
    case ArmorAnswer::ArmorFull:
        line = "השריון כבר מלא"; // "The armor is already full"
        break;
    }
    return toVisualOrder(std::string_view(line));
}

PlayerStatus playerStatus(const World& world) {
    // The buy keys and the gun do nothing in the free camera, or while the
    // player lies on the ground.
    const bool inControl = world.playerHasControl();
    const Weapon& weapon = world.weapon();
    PlayerStatus status{
        .cash = formatCash(world.cash()),
        .wantedLevel = world.wanted().level(),
        .chaseBrightness = chaseBrightness(world.wanted().phase, world.tick()),
        .litSegments = litHealthSegments(world.playerHealth().points),
        .aimMark = inControl && weapon.hasGun && !world.playerCar(),
    };
    if (world.armor().points > 0.0F) {
        status.armorSegments = litHealthSegments(world.armor().points);
    }
    if (weapon.hasGun) {
        status.ammo = std::to_string(weapon.ammo);
    }
    if (inControl && world.atWeaponSpot()) {
        status.spotLines = SpotLines{.weapon = weaponSpotLine(world.wallet(), weapon),
                                     .armor = armorSpotLine(world.wallet(), world.armor())};
    }
    return status;
}

std::array<ChaseLight, kChaseLights> chaseLights(const PlayerStatus& status) {
    std::array<ChaseLight, kChaseLights> lights;
    for (std::size_t i = 0; i < lights.size(); ++i) {
        const bool lit = std::cmp_less(i, status.wantedLevel);
        lights.at(i) = {.color = i % 2 == 0 ? LightColor::Blue : LightColor::Red,
                        .brightness = lit ? status.chaseBrightness : 0.0F};
    }
    return lights;
}

PanelRows panelRows(const PlayerStatus& status) {
    return {.chase = status.wantedLevel > 0,
            .armor = status.armorSegments.has_value(),
            .ammo = status.ammo.has_value()};
}

StatusPanelLayout layoutStatusPanel(PanelRows rows) {
    StatusPanelLayout layout;
    // From the bottom up, because the bottom edge stays where it is. `y` is the
    // top edge of the row that was placed last.
    float y = kPanelBottom - kPadBottom;
    if (rows.ammo) {
        y -= kLabelHeight;
        layout.ammo = HudBox{.x = kRowLeft, .y = y, .width = kRowWidth, .height = kLabelHeight};
        y -= kRowGap;
    }
    if (rows.armor) {
        y -= kBarRowHeight;
        layout.armor = barRowAt(y);
        y -= kRowGap;
    }
    y -= kBarRowHeight;
    layout.health = barRowAt(y);
    if (rows.chase) {
        y -= kRowGap + kChaseRowHeight;
        layout.chase = chaseRowAt(y);
    }
    y -= kPadTop;
    layout.panel = {.x = kPanelLeft, .y = y, .width = kPanelWidth, .height = kPanelBottom - y};
    return layout;
}

SpotLinesLayout placeSpotLines(float windowWidth, std::array<float, 2> textWidths,
                               std::span<const HudBox> corners) {
    const float middle = windowWidth / 2.0F;
    const float width = std::max(textWidths[0], textWidths[1]) + (2.0F * kSpotPadSide);
    constexpr float kHeight = (2.0F * (kSpotPadTop + kSpotLineHeight)) + kSpotLineGap;
    HudBox panel{.x = middle - (width / 2.0F),
                 .y = kHudDesignHeight - kSpotLinesRise - kHeight,
                 .width = width,
                 .height = kHeight};
    // The corner boxes stand on the bottom edge, as this panel does. So only
    // left and right matter: a box that the panel meets there is in its way.
    for (const HudBox& corner : corners) {
        const bool meets =
            panel.x < corner.right() + kSpotCornerGap && corner.x < panel.right() + kSpotCornerGap;
        if (meets) {
            panel.y = std::min(panel.y, corner.y - kSpotCornerGap - panel.height);
        }
    }

    const auto lineAt = [middle](float y, float textWidth) {
        return HudBox{.x = middle - (textWidth / 2.0F),
                      .y = y,
                      .width = textWidth,
                      .height = kSpotLineHeight};
    };
    const float first = panel.y + kSpotPadTop;
    const float second = first + kSpotLineHeight + kSpotLineGap;
    return {.panel = panel, .lines = {lineAt(first, textWidths[0]), lineAt(second, textWidths[1])}};
}

} // namespace haganav::core
