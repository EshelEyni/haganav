#include "core/hud/status_panel.hpp"

#include "core/combat/health.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/text/bidi.hpp"
#include "core/world.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <span>
#include <string>
#include <string_view>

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
constexpr float kRowGap = 9.0F; // between the health bar and the ammo row

// The line at a weapon spot stays this far from the boxes in the corners.
constexpr float kSpotLineGap = 8.0F;

// What the buy key would say now. The two parameters are copies, not
// references. So this tries out the real rule, and the player pays nothing.
BuyAnswer tryToBuy(Wallet wallet, Weapon weapon) {
    return buyGunOrAmmo(wallet, weapon);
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

PlayerStatus playerStatus(const World& world) {
    // The buy key and the gun do nothing in the free camera, or while the
    // player lies on the ground.
    const bool inControl = world.playerHasControl();
    const Weapon& weapon = world.weapon();
    PlayerStatus status{
        .cash = formatCash(world.cash()),
        .litSegments = litHealthSegments(world.playerHealth().points),
        .aimMark = inControl && weapon.hasGun && !world.playerCar(),
    };
    if (weapon.hasGun) {
        status.ammo = std::to_string(weapon.ammo);
    }
    if (inControl && world.atWeaponSpot()) {
        status.spotLine = weaponSpotLine(world.wallet(), weapon);
    }
    return status;
}

StatusPanelLayout layoutStatusPanel(bool withAmmo) {
    constexpr float kRowLeft = kPanelLeft + kPadSide;
    constexpr float kRowWidth = kPanelWidth - (2.0F * kPadSide);
    constexpr auto kCount = static_cast<float>(kHealthSegments);
    constexpr float kSegmentWidth = (kRowWidth - ((kCount - 1.0F) * kSegmentGap)) / kCount;

    StatusPanelLayout layout;
    // From the bottom up, because the bottom edge stays where it is.
    float y = kPanelBottom - kPadBottom;
    if (withAmmo) {
        y -= kLabelHeight;
        layout.ammo = HudBox{.x = kRowLeft, .y = y, .width = kRowWidth, .height = kLabelHeight};
        y -= kRowGap;
    }
    y -= kBarHeight;
    float x = kRowLeft;
    for (HudBox& segment : layout.segments) {
        segment = {.x = x, .y = y, .width = kSegmentWidth, .height = kBarHeight};
        x += kSegmentWidth + kSegmentGap;
    }
    y -= kLabelGap + kLabelHeight;
    layout.healthLabel = {.x = kRowLeft, .y = y, .width = kRowWidth, .height = kLabelHeight};
    y -= kPadTop;
    layout.panel = {.x = kPanelLeft, .y = y, .width = kPanelWidth, .height = kPanelBottom - y};
    return layout;
}

HudBox placeSpotLine(float windowWidth, float lineWidth, std::span<const HudBox> corners) {
    HudBox line{.x = (windowWidth - lineWidth) / 2.0F,
                .y = kHudDesignHeight - kSpotLineRise - kSpotLineHeight,
                .width = lineWidth,
                .height = kSpotLineHeight};
    // The corner boxes stand on the bottom edge, as the line does. So only
    // left and right matter: a box that the line meets there is in its way.
    for (const HudBox& corner : corners) {
        const bool meets =
            line.x < corner.right() + kSpotLineGap && corner.x < line.right() + kSpotLineGap;
        if (meets) {
            line.y = std::min(line.y, corner.y - kSpotLineGap - line.height);
        }
    }
    return line;
}

} // namespace haganav::core
