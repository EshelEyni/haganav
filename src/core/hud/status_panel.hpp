#pragma once

// What the HUD says about the player (#352): the cash, the health, the ammo,
// and what a weapon spot sells. The game layer (src/game/hud.cpp) only draws
// what these functions work out.
//
// Every place and size here is in "design pixels": pixels on a window that is
// kHudDesignHeight tall. The game layer scales them to the real window.

#include "core/combat/cash.hpp"
#include "core/combat/weapon.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace haganav::core {

// A forward declaration: "there is a class World". A reference needs no more
// than that, so this header does not pull in all of world.hpp.
class World;

// The HUD sizes in docs/art-direction.md are pixels on a window this tall.
inline constexpr float kHudDesignHeight = 800.0F;

// --- What to show -----------------------------------------------------------------

inline constexpr std::size_t kHealthSegments = 12;

// How many of the kHealthSegments are lit. It rounds up. So a player who still
// has a little health always sees at least one lit segment, and only a player
// with none sees an empty bar. NaN gives 0.
[[nodiscard]] std::size_t litHealthSegments(float points);

// The line at a weapon spot, in visual order, ready to draw. It says what the
// buy key buys now and what that costs. If the player cannot buy it, the line
// says why.
[[nodiscard]] std::string weaponSpotLine(const Wallet& wallet, const Weapon& weapon);

// The labels in the status panel, in logical order (see bidi.hpp).
inline constexpr std::string_view kHealthLabel = "חיים";
inline constexpr std::string_view kAmmoLabel = "תחמושת";

// Everything the HUD shows about the player, for one drawn frame.
struct PlayerStatus {
    std::string cash; // "₪ 12,480"
    std::size_t litSegments = 0;
    std::optional<std::string> ammo;     // the shots left, only with a gun
    std::optional<std::string> spotLine; // only where the buy key works
    // The mark at the cursor shows only while the gun can fire there: the
    // player is on foot, has a gun, and is in control.
    bool aimMark = false;
};

[[nodiscard]] PlayerStatus playerStatus(const World& world);

// --- Where to show it -------------------------------------------------------------

struct HudBox {
    float x = 0.0F; // the left edge
    float y = 0.0F; // the top edge
    float width = 0.0F;
    float height = 0.0F;

    [[nodiscard]] float right() const { return x + width; }
    [[nodiscard]] float bottom() const { return y + height; }
};

// The status panel at the bottom left. A label starts at the left edge of its
// box, and the ammo count ends at the right edge of `ammo`.
struct StatusPanelLayout {
    HudBox panel;
    HudBox healthLabel;
    std::array<HudBox, kHealthSegments> segments;
    std::optional<HudBox> ammo;
};

// The bottom edge of the panel never moves. Rows are added on top, so the
// panel grows upward. The chase lights of M7 will go above the health bar.
[[nodiscard]] StatusPanelLayout layoutStatusPanel(bool withAmmo);

// The line at a weapon spot is this tall. Its box ends kSpotLineRise above the
// window's bottom edge, because the map credit is under it.
inline constexpr float kSpotLineHeight = 28.0F;
inline constexpr float kSpotLineRise = 27.0F;

// Where the line at a weapon spot goes: at the bottom, in the middle of a
// window that is `windowWidth` design pixels wide. `lineWidth` is the width of
// its box. `corners` holds the boxes in the bottom corners of the window: the
// status panel and the minimap. A narrow window has no room between them, and
// then the line goes above the ones it would cover.
[[nodiscard]] HudBox placeSpotLine(float windowWidth, float lineWidth,
                                   std::span<const HudBox> corners);

// The cash is at the top right. These are the distances from the window's
// right edge to the end of the text, and from its top edge to the text box.
inline constexpr float kCashRight = 28.0F;
inline constexpr float kCashTop = 25.0F;
inline constexpr float kCashFontSize = 44.0F;
// The cash and its dark outline end above this line. The debug text (F3)
// starts here, so the two never cover each other.
inline constexpr float kCashBottom = 78.0F;

} // namespace haganav::core
