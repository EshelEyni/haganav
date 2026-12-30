#pragma once

// What the HUD says about the player (#352): the cash, the chase lights, the
// health, the armor, the ammo, and what a weapon spot sells. The game layer
// (src/game/hud.cpp) only draws what these functions work out.
//
// Every place and size here is in "design pixels": pixels on a window that is
// kHudDesignHeight tall. The game layer scales them to the real window.

#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/police/orders.hpp"
#include "core/police/wanted.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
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

inline constexpr std::size_t kHealthSegments = 12; // the armor bar has as many

// How many of the kHealthSegments are lit. It rounds up. So a player who still
// has a little health always sees at least one lit segment, and only a player
// with none sees an empty bar. NaN gives 0. It works for the armor too, because
// full armor and full health are the same number of points.
[[nodiscard]] std::size_t litHealthSegments(float points);

// The five chase lights (#420). As many are lit as the wanted level.
inline constexpr auto kChaseLights = static_cast<std::size_t>(kMaxLevel);
// In a search, the lit lights dim and brighten once in this many steps.
inline constexpr int kChasePulseSteps = kSimHz;
// They never get darker than this. So a screenshot always shows the level.
inline constexpr float kChaseDimmest = 0.5F;

// How bright the lit chase lights are in the step `tick`, from kChaseDimmest
// to 1. In a chase they are always at 1. So the player can tell a chase from a
// search.
[[nodiscard]] float chaseBrightness(ChasePhase phase, std::uint64_t tick);

// The line at a weapon spot, in visual order, ready to draw. It says what the
// buy key buys now and what that costs. If the player cannot buy it, the line
// says why.
[[nodiscard]] std::string weaponSpotLine(const Wallet& wallet, const Weapon& weapon);

// The line under it: what the armor key buys now, or why it buys nothing.
[[nodiscard]] std::string armorSpotLine(const Wallet& wallet, const Armor& armor);

// The labels in the status panel, in logical order (see bidi.hpp).
inline constexpr std::string_view kChaseLabel = "מרדף";
inline constexpr std::string_view kHealthLabel = "חיים";
inline constexpr std::string_view kArmorLabel = "שריון";
inline constexpr std::string_view kAmmoLabel = "תחמושת";

// The two lines at a weapon spot, from top to bottom. The two keys work in the
// same places, so there are always both lines or none.
struct SpotLines {
    std::string weapon; // see weaponSpotLine()
    std::string armor;  // see armorSpotLine()
};

// Everything the HUD shows about the player, for one drawn frame.
struct PlayerStatus {
    std::string cash;             // "₪ 12,480"
    int wantedLevel = 0;          // 0 to kMaxLevel. The chase row shows only above 0.
    float chaseBrightness = 1.0F; // of the lit chase lights, see chaseBrightness()
    std::size_t litSegments = 0;
    std::optional<std::size_t> armorSegments; // only with armor above 0
    std::optional<std::string> ammo;          // the shots left, only with a gun
    std::optional<SpotLines> spotLines;       // only where the buy keys work
    // The mark at the cursor shows only while the gun can fire there: the
    // player is on foot, has a gun, and is in control.
    bool aimMark = false;
};

[[nodiscard]] PlayerStatus playerStatus(const World& world);

enum class LightColor : std::uint8_t { Blue, Red };

// One of the chase lights.
struct ChaseLight {
    LightColor color = LightColor::Blue;
    float brightness = 0.0F; // 0 is not lit, 1 is fully bright
};

// The chase lights from left to right. Blue and red take turns, and the first
// one is blue. They light up from the left.
[[nodiscard]] std::array<ChaseLight, kChaseLights> chaseLights(const PlayerStatus& status);

// --- Where to show it -------------------------------------------------------------

struct HudBox {
    float x = 0.0F; // the left edge
    float y = 0.0F; // the top edge
    float width = 0.0F;
    float height = 0.0F;

    [[nodiscard]] float right() const { return x + width; }
    [[nodiscard]] float bottom() const { return y + height; }
};

// Which rows the status panel has now. The health bar is always there.
struct PanelRows {
    bool chase = false;
    bool armor = false;
    bool ammo = false;
};

[[nodiscard]] PanelRows panelRows(const PlayerStatus& status);

// A label with a bar under it. The label starts at the left edge of its box.
struct BarRow {
    HudBox label;
    std::array<HudBox, kHealthSegments> segments;
};

// A label with the chase lights under it. Each box fits around a light's round
// socket. The glow of a lit light reaches a little farther.
struct ChaseRow {
    HudBox label;
    std::array<HudBox, kChaseLights> lights;
};

// The status panel at the bottom left. A row that is not shown has no box.
struct StatusPanelLayout {
    HudBox panel;
    std::optional<ChaseRow> chase;
    BarRow health;
    std::optional<BarRow> armor;
    // The label starts at the left edge, and the count ends at the right edge.
    std::optional<HudBox> ammo;
};

// From top to bottom: chase, health, armor, ammo. The bottom edge of the panel
// never moves. So a new row makes the panel grow upward.
[[nodiscard]] StatusPanelLayout layoutStatusPanel(PanelRows rows);

// The lines at a weapon spot. Their text is this tall.
inline constexpr float kSpotLineHeight = 16.0F;
// Their panel ends this far above the window's bottom edge, because the map
// credit is under it.
inline constexpr float kSpotLinesRise = 27.0F;

// Both lines are on one panel. So they always stay together, and one can never
// cover the other. Each box in `lines` is just as wide as its text.
struct SpotLinesLayout {
    HudBox panel;
    std::array<HudBox, 2> lines; // from top to bottom
};

// Where the lines at a weapon spot go: at the bottom, in the middle of a window
// that is `windowWidth` design pixels wide. `textWidths` are the widths of the
// two texts, from top to bottom. `corners` holds the boxes in the bottom
// corners of the window: the status panel and the minimap. A narrow window has
// no room between them, and then the panel goes above the ones it would cover.
[[nodiscard]] SpotLinesLayout placeSpotLines(float windowWidth, std::array<float, 2> textWidths,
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
