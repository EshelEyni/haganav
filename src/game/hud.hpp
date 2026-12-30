#pragma once

#include "core/hud/clinic_notice.hpp"
#include "core/hud/minimap.hpp"
#include "core/hud/status_panel.hpp"
#include "core/map/city_map.hpp"
#include "core/map/street_index.hpp"
#include "core/math.hpp"
#include "game/gpu_resources.hpp"
#include "game/street_names.hpp"

#include <raylib.h>

#include <optional>
#include <span>
#include <string>
#include <vector>

namespace haganav::game {

// The fonts of the HUD. Not owned: they must outlive the HUD. Each one may be
// null or not valid. Then the text that needs it is hidden, because raylib's
// built-in font has no Hebrew and no shekel sign.
struct HudFonts {
    const TextFont* text = nullptr; // for everything but the cash
    const TextFont* cash = nullptr; // big digits (see core::cashFontCodepoints())
};

// The city HUD (heads-up display): the street-name plate at the top left, the
// cash at the top right, the status panel at the bottom left and the round
// minimap at the bottom right. Colors and sizes follow the HUD section of
// docs/art-direction.md.
//
// The constructor draws the street map into a texture once, so it needs an
// open window. A UniqueTexture member owns that GPU texture and frees it.
// So Hud follows the "rule of zero": it declares no destructor and no copy
// or move operations. The compiler writes them from the members' own. It
// cannot copy a UniqueTexture, so it does not let anyone copy a Hud either.
class Hud {
public:
    // `weaponSpots` get a marker on the minimap, and so do the clinics and
    // hospitals of the map. The HUD keeps its own copy of both.
    Hud(const core::CityMap& map, std::span<const core::Vec2> weaponSpots, HudFonts fonts);

    // Draws in 2D, after the 3D scene. `player` is the player's ground
    // position: the plate names its street, and the minimap centers on it.
    // `facing` (radians, 0 east, pi/2 north) turns the minimap arrow.
    // `camera` shows which ground is on screen, so the minimap can outline it.
    void draw(const Camera3D& camera, core::Vec2 player, float facing) const;

    // Draws the cash, the status panel and the lines at a weapon spot.
    // `cursor` is where the aim mark goes, if `status` asks for one.
    void drawStatus(const core::PlayerStatus& status, std::optional<Vector2> cursor) const;

    // Draws the notice of the clinic screen, just above the middle of the
    // window. The player is in the middle, so the notice does not hide them.
    void drawClinicNotice(const core::ClinicNotice& notice) const;

private:
    void drawPlate(core::Vec2 player, float scale) const;
    void drawCash(const std::string& cash, float scale) const;
    void drawStatusPanel(const core::PlayerStatus& status, const core::StatusPanelLayout& layout,
                         float scale) const;
    // `statusPanel` is the panel's box, in design pixels. The lines keep clear of it.
    void drawSpotLines(const core::SpotLines& lines, const core::HudBox& statusPanel,
                       float scale) const;
    void drawMinimap(const Camera3D& camera, core::Vec2 player, float facing, float scale) const;

    void drawMarkers(Vector2 center, core::Vec2 player, float scale) const;

    const TextFont* font_;     // non-owning, may be null
    const TextFont* cashFont_; // non-owning, may be null
    core::StreetIndex streets_;
    // Per road: its Hebrew name in visual order, ready to draw, or empty.
    // Worked out once here, so drawing a frame does no text reordering.
    std::vector<std::string> streetNames_;
    std::string areaName_;   // the city's Hebrew name, in visual order
    std::string chaseLabel_; // in visual order too
    std::string healthLabel_;
    std::string armorLabel_;
    std::string ammoLabel_;
    std::vector<core::Vec2> weaponSpots_;
    std::vector<core::Vec2> clinics_;
    core::MinimapImage image_;
    UniqueTexture streetMap_; // the baked street map (see core::fitMinimapImage)
};

} // namespace haganav::game
