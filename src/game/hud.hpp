#pragma once

#include "core/hud/minimap.hpp"
#include "core/map/city_map.hpp"
#include "core/map/street_index.hpp"
#include "core/math.hpp"
#include "game/gpu_resources.hpp"
#include "game/street_names.hpp"

#include <raylib.h>

#include <span>
#include <string>
#include <vector>

namespace haganav::game {

// The city HUD (heads-up display): the street-name plate at the top left and
// the round minimap at the bottom right. Colors and sizes follow the HUD
// section of docs/art-direction.md.
//
// The constructor draws the street map into a texture once, so it needs an
// open window. A UniqueTexture member owns that GPU texture and frees it.
// So Hud follows the "rule of zero": it declares no destructor and no copy
// or move operations. The compiler writes them from the members' own. It
// cannot copy a UniqueTexture, so it does not let anyone copy a Hud either.
class Hud {
public:
    // `font` is not owned. It must outlive the HUD. It may be null or not
    // valid: then the plate is hidden, because only that font has Hebrew.
    // `weaponSpots` get a marker on the minimap, and so do the clinics and
    // hospitals of the map. The HUD keeps its own copy of both.
    Hud(const core::CityMap& map, std::span<const core::Vec2> weaponSpots, const TextFont* font);

    // Draws in 2D, after the 3D scene. `player` is the player's ground
    // position: the plate names its street, and the minimap centers on it.
    // `facing` (radians, 0 east, pi/2 north) turns the minimap arrow.
    // `camera` shows which ground is on screen, so the minimap can outline it.
    void draw(const Camera3D& camera, core::Vec2 player, float facing) const;

private:
    void drawPlate(core::Vec2 player, float scale) const;
    void drawMinimap(const Camera3D& camera, core::Vec2 player, float facing, float scale) const;

    void drawMarkers(Vector2 center, core::Vec2 player, float scale) const;

    const TextFont* font_; // non-owning, may be null
    core::StreetIndex streets_;
    // Per road: its Hebrew name in visual order, ready to draw, or empty.
    // Worked out once here, so drawing a frame does no text reordering.
    std::vector<std::string> streetNames_;
    std::string areaName_; // the city's Hebrew name, in visual order
    std::vector<core::Vec2> weaponSpots_;
    std::vector<core::Vec2> clinics_;
    core::MinimapImage image_;
    UniqueTexture streetMap_; // the baked street map (see core::fitMinimapImage)
};

} // namespace haganav::game
