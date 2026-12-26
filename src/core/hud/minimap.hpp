#pragma once

// The math behind the round minimap. The game layer (src/game/hud.cpp) only
// draws what these functions work out.

#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// How a road looks on the minimap.
enum class MinimapRoadClass : std::uint8_t {
    Hidden, // not drawn: footways, paths and other roads cars cannot use
    Minor,  // thin line: residential streets, service roads, ramps
    Main,   // thick line: the town's main roads
};

[[nodiscard]] MinimapRoadClass minimapRoadClass(const Road& road);

// The minimap shows the ground this many meters around its center.
inline constexpr float kMinimapRadiusMeters = 330.0F;

// Empty pixels kept around the edge of the baked minimap image. A GPU
// texture repeats its edge pixels when you read past its edge, so the
// border makes everything outside the city plain background.
inline constexpr int kMinimapImageMargin = 4;

// How the baked minimap image lines up with the ground. North is up:
// pixel x grows to the east and pixel y grows to the south, like a screen.
struct MinimapImage {
    Vec2 origin; // the ground point at the image's top-left corner
    float pixelsPerMeter = 1.0F;
    int width = 1;  // pixels
    int height = 1; // pixels

    // The pixel position of a ground point.
    [[nodiscard]] Vec2 toPixel(Vec2 ground) const {
        return {(ground.x - origin.x) * pixelsPerMeter, (origin.y - ground.y) * pixelsPerMeter};
    }
};

// Plans one image that holds the whole city: its bounds and every road the
// minimap draws, at `pixelsPerMeter`. If that would make a side longer than
// `maxSize` pixels, the scale shrinks so the image fits.
[[nodiscard]] MinimapImage fitMinimapImage(const CityMap& map, float pixelsPerMeter, int maxSize);

// The signed area of a polygon, in square meters. It is positive when the
// points go counter-clockwise (with x east and y north) and negative when
// they go clockwise.
[[nodiscard]] float signedArea(std::span<const Vec2> polygon);

// A regular polygon with `segments` corners on a circle, counter-clockwise.
// With enough corners it looks like a circle on screen.
[[nodiscard]] std::vector<Vec2> circlePolygon(Vec2 center, float radius, int segments);

// Cuts the convex polygon `subject` down to the part inside the convex
// polygon `clip` (the Sutherland-Hodgman algorithm). `clip` must be
// counter-clockwise. `subject` may go either way. The result is
// counter-clockwise, or empty when the two do not overlap.
[[nodiscard]] std::vector<Vec2> clipConvexPolygon(std::span<const Vec2> subject,
                                                  std::span<const Vec2> clip);

// Where a ray from `origin` along `direction` meets the ground, or the flat
// plane `height` meters above it. Both vectors are in render space (y up, see
// groundToRender). The answer is the ground point right under the hit. It is
// empty when the ray never comes down to that height.
[[nodiscard]] std::optional<Vec2> rayGroundHit(Vec3 origin, Vec3 direction, float height = 0.0F);

// A marker, such as the square of a weapon spot, never comes closer to the ring
// around the minimap than this. It is a part of the minimap's radius. So the
// whole marker stays inside the ring.
inline constexpr float kMinimapMarkerReach = 0.87F;

// Where the markers of `places` go on a minimap around `center`. Give it the
// places of one kind: all the weapon spots, or all the clinics.
//
// - A place at most kMinimapRadiusMeters away gets a marker.
// - The closest place always gets one, however far it is. Then the marker is at
//   the edge and shows the way.
//
// Each answer is an offset from the middle of the minimap, as a part of the
// minimap's radius. x grows to the right and y grows down, like a screen. An
// offset longer than kMinimapMarkerReach is cut to that length, so a marker
// slides along the edge and never jumps. The closest place comes last, so it
// is drawn on top of the others.
[[nodiscard]] std::vector<Vec2> minimapMarkers(Vec2 center, std::span<const Vec2> places);

// The player marker on the minimap: an arrow head with a notch at the back.
// Each corner is an offset in screen pixels (at HUD scale 1) from the
// minimap center. Screen x grows to the right and screen y grows down.
struct MinimapArrow {
    Vec2 tip;
    Vec2 left;
    Vec2 notch;
    Vec2 right;
};

// The arrow turned to point the way the player faces. `facing` is in
// radians, as in turnToward(): 0 points east (right on the minimap) and
// pi/2 points north (up). Turning keeps the corner order, so the two
// triangles (tip, left, notch) and (tip, notch, right) stay
// counter-clockwise on screen.
[[nodiscard]] MinimapArrow minimapArrow(float facing);

} // namespace haganav::core
