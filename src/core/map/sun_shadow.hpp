#pragma once

// Hard sun shadows on the ground. See "Light and shadow" in
// docs/art-direction.md.
//
// This is pure geometry with no raylib, so the tests can check it. The
// raylib layer draws these triangles into one shadow mask, and then blends
// the mask over the ground once.

#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <span>
#include <vector>

namespace haganav::core {

// The sun is fixed in the south-west. A point h meters high casts its
// shadow this far from its foot, per meter of h: 0.50 m east, 0.36 m north.
inline constexpr Vec2 kShadowPerMeter{0.50F, 0.36F};

// The shadow color, rgba(22, 20, 24, 0.52). 0.52 * 255 = 132.6, so the
// alpha byte is 133.
inline constexpr Rgba kShadowColor{22, 20, 24, 133};

// The mask only needs coverage: a pixel is in shadow or it is not. So every
// shadow triangle has this one color.
inline constexpr Rgba kShadowCoverage{255, 255, 255, 255};

// Where the shadow of a point `height` meters above `ground` lands.
[[nodiscard]] constexpr Vec2 shadowPoint(Vec2 ground, float height) {
    return {ground.x + (kShadowPerMeter.x * height), ground.y + (kShadowPerMeter.y * height)};
}

// A triangle on the ground plane (x east, y north).
struct GroundTriangle {
    Vec2 a;
    Vec2 b;
    Vec2 c;
};

// The shadow of one building, as triangles on the ground. Together they
// cover every ground point that the building hides from the sun.
//
// The pieces are the footprint, the footprint moved by the sun offset at
// the wall top, one quad per wall between those two, and, for a hip roof,
// each roof face moved the same way. The pieces overlap. That is fine,
// because the mask only records coverage.
//
// Every triangle is counter-clockwise seen from above, even where a wall
// quad would wind the other way. The GPU skips ("culls") triangles that
// wind the wrong way, so a mixed winding would lose half the shadow.
//
// The heights come from shapeBuilding(), so the shadow always matches the
// building that is drawn. A building that is not drawn (fewer than 3
// points, or no height) casts no shadow.
[[nodiscard]] std::vector<GroundTriangle> buildingShadow(const MapBuilding& building);

// Every building's shadow in one mesh, at ground level (height 0), all in
// kShadowCoverage.
[[nodiscard]] MeshData buildShadowMesh(std::span<const MapBuilding> buildings);

} // namespace haganav::core
