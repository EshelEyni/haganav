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

#include <cstdint>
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

// The shadow mask is drawn at 2x the window's width and height, for smooth
// edges (see game/shadow_mask.cpp). That is 4 times the pixels, and each one
// needs color and depth: about 33 MB at 1280 x 800, but about 265 MB on a
// 4K screen. A window bigger than this many pixels has small pixels anyway,
// so its mask is drawn at 1x. 1920 x 1200 (and so 1080p) still gets 2x.
inline constexpr std::int64_t kMaxSupersampledWindowPixels = std::int64_t{1920} * 1200;

// How many mask pixels the shadow mask has per window pixel, along each side.
[[nodiscard]] constexpr int shadowMaskScale(int width, int height) {
    const std::int64_t pixels = std::int64_t{width} * std::int64_t{height};
    return pixels <= kMaxSupersampledWindowPixels ? 2 : 1;
}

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

// The shadow of any mesh in render space, such as a person: each triangle
// pressed flat onto the ground along the sun's direction. The shadow of a
// solid is the ground its faces cover that way, so together these flat
// triangles cover the whole shadow. They lie at height 0, all in
// kShadowCoverage and counter-clockwise seen from above. Triangles that
// press down to a line are left out: they cover nothing.
[[nodiscard]] MeshData shadowOfMesh(const MeshData& mesh);

// A wall or roof face turned fully away from the sun is this much darker.
inline constexpr float kMaxSunDarkening = 0.28F;

// The brightness of a face whose outward direction on the ground is
// `facing`. It is 1 when the face looks at the sun, and it falls smoothly to
// 1 - kMaxSunDarkening when the face looks away. With no direction (a zero
// vector), it is 1. Walls, tiled roofs and rooftop props all use it, so
// they all agree on where the sun is.
[[nodiscard]] float sunShade(Vec2 facing);

} // namespace haganav::core
