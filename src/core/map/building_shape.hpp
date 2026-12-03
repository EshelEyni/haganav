#pragma once

// The 3D form of each map building: how tall it is and what roof it has.
//
// This is pure logic with no raylib, so it is easy to test. The renderer
// draws these shapes, and later code (such as the sun shadows) can read the
// very same heights.

#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

enum class RoofShape : std::uint8_t {
    Flat, // a concrete slab behind a low parapet wall
    Hip,  // red tiles: a ridge along the long side, and four sloped faces
};

// The parapet is the low wall around the edge of a flat roof.
inline constexpr float kParapetHeight = 0.6F; // meters above the roof slab
inline constexpr float kParapetWidth = 0.35F; // meters, the thickness of the wall

// Drawn heights. The close camera sits only 70 m up, so a real 66 m tower
// would almost touch it. Buildings up to kFullHeightLimit are drawn at their
// real height. Taller ones are squeezed, and no drawn building goes above
// kMaxDrawnHeight. See drawnHeight() and docs/art-direction.md.
inline constexpr float kFullHeightLimit = 12.0F; // meters; at or below this, no change
inline constexpr float kMaxDrawnHeight = 30.0F;  // meters; the cap for every drawn height

// A box around a footprint. It is the smallest box whose sides run along
// one of the footprint's edges. For a convex footprint, that is also the
// smallest box at any angle.
struct OrientedBox {
    Vec2 center;
    Vec2 axis;               // unit vector along the long side
    float halfLength = 0.0F; // half of the long side, meters
    float halfWidth = 0.0F;  // half of the short side, meters, never more than halfLength
};

// How one building stands in 3D.
struct BuildingShape {
    RoofShape roof = RoofShape::Flat;
    float wallHeight = 0.0F; // the outer walls rise from the ground to here
    float topHeight = 0.0F;  // the highest point: the ridge, or wallHeight for a flat roof
    Vec2 ridgeStart;         // hip roof only: the two ends of the ridge, on the ground plane
    Vec2 ridgeEnd;
};

// A triangle in render space (y up), counter-clockwise seen from its front.
struct Triangle3 {
    Vec3 a;
    Vec3 b;
    Vec3 c;
};

// A number in [0, 1) that depends only on the OSM id and a salt. The same
// inputs always give the same number, so the city looks the same every run.
// Different salts give unrelated numbers, so a building's height, roof and
// colors do not all move together.
[[nodiscard]] float buildingNoise(std::int64_t osmId, std::uint32_t salt);

// True when the map pipeline had no height for this building and wrote its
// plain default (tools/mapgen/buildings.py, DEFAULT_HEIGHT).
[[nodiscard]] bool hasGuessedHeight(const MapBuilding& building);

// A believable wall height, in meters, from the footprint area in square
// meters. Small houses get about 5.5 to 8 m, and bigger footprints get taller.
[[nodiscard]] float estimateHeight(float footprintArea, std::int64_t osmId);

// The height to draw for a building that is really `height` meters tall.
// Up to kFullHeightLimit, it returns `height` unchanged. Above that, the
// extra height is squeezed along a smooth curve that bends toward
// kMaxDrawnHeight. A taller building never gets a lower drawn height, so
// towers still stand above their neighbors. The result is never above
// kMaxDrawnHeight.
[[nodiscard]] float drawnHeight(float height);

// The oriented box of a ring, or nothing when the ring has no area.
[[nodiscard]] std::optional<OrientedBox> orientedBox(std::span<const Vec2> ring);

// Picks the height and the roof of one building. Its heights are drawn
// heights (see drawnHeight), so the mesh and the shadows always agree.
[[nodiscard]] BuildingShape shapeBuilding(const MapBuilding& building);

// The sloped faces of a hip roof over `ring`, as triangles in render space.
// Each edge of the ring slopes up to the nearest end of the ridge. Triangles
// with no area are left out.
[[nodiscard]] std::vector<Triangle3> hipRoofTriangles(std::span<const Vec2> ring,
                                                      const BuildingShape& shape);

// Twice the area of a triangle seen from straight above. It is positive when
// the triangle faces up, negative when it faces down, and 0 for a wall.
[[nodiscard]] float upwardArea2(const Triangle3& triangle);

} // namespace haganav::core
