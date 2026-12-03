#pragma once

// The 3D form of each map building: how tall it is and what roof it has.
//
// This is pure logic with no raylib, so it is easy to test. The renderer
// draws these shapes, and later code (such as the sun shadows) can read the
// very same heights.

#include "core/drawn_height.hpp"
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

// The height of a flat roof's slab, for outer walls that rise to `wallTop`.
// The slab sits one parapet height below the wall tops. A very low building
// keeps its slab at least halfway up the walls. The building mesh and the
// rooftop props both use this, so the props always stand on the slab.
[[nodiscard]] float slabHeight(float wallTop);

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

// True when the building's height in the map file is only the pipeline's
// 6 m placeholder, so the game should pick its own (see estimateHeight).
// A height from an OSM tag ("height" or "building:levels") is never a
// guess, even when it is 6 m. A version 1 file does not say where a height
// came from. There, every 6 m height counts as a guess, even a real one.
[[nodiscard]] bool hasGuessedHeight(const MapBuilding& building);

// A believable wall height, in meters, from the footprint area in square
// meters. Small houses get about 5.5 to 8 m, and bigger footprints get taller.
[[nodiscard]] float estimateHeight(float footprintArea, std::int64_t osmId);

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
