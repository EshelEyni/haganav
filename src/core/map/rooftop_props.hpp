#pragma once

// Small props on the roofs: solar water heaters and AC units.
// See docs/art-direction.md: "Flat concrete roofs with solar water heaters
// and AC units."
//
// This is pure geometry with no raylib, so the tests can check where every
// prop stands. The raylib layer draws the mesh with the Plain material
// (vertex colors only).

#include "core/map/building_shape.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

enum class RoofPropKind : std::uint8_t {
    SolarHeater, // "dud shemesh": a dark panel tilted toward the sun, a tank along its top edge
    AcUnit,      // an air conditioner: a box with a dark fan on top
};

// One prop on one roof. Seen from straight above, it covers a rectangle.
struct RoofProp {
    RoofPropKind kind = RoofPropKind::AcUnit;
    Vec2 center;             // the middle of the rectangle, on the ground plane
    Vec2 front;              // unit vector on the ground: the way the prop faces
    float halfWidth = 0.0F;  // half the rectangle's size across `front`
    float halfDepth = 0.0F;  // half the rectangle's size along `front`
    float height = 0.0F;     // how far the prop rises above the roof under it
    float baseHeight = 0.0F; // the roof's height under `center`, in meters above the ground
    // A tiled roof slopes down toward `front`: it drops this many meters per
    // meter. It is 0 on a flat roof. A heater on a slope lies flat on the
    // tiles. On a flat roof it stands on a rack, tilted toward the sun.
    float slope = 0.0F;
};

// On a flat roof, props keep at least this far from the inner side of the
// parapet (see insetRing in city_mesh.hpp).
inline constexpr float kRoofPropParapetClearance = 0.15F;

// The smallest gap between two props on one roof, in meters.
inline constexpr float kRoofPropGap = 0.3F;

// The four corners of a prop's rectangle on the ground, counter-clockwise.
[[nodiscard]] std::array<Vec2, 4> propCorners(const RoofProp& prop);

// The props on one building's roof. They depend only on the building (its
// OSM id and its shape), so a building gets the same props on every run.
// - A flat roof gets solar water heaters in rows that face south, and AC
//   units, inside its parapet. A bigger roof gets more of them. Homes get
//   more heaters, other buildings get more AC units. A roof too thin for a
//   parapet gets none.
// - Some tiled roofs get one heater on the face that looks most to the south.
// Every prop stays inside the roof and keeps kRoofPropGap from the others.
[[nodiscard]] std::vector<RoofProp> placeRoofProps(const MapBuilding& building);

// Adds the triangles of one prop to `mesh`. Its sides are shaded by the sun,
// like the walls.
void addRoofProp(MeshData& mesh, const RoofProp& prop);

// The props of every building in one mesh, with the Plain material.
[[nodiscard]] MaterialMesh buildRoofPropMesh(std::span<const MapBuilding> buildings);

} // namespace haganav::core
