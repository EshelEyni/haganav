#pragma once

// The player's figure as it is drawn in one frame: the posed person, placed
// in the world between the last two simulation steps.
//
// The player casts no sun shadow (#132). Buildings, plants, walls and lamps
// keep theirs.
//
// This is pure logic with no raylib. The raylib layer only sends the mesh
// to the GPU.

#include "core/art/person_mesh.hpp"
#include "core/map/city_mesh.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

namespace haganav::core {

// The player is a bigger person than buildPersonMesh() makes. That person's
// shoulders are as wide as a 0.3 m circle. The player's circle is
// kPlayerRadius, so the figure grows by the same factor: 0.45 / 0.3 = 1.5.
// Its shoulders then still match the circle that stops it at walls.
inline constexpr float kPlayerSizeScale = 2.0F * kPlayerRadius / kPersonShoulderWidth;

// On top of that, the figure is drawn this much larger, so it reads clearly
// at the default zoom. The physics circle does not grow with this factor.
inline constexpr float kPlayerDrawScale = 1.3F;

// The whole scale from buildPersonMesh() to the drawn player: 1.5 * 1.3,
// about 1.95. At the default zoom the figure is about 12 pixels across.
inline constexpr float kPlayerFigureScale = kPlayerSizeScale * kPlayerDrawScale;

// The player's mesh in render space, at `alpha` of the way from the previous
// simulation step to the current one (0 to 1, from FixedTimestep::alpha()).
[[nodiscard]] MeshData buildPlayerFigure(const World& world, float alpha);

} // namespace haganav::core
