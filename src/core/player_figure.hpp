#pragma once

// The player's figure as it is drawn in one frame: the posed person, placed
// in the world between the last two simulation steps, and its sun shadow.
//
// This is pure logic with no raylib. The raylib layer only sends the two
// meshes to the GPU.

#include "core/map/city_mesh.hpp"
#include "core/world.hpp"

namespace haganav::core {

// The figure is drawn this much larger than life, so it reads clearly at the
// default zoom: about 8 pixels across, not 6. The physics circle keeps its
// real size (kPlayerRadius).
inline constexpr float kPlayerDrawScale = 1.3F;

// The angle between `from` and `to` (radians), going the short way round.
// t = 0 gives `from` and t = 1 gives `to`. So a turn from just under pi to
// just over -pi (both point west) stays a small turn, not a full spin.
[[nodiscard]] float lerpAngle(float from, float to, float t);

// The two meshes of the figure, both in render space.
struct PlayerFigure {
    MeshData body;   // the person, in its own colors
    MeshData shadow; // flat on the ground, in kShadowCoverage, for the shadow mask
};

// The player at `alpha` of the way from the previous simulation step to the
// current one (0 to 1, from FixedTimestep::alpha()).
[[nodiscard]] PlayerFigure buildPlayerFigure(const World& world, float alpha);

} // namespace haganav::core
