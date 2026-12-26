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
#include "core/player_scale.hpp" // kPlayerFigureScale: how big the figure is drawn
#include "core/world.hpp"

namespace haganav::core {

// The player's mesh in render space, at `alpha` of the way from the previous
// simulation step to the current one (0 to 1, from FixedTimestep::alpha()).
// The player holds the gun, if they have one. While the player drives, the
// mesh is empty: the player sits inside the car.
//
// While World::playerDown() is on, the player falls flat on their back, as a
// person whom a car knocks down does. The gun is not drawn then: a lying
// person does not hold it out in front. There is no stain, because the player
// does not die. Next to a wall the figure turns, so it stays out of the wall
// (see keepFallClear()).
[[nodiscard]] MeshData buildPlayerFigure(const World& world, float alpha);

} // namespace haganav::core
