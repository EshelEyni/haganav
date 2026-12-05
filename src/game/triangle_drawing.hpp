#pragma once

// Draws small meshes that change from frame to frame, such as the posed
// player and the cars. They go through raylib's batch of shapes, so they
// need no GPU buffer of their own.

#include "core/map/city_mesh.hpp"

namespace haganav::game {

// Draws `mesh` with its vertex colors. Call it inside BeginMode3D(), or in a
// shadow mask pass. `opacity` (0 to 1) scales the alpha of every vertex color.
void drawTriangles(const core::MeshData& mesh, float opacity = 1.0F);

// Draws a see-through copy of `mesh` over everything drawn so far, at
// `opacity` (0 to 1). Nothing in the scene hides it, but the mesh still hides
// its own inner faces, as a solid does. So a car's floor under its cabin
// never shows through the roof.
//
// Call it inside BeginMode3D(), as the last 3D drawing of the frame: it
// wipes the depth buffer, so later 3D drawing would not be hidden right.
void drawFaintCopy(const core::MeshData& mesh, float opacity);

} // namespace haganav::game
