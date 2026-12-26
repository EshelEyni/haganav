#pragma once

// The shots of the gun as they are drawn in one frame: a thin pale line for
// each shot, and a puff of dust where it hits a wall. See "Weapons" in
// docs/art-direction.md.
//
// This is pure geometry with no raylib, so the tests can check it.

#include "core/art/patch_mesh.hpp"
#include "core/art/person_mesh.hpp"
#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/wall_colors.hpp"
#include "core/player_scale.hpp"
#include "core/world.hpp"

#include <cstddef>
#include <span>

namespace haganav::core {

inline constexpr Rgba kShotColor{0xff, 0xf6, 0xc8, 255};

// About 1.3 pixels at the closest zoom.
inline constexpr float kShotLineWidth = 0.08F; // meters

// The line starts at the end of the drawn gun, this far from the player's
// center. The shot itself starts at the center (see World::fireShot()).
inline constexpr float kShotLineStart = kGunReach * kPlayerFigureScale; // meters

// The dust grows a little in each step that the shot is shown.
inline constexpr float kDustStartRadius = 0.35F; // meters
inline constexpr float kDustGrowth = 0.15F;      // meters per step

// The most triangles that one shot gets: a line of two, and the dust.
inline constexpr std::size_t kShotTriangles = 2 + kPatchTriangles;

// All the shots in one mesh, in render space. A shot fades out over the
// kShotShownSteps steps that it is shown. `walls` tells the color of the wall
// that a shot hit.
//
// Only a shot that stopped at something solid raises dust. A hit car or
// person gets none.
[[nodiscard]] MeshData buildShotMesh(std::span<const Shot> shots, const WallColors& walls);

} // namespace haganav::core
