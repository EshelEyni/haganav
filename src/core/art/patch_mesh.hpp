#pragma once

// A flat patch with an uneven edge: the stain under a dead person, or the
// dust where a shot hits a wall. This is pure geometry with no raylib.

#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>

namespace haganav::core {

// One patch is a ring of this many triangles around its center.
inline constexpr std::size_t kPatchTriangles = 12;

// Every corner of a patch is at least this part of the radius from the
// center, and at most the whole radius.
inline constexpr float kPatchMinReach = 0.7F;

// Where a patch lies, and how it looks.
struct Patch {
    Vec2 center;
    float radius = 0.0F; // meters. With no radius above 0, nothing is added.
    float height = 0.0F; // meters above the ground
    Rgba color;
    std::uint32_t seed = 0; // picks the shape of the edge
};

// Adds the patch to the end of `mesh`, facing up. The same seed always gives
// the same shape, so a patch does not flicker from frame to frame.
void addPatch(MeshData& mesh, const Patch& patch);

} // namespace haganav::core
