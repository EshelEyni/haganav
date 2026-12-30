#pragma once

// A plain box, for small things that are built from a few of them: the crate
// of a weapon spot, the cash on the ground, and the phone over a caller.
//
// This is pure geometry with no raylib.

#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <cstddef>

namespace haganav::core {

// Where a thing stands, and which way it is turned.
struct BoxPlacement {
    Vec2 position;
    Vec2 along{1.0F, 0.0F}; // one meter long. The default is not turned.
};

// An upright box in a thing's own space: x is along the thing, y is to its left.
struct UprightBox {
    Vec2 min;
    Vec2 max;
    float bottom = 0.0F; // meters above the ground
    float top = 0.0F;
};

// The underside is left out, because the camera never sees it.
inline constexpr std::size_t kBoxTriangles = 10;

// Adds the top and the four sides of a box to `mesh`, in render space. The
// sides are shaded like the walls of the city, by how they face the sun.
void addBox(MeshData& mesh, const BoxPlacement& placement, const UprightBox& box, Rgba color);

} // namespace haganav::core
