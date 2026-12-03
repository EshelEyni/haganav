#pragma once

#include "core/math.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// Splits a simple polygon into triangles ("ear clipping").
//
// The polygon must be counter-clockwise, with no repeated closing point.
// The result holds 3 indices into `polygon` per triangle, each triangle
// counter-clockwise too. A polygon with n points gives n - 2 triangles.
//
// Bad input (self-crossing edges, repeated points) never hangs or crashes:
// the function still returns n - 2 triangles, but some may overlap.
[[nodiscard]] std::vector<std::uint32_t> triangulate(std::span<const Vec2> polygon);

// Twice the signed area. Positive when the points are counter-clockwise.
[[nodiscard]] float signedArea2(std::span<const Vec2> polygon);

} // namespace haganav::core
