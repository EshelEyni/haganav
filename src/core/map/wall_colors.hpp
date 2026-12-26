#pragma once

// Which color is the wall here? The dust of a shot has the color of the wall
// it hit. But Box2D only tells where the shot stopped. All the solids of the
// city are one Box2D body, so it does not know which house that was.
//
// This is pure logic with no raylib.

#include "core/color.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace haganav::core {

// A wall this close to a point is the wall there. A shot can stop a little in
// front of a wall: a gap that is too narrow for the player is filled with a
// solid that is not drawn (see CollisionMap::closeNarrowGaps()).
inline constexpr float kWallColorReach = 0.5F; // meters

// The answer where no wall is near, such as at a tree trunk or a lamp pole:
// the color of dusty ground.
inline constexpr Rgba kPlainDust{0x95, 0x8a, 0x76, 255};

// The walls of the buildings and the gardens, with their colors.
class WallColors {
public:
    // No walls: every answer is kPlainDust. The test scene uses it.
    WallColors() = default;
    WallColors(const CityMap& map, const CityProps& props);

    // The color of the wall closest to `point`, as it is without light or
    // grime. kPlainDust if none is within kWallColorReach.
    [[nodiscard]] Rgba colorAt(Vec2 point) const;

private:
    struct Wall {
        std::vector<Vec2> ring;
        Rgba color;
    };
    // Each cell lists the walls near it, as indices into walls_.
    using Grid = GridIndex<std::vector<std::size_t>>;

    std::vector<Wall> walls_;
    std::optional<Grid> grid_; // empty when there are no walls
};

} // namespace haganav::core
