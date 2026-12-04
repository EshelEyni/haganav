#pragma once

// One run of low garden wall. It has its own small header because two
// placers need it: walls_and_lamps.hpp builds the walls, and plants.hpp
// keeps plants out of them. walls_and_lamps.hpp already includes plants.hpp,
// so plants.hpp cannot include walls_and_lamps.hpp back. A header that
// includes itself in a loop does not compile.

#include "core/math.hpp"

#include <cstdint>

namespace haganav::core {

// How thick a garden wall is, in meters.
inline constexpr float kWallThickness = 0.3F;

// One straight run of garden wall: a low box along its center line.
struct GardenWall {
    Vec2 a; // the ends of the center line
    Vec2 b;
    float height = 0.0F;
    std::uint8_t stone = 0;     // which color of kWallStones (walls_and_lamps.hpp)
    std::uint32_t building = 0; // the house whose plot it closes: index into CityMap::buildings
    bool openA = false;         // end a is free (at a gate or a cut), not at a plot corner
    bool openB = false;         // the same for end b
};

} // namespace haganav::core
