#pragma once

// The props that stand on a city's ground: garden walls, plants and street
// lamps. Two parts of the game need them. The renderer draws them, and the
// world makes the walls, trunks and poles solid. So they are placed once,
// here, and both parts get the same list. Then what the player bumps into is
// always what the screen shows.
//
// This is pure logic with no raylib. Placement uses fixed seeds and no
// clock, so the same map always gets the same props.

#include "core/map/city_map.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/plants.hpp"
#include "core/map/walls_and_lamps.hpp"

#include <cstdint>
#include <vector>

namespace haganav::core {

// The plants grow from this seed, so they stand in the same spots every run.
inline constexpr std::uint32_t kPlantSeed = 1;
// The garden walls get their colors and heights from this seed.
inline constexpr std::uint32_t kWallSeed = 1;

// Every prop of one city. An empty CityProps is a city with no props.
struct CityProps {
    std::vector<Plant> plants;
    std::vector<GardenWall> walls;
    std::vector<StreetLamp> lamps;
};

// Places the garden walls, then the plants (which keep out of the walls),
// then the street lamps. The same map always gives the same props, in the
// same order.
[[nodiscard]] CityProps placeCityProps(const CityMap& map);

} // namespace haganav::core
