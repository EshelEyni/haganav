#include "core/map/city_props.hpp"

namespace haganav::core {

CityProps placeCityProps(const CityMap& map) {
    CityProps props;
    // The walls go first: placePlants() needs them to keep plants out.
    props.walls = placeGardenWalls(map, kWallSeed);
    props.plants = placePlants(map, kPlantSeed, props.walls);
    props.lamps = placeStreetLamps(map);
    return props;
}

} // namespace haganav::core
