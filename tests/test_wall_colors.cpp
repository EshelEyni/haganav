#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/city_props.hpp"
#include "core/map/wall_colors.hpp"
#include "core/map/walls_and_lamps.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <limits>
#include <set>

using namespace haganav::core;

namespace {

MapBuilding houseAt(Vec2 min, Vec2 max, std::int64_t osmId) {
    MapBuilding house;
    house.osmId = osmId;
    house.height = 6.0F;
    house.footprint = {min, {max.x, min.y}, max, {min.x, max.y}};
    return house;
}

} // namespace

TEST_CASE("a point at a wall gets the color of that wall") {
    CityMap map;
    map.city.boundsMin = {-100.0F, -100.0F};
    map.city.boundsMax = {100.0F, 100.0F};
    map.buildings.push_back(houseAt({0.0F, 0.0F}, {10.0F, 10.0F}, 1));
    // The next house, 0.6 m to the east, in another color.
    std::int64_t otherId = 2;
    while (buildingWallColor(houseAt({}, {}, otherId)) == buildingWallColor(map.buildings[0])) {
        ++otherId;
    }
    map.buildings.push_back(houseAt({10.6F, 0.0F}, {20.0F, 10.0F}, otherId));
    CityProps props;
    props.walls.push_back(
        GardenWall{.a = {-20.0F, -30.0F}, .b = {20.0F, -30.0F}, .height = 1.2F, .stone = 2});
    const WallColors walls(map, props);

    const Rgba first = buildingWallColor(map.buildings[0]);
    const Rgba second = buildingWallColor(map.buildings[1]);
    CHECK(walls.colorAt({0.0F, 5.0F}) == first);
    CHECK(walls.colorAt({5.0F, 10.0F}) == first);
    CHECK(walls.colorAt({20.0F, 5.0F}) == second);
    // Between the two houses, the closer one counts.
    CHECK(walls.colorAt({10.2F, 5.0F}) == first);
    CHECK(walls.colorAt({10.4F, 5.0F}) == second);
    CHECK(walls.colorAt({3.0F, -30.0F + (kWallThickness / 2.0F)}) == kWallStones[2]);

    // No wall is near, or the point is out of the city or broken.
    CHECK(walls.colorAt({-kWallColorReach - 0.1F, 5.0F}) == kPlainDust);
    CHECK(walls.colorAt({500.0F, 5.0F}) == kPlainDust);
    CHECK(walls.colorAt({std::numeric_limits<float>::quiet_NaN(), 5.0F}) == kPlainDust);
    CHECK(WallColors{}.colorAt({0.0F, 5.0F}) == kPlainDust);
}

TEST_CASE("buildings use more than one wall color, and each keeps its own") {
    std::set<int> reds;
    for (std::int64_t id = 0; id < 60; ++id) {
        const MapBuilding house = houseAt({}, {}, id);
        CHECK(buildingWallColor(house) == buildingWallColor(house));
        reds.insert(buildingWallColor(house).r);
    }
    CHECK(reds.size() == 6); // the six wall colors in docs/art-direction.md
}
