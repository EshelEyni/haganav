#pragma once

// Low stone garden walls around house plots, and street lamps along the big
// roads. See "Israeli street details" in docs/art-direction.md.
//
// This is pure logic with no raylib. Placement uses a fixed seed and no
// clock, so the same map always gets the same walls and lamps, and tests can
// check them.

#include "core/color.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/plants.hpp"
#include "core/math.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// Garden wall sizes, in meters. kWallThickness is in garden_wall.hpp.
inline constexpr float kMinWallHeight = 1.0F;
inline constexpr float kMaxWallHeight = 1.3F;
// A wall stands this far out from its house's box (see orientedBox), at
// most. Where that would put it on a sidewalk or against another building,
// it moves in, down to kMinYard. To meet a neighbor's wall, it may also
// move out by up to kSnapDistance.
inline constexpr float kMaxYard = 4.0F;
inline constexpr float kMinYard = 1.0F;
// A side moves onto a neighbor's wall that runs nearly parallel to it, up
// to this far away. Two walls closer than this read as one wall drawn twice.
inline constexpr float kSnapDistance = 1.5F;
inline constexpr float kGateWidth = 1.2F;       // the gap in the wall on the street side
inline constexpr float kWallRoadGap = 0.3F;     // from a wall's face to the sidewalk's outer edge
inline constexpr float kWallBuildingGap = 0.5F; // from a wall's face to another building

// Street lamp sizes, in meters.
inline constexpr float kLampSpacing = 24.0F;   // along the road, on each side
inline constexpr float kLampHeight = 7.0F;     // from the ground to the arm and the head
inline constexpr float kLampReach = 1.6F;      // from the pole out to the middle of the head
inline constexpr float kLampCurbOffset = 0.6F; // from the road's edge to the pole
inline constexpr float kLampPoleWidth = 0.2F;
// The most lamp pairs one road gets: 2,400 km of road, far more than any
// real road. It keeps a broken map with an endless road from filling
// memory with lamps.
inline constexpr std::int64_t kMaxLampPairs = 100'000;

// The garden wall colors from docs/art-direction.md.
inline constexpr std::array<Rgba, 3> kWallStones{
    {{0xa3, 0x9a, 0x87, 255}, {0x98, 0x8f, 0x7c, 255}, {0xaa, 0xa3, 0x92, 255}}};

// One street lamp: a pole with an arm that reaches out over the road.
struct StreetLamp {
    Vec2 foot;   // where the pole stands
    Vec2 toRoad; // unit vector from the pole toward the road: the way the arm points
};

// The four corners of a wall's box on the ground: the wall's length by
// kWallThickness, centered on its center line. The renderer draws this box,
// and the collision map makes the same box solid. The wall must have some
// length: a wall with a == b gives points that are not finite.
[[nodiscard]] std::array<Vec2, 4> wallOutline(const GardenWall& wall);

// Whether a building gets a walled garden: whether it is a house. Most of
// Rosh HaAyin is tagged building=yes, so the tag says little. A low
// building with a house-sized footprint counts as a house.
[[nodiscard]] bool isHousePlot(const MapBuilding& building);

// Whether a road gets street lamps: tertiary roads and bigger.
[[nodiscard]] bool hasStreetLamps(const Road& road);

// Builds a low wall around each house plot. The plot is the house's box
// grown by kMaxYard on each side. A side that would reach a road, its
// sidewalk, or another building moves in toward the house. If it still
// hits something, the wall stops short of it. The side nearest a street
// gets a gate gap in front of the house's middle.
//
// Two neighbors with a narrow gap between them put their walls in its
// middle. The second house then leaves that stretch out, so they share one
// wall. When the second house's side runs nearly parallel to the first
// house's wall, up to kSnapDistance away, the side first moves onto that
// wall. So two neighbors never get two walls side by side with a thin
// alley between them.
//
// The seed picks each house's wall color and height. The same map and seed
// always give the same walls, in the same order.
[[nodiscard]] std::vector<GardenWall> placeGardenWalls(const CityMap& map, std::uint32_t seed);

// Stands a lamp pair about every kLampSpacing meters along each road that
// hasStreetLamps(), one on each side, up to kMaxLampPairs pairs a road. A
// pole stands kLampCurbOffset past the road's edge, on the sidewalk just
// behind the curb, and its arm reaches over the road. A lamp that would
// stand on another road, or in or against a building, is left out.
[[nodiscard]] std::vector<StreetLamp> placeStreetLamps(const CityMap& map);

// The meshes that draw walls and lamps, in render space.
struct WallLampMeshes {
    // Walls, poles, arms and heads, in vertex colors with no texture.
    MeshData solids;
    // Their shadows, flat on the ground, in kShadowCoverage.
    MeshData shadows;
};

[[nodiscard]] WallLampMeshes buildWallLampMeshes(std::span<const GardenWall> walls,
                                                 std::span<const StreetLamp> lamps);

// The walls and lamps of one square tile of the city, with their meshes. The
// renderer skips tiles out of view, like plant tiles (see PlantTile).
struct WallLampTile {
    GroundBox bounds; // holds every wall, lamp and shadow of the tile
    WallLampMeshes meshes;
};

// Sorts walls and lamps into square tiles by where they stand, and builds
// each tile's meshes. Empty tiles are left out. The tiles always come in
// the same order: south to north, then west to east.
[[nodiscard]] std::vector<WallLampTile> buildWallLampTiles(std::span<const GardenWall> walls,
                                                           std::span<const StreetLamp> lamps,
                                                           float tileSize = kPlantTileSize);

} // namespace haganav::core
