#pragma once

// Trees, palms, bushes and bougainvillea: where they grow, and their meshes.
// See "Israeli street details" in docs/art-direction.md.
//
// This is pure logic with no raylib. Placement uses a fixed seed and no
// clock, so the same map always grows the same plants, and tests can check
// them.

#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/garden_wall.hpp"
#include "core/math.hpp"

#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

enum class PlantKind : std::uint8_t {
    Tree,
    Palm,
    Bush,
    Bougainvillea,
};

inline constexpr int kPlantKindCount = 4;

// One plant. Its canopy is a flat picture `height` meters above the ground.
// Seen through the perspective camera, it leans away from the screen center
// like a roof does.
struct Plant {
    PlantKind kind = PlantKind::Tree;
    Vec2 position;            // the foot of the trunk, meters
    float height = 0.0F;      // meters from the ground to the canopy
    float radius = 0.0F;      // meters from the canopy's middle to its edge
    std::uint8_t picture = 0; // which canopy picture of its kind (canopy_textures.hpp)
    bool flipped = false;     // mirror the picture, for variety (see buildPlantMeshes)
    float shade = 1.0F;       // 0.85 to 1: some canopies are a little darker
};

// Planting rules, in meters.
inline constexpr float kPlantSpacing = 6.5F;   // between planting spots, before jitter
inline constexpr float kPlantJitter = 2.5F;    // each spot moves up to this far on each axis
inline constexpr float kGardenReach = 20.0F;   // a spot this close to a building's box is a garden
inline constexpr float kWallGap = 1.0F;        // from a trunk to the nearest building wall
inline constexpr float kGardenWallGap = 0.5F;  // from a plant's foot to a garden wall's center line
inline constexpr float kSidewalkGap = 0.6F;    // from a trunk to the nearest sidewalk edge
inline constexpr float kRoadEdgeGap = 0.3F;    // from a canopy's edge to the road's edge
inline constexpr float kStreetEdgeBand = 2.5F; // palms like spots this close to a sidewalk

// How wide a trunk is drawn, in meters. The trunk is solid too: the player
// bumps into a circle this wide (see collision_map.hpp).
inline constexpr float kTreeTrunkWidth = 0.35F;
inline constexpr float kPalmTrunkWidth = 0.4F;

// Whether a plant has a trunk. Trees and palms do. Bushes and bougainvillea
// do not, so the player can walk through them.
[[nodiscard]] bool hasTrunk(PlantKind kind);

// The width of a plant's trunk, in meters. 0 for a plant with no trunk.
[[nodiscard]] float trunkWidth(PlantKind kind);

// How far from a road's center line its road and sidewalk reach, in meters.
// Plants keep their trunks out of this band. The sidewalk widths come from
// streetStyle() (street_details.hpp), the same widths the renderer draws.
// A road with no sidewalk still keeps a small margin.
[[nodiscard]] float roadClearance(const Road& road);

// Grows plants over a city. Gardens near buildings get trees, bushes and
// bougainvillea, and palms near the street. Parks and forests get trees.
// Nothing grows on a road, on its sidewalk, inside or right against a
// building, in or right against a garden wall, in water, or on farmland.
// Place the walls first (placeGardenWalls), then pass them in here.
//
// It tries one spot per kPlantSpacing grid cell, moved a little at random.
// The random numbers of a spot come from the seed and the spot's cell. So
// the same map and seed always give the same plants, in the same order.
//
// A uniform grid index (cells of a few dozen meters) lists the roads,
// buildings and land use areas near each spot. Each spot then checks only
// those, so the whole city takes a fraction of a second.
[[nodiscard]] std::vector<Plant> placePlants(const CityMap& map, std::uint32_t seed,
                                             std::span<const GardenWall> walls = {});

// The meshes that draw a set of plants. Positions are in render space.
struct PlantMeshes {
    // Trunks of trees and palms: thin 3D posts in vertex colors, no texture.
    MeshData trunks;
    // One flat quad per plant at its canopy height, textured with the canopy
    // atlas. The lowest canopy comes first. The renderer draws them without
    // writing depth, so a later (higher) canopy covers an earlier one.
    MeshData canopies;
    // The shadows of canopies and trunks, flat on the ground, in
    // kShadowCoverage. Textured with the canopy silhouette, so each canopy
    // shadow has the canopy's outline.
    MeshData shadows;
};

[[nodiscard]] PlantMeshes buildPlantMeshes(std::span<const Plant> plants);

// The plants of one square tile of the city, with their meshes.
//
// A city has tens of thousands of plants. Drawing them all every frame is
// too much for a weak GPU, but the camera only sees a small part of the
// city. So the renderer keeps one set of models per tile, and skips every
// tile whose bounds are out of view.
struct PlantTile {
    // Holds every canopy and shadow of the tile. A canopy's picture leans
    // away from the screen center, never toward it, so a tile that is out of
    // view on the ground is out of view on screen too.
    GroundBox bounds;
    PlantMeshes meshes;
};

// Meters on each side of a plant tile. The default view (120 x 75 m) then
// touches at most 4 tiles.
inline constexpr float kPlantTileSize = 256.0F;

// Sorts plants into square tiles by where they stand, and builds each
// tile's meshes. Tiles with no plants are left out. The tiles always come
// in the same order: south to north, then west to east.
[[nodiscard]] std::vector<PlantTile> buildPlantTiles(std::span<const Plant> plants,
                                                     float tileSize = kPlantTileSize);

} // namespace haganav::core
