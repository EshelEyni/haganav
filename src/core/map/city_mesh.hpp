#pragma once

#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// An 8-bit RGBA color. Core code cannot use raylib's Color.
struct Rgba {
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;
    std::uint8_t a = 255;

    friend bool operator==(const Rgba&, const Rgba&) = default;
};

// Triangles ready for the GPU, in render space (y up, see groundToRender).
// Every 3 positions form one triangle, counter-clockwise when seen from its
// front side. Each position has one color. Lighting is baked into the colors,
// so the renderer needs no lights.
struct MeshData {
    std::vector<Vec3> positions;
    std::vector<Rgba> colors;

    void addTriangle(Vec3 a, Vec3 b, Vec3 c, Rgba color);
    [[nodiscard]] std::size_t triangleCount() const { return positions.size() / 3; }
};

// Heights (meters above the ground) of the flat layers. Each layer sits a
// little above the one below, so the GPU depth test never mixes them up
// ("z-fighting").
inline constexpr float kLandUseLayerHeight = 0.05F;
inline constexpr float kPathLayerHeight = 0.12F;
inline constexpr float kRoadLayerHeight = 0.18F;
inline constexpr float kMajorRoadLayerHeight = 0.24F;

// Extruded buildings: one wall quad per footprint edge, and a roof. Each
// building gets the height and roof that shapeBuilding() picks: a red-tile
// hip roof, or a flat concrete roof with a parapet. Walls and tiled roof
// faces are darker when they face away from the sun.
[[nodiscard]] MeshData buildBuildingMesh(std::span<const MapBuilding> buildings);

// Flat road ribbons with round joints, colored by road kind.
[[nodiscard]] MeshData buildRoadMesh(std::span<const Road> roads);

// Flat land use areas (parks, water, ...), colored by kind.
[[nodiscard]] MeshData buildLandUseMesh(std::span<const LandUse> areas);

} // namespace haganav::core
