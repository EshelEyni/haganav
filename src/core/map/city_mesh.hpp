#pragma once

#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <utility>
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

// Defined in core/art/surface_textures.hpp. That header includes this one
// (for Rgba), so this one cannot include it back. A scoped enum with a fixed
// underlying type may be declared ahead like this, and it is complete at once.
// #54 moves Rgba to its own header. Then a plain include works here.
enum class SurfaceTexture : std::uint8_t;

// One corner of a triangle: where it is (render space), its texture
// coordinate, and its color.
struct Vertex {
    Vec3 position;
    Vec2 uv;
    Rgba color;
};

// Triangles ready for the GPU, in render space (y up, see groundToRender).
// Every 3 positions form one triangle, counter-clockwise when seen from its
// front side. Each position has one texture coordinate (UV) and one color.
// The GPU multiplies the texture by the color. Lighting is baked into the
// colors, so the renderer needs no lights.
struct MeshData {
    std::vector<Vec3> positions;
    std::vector<Vec2> uvs; // in whole textures: u = 1 is one texture width
    std::vector<Rgba> colors;

    // A triangle with no texture. All three UVs are (0, 0).
    void addTriangle(Vec3 a, Vec3 b, Vec3 c, Rgba color);
    // A triangle whose corners each have their own UV and color.
    void addTriangle(const Vertex& a, const Vertex& b, const Vertex& c);
    // A triangle that lies flat, `height` meters above the ground points a,
    // b and c. Its UVs come from groundUv().
    void addGroundTriangle(Vec2 a, Vec2 b, Vec2 c, float height, Rgba color);
    [[nodiscard]] std::size_t triangleCount() const { return positions.size() / 3; }
};

// The texture coordinate of a ground point, in world space. One ground
// texture covers 48 m (kGroundTextureSize pixels at kTexelsPerMeter). Every
// flat piece uses this one rule, so a texture runs on from one piece to the
// next with no seam. v grows toward the south, so the top of a texture faces
// north.
[[nodiscard]] Vec2 groundUv(Vec2 ground);

// What a triangle is drawn with. Each material has one texture, or none.
enum class Material : std::uint8_t {
    Plain, // no texture, only the vertex colors
    Asphalt,
    SidewalkPavers,
    SharedStreetPavers,
    Lawn,
    YardGround,
    BareEarth,
    Footpath,  // dirt paths and tracks
    Walls,     // building facades and parapets
    RoofTiles, // red-tile hip roofs
    FlatRoof,  // flat concrete roof slabs
};

// The texture a material draws with. Plain has none.
[[nodiscard]] std::optional<SurfaceTexture> materialTexture(Material material);

// The triangles of one material, uploaded as one model and drawn with one
// draw call.
struct MaterialMesh {
    Material material = Material::Plain;
    MeshData mesh;
};

// Sorts triangles into one mesh per (draw step, material) pair. A frame then
// needs one draw call per pair, not one per road or area.
//
// Flat layers are drawn in painter's order: what comes later covers what came
// before. The step says when a mesh is drawn. Inside one step, the meshes are
// drawn in Material order.
class MeshBatcher {
public:
    // The mesh that collects `material` triangles for draw step `step`.
    MeshData& meshFor(int step, Material material);

    // Every mesh that got triangles, in draw order: by step, then by material.
    // The batcher is empty afterward.
    [[nodiscard]] std::vector<MaterialMesh> takeMeshes();

private:
    // std::map keeps its keys sorted. A pair compares its first parts, then
    // its second parts, so the map is already in draw order.
    std::map<std::pair<int, Material>, MeshData> meshes_;
};

// Heights (meters above the ground) of the flat layers. The renderer draws
// the flat layers in order without writing depth, so these heights do not
// decide what is on top. They only give the layers a little lift.
inline constexpr float kLandUseLayerHeight = 0.05F;
inline constexpr float kPathLayerHeight = 0.12F;
inline constexpr float kRoadLayerHeight = 0.18F;

// Meters of bare ground beyond the edges of the map.
inline constexpr float kGroundMargin = 400.0F;

// How the facade texture is laid on one outer wall. The wall is cut into
// whole window bays and whole floors, each close to kFacadeBayWidth and
// kFacadeFloorHeight. Each bay of each floor gets one whole texture cell, so
// every window on the wall is whole.
struct FacadeLayout {
    int bays = 0;             // window columns; 0 means too short for a window
    int floors = 1;           // window rows, from the ground up to the floors' top
    float floorHeight = 0.0F; // meters
};

// The layout of a wall `length` meters long whose floors fill the height
// from the ground up to `floorsTop` meters.
[[nodiscard]] FacadeLayout facadeLayout(float length, float floorsTop);

// A counter-clockwise ring moved `inset` meters inward, corner for corner:
// the inner edge of a flat roof's parapet. Returns nothing when the moved
// ring would fold over itself, as it does where the footprint is thinner
// than two insets. Then the roof gets no parapet.
[[nodiscard]] std::optional<std::vector<Vec2>> insetRing(std::span<const Vec2> ring, float inset);

// Extruded buildings, one mesh per material. Each building gets the height
// and roof that shapeBuilding() picks: a red-tile hip roof, or a flat
// concrete roof with a parapet.
// - Walls: the facade texture, in the building's wall color. Walls darken
//   toward the ground (grime) and when they face away from the sun.
// - Tiled roofs: the tiles run down each roof face, with each tile's lit
//   side toward the sun. Each house gets its own tile color, and a dark
//   ridge cap (Plain material).
// - Flat roofs: a concrete slab, and a parapet in the light parapet color.
[[nodiscard]] std::vector<MaterialMesh> buildBuildingMeshes(std::span<const MapBuilding> buildings);

// One bare earth rectangle under the whole map, kGroundMargin wider on every side.
[[nodiscard]] MaterialMesh buildGroundMesh(const CityInfo& city);

// Flat road ribbons with round joints, in draw order: paths first, then
// shared streets, roads, and big roads last. Bigger roads cover smaller ones
// where they meet.
[[nodiscard]] std::vector<MaterialMesh> buildRoadMeshes(std::span<const Road> roads);

// The draw step of each land use area. Where two areas that look different
// overlap, the one later in the file gets a higher step, so it is drawn on
// top. The file lists big areas first, so a small area inside a big one
// always shows (#32). Areas that do not overlap, or look the same, may share
// a step. Fewer steps mean fewer draw calls.
[[nodiscard]] std::vector<int> landUseDrawSteps(std::span<const LandUse> areas);

// Flat land use areas (parks, water, ...), in draw order (landUseDrawSteps).
[[nodiscard]] std::vector<MaterialMesh> buildLandUseMeshes(std::span<const LandUse> areas);

} // namespace haganav::core
