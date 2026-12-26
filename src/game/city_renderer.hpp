#pragma once

#include "core/art/surface_textures.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/city_props.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/plants.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "game/gpu_resources.hpp"
#include "game/shadow_mask.hpp"

#include <raylib.h>

#include <cstddef>
#include <map>
#include <optional>
#include <span>
#include <vector>

namespace haganav::game {

// The ground that `camera` sees, in map meters. It fits the camera of
// core::computeCameraPose(), which looks straight down.
[[nodiscard]] core::GroundBox groundInView(const Camera3D& camera);

// One surface texture in GPU memory. The constructor uploads it, and the
// UniqueTexture member frees it (RAII). Models borrow its GPU id, and
// CityRenderer hands out pointers to it. So it stays where it is made: its
// moves are deleted, and it is built in place (in a map).
class GpuTexture {
public:
    // Uploads `image` with mipmaps: smaller copies that the GPU uses when the
    // camera is far away, so the texture does not shimmer. The texture
    // repeats past its edges and is filtered smoothly.
    explicit GpuTexture(const core::ImageRgba& image);
    // Uploads ready-made mipmaps: `levels` is an image and its smaller copies,
    // biggest first (core::mipChain). The GPU uses these sizes and no smaller
    // ones. The texture stops at its edges instead of repeating, and is
    // filtered smoothly. The canopy atlas uses this, so its pictures never
    // bleed into each other (see core::kCanopyMipLevels).
    explicit GpuTexture(std::span<const core::ImageRgba> levels);
    ~GpuTexture() = default;

    GpuTexture(const GpuTexture&) = delete;
    GpuTexture& operator=(const GpuTexture&) = delete;
    GpuTexture(GpuTexture&&) = delete;
    GpuTexture& operator=(GpuTexture&&) = delete;

    [[nodiscard]] const Texture2D& texture() const { return texture_.get(); }

private:
    UniqueTexture texture_; // id 0 means "no texture"
};

// One mesh in GPU memory, as a raylib Model. RAII like GpuTexture, but it
// can move: a move hands the model over and leaves the old object empty.
// That lets a std::vector hold models. The model only borrows its texture:
// the GpuTexture must outlive it.
class GpuModel {
public:
    // Uploads `data`, to draw with `texture` times the vertex colors. A null
    // texture draws the vertex colors alone. Check valid() afterwards: it is
    // false for an empty mesh, or when raylib cannot get the memory.
    // `shader`, if set and valid, draws the model instead of raylib's default
    // shader. Like the texture, the model only borrows it: it must outlive
    // the model.
    GpuModel(const core::MeshData& data, const GpuTexture* texture,
             const UniqueShader* shader = nullptr);
    ~GpuModel();

    GpuModel(const GpuModel&) = delete;
    GpuModel& operator=(const GpuModel&) = delete;
    GpuModel(GpuModel&& other) noexcept;
    GpuModel& operator=(GpuModel&& other) noexcept;

    [[nodiscard]] bool valid() const { return model_.meshCount > 0; }

    void draw() const;

private:
    Model model_{}; // meshCount 0 means "nothing uploaded"
};

// Draws a loaded city: the ground, land use, sidewalks, curbs, roads, road
// paint, sun shadows, buildings, plants (trees, palms, bushes and
// bougainvillea), garden walls and street lamps.
//
// The constructor builds every mesh once and uploads it to the GPU, one
// model per material. Drawing a frame then only sends a few dozen draw
// calls, not 100,000 triangles' worth of work each frame. It needs an open
// window (a GPU context).
//
// This class owns GPU memory through its members, which free themselves
// (RAII). Copying is deleted, so the memory can never be freed twice.
class CityRenderer {
public:
    // `props` are the walls, plants and lamps placed on `map`
    // (core::placeCityProps). The world gets the same props, so what the
    // player bumps into is what the screen shows.
    CityRenderer(const core::CityMap& map, const core::CityProps& props);

    CityRenderer(const CityRenderer&) = delete;
    CityRenderer& operator=(const CityRenderer&) = delete;
    CityRenderer(CityRenderer&&) = delete;
    CityRenderer& operator=(CityRenderer&&) = delete;
    ~CityRenderer() = default;

    // Draws the city seen from `camera`, with the sun shadows on the ground.
    // Call it between BeginDrawing() and EndDrawing(), outside BeginMode3D:
    // it runs its own 3D passes, with the shadow mask between them.
    // `moverShadows` are this frame's shadows of things that can move, such
    // as cars, in core::kShadowCoverage. They go into the one mask with the
    // rest, so where two shadows overlap the ground is not darker.
    // `groundMarks` are this frame's marks that lie flat on the ground, such
    // as the stains under dead people. They cover the roads, and shadows fall
    // on them, as on the rest of the ground.
    void draw(const Camera3D& camera, const core::MeshData& moverShadows,
              const core::MeshData& groundMarks);

private:
    // The texture for `material`, uploaded on first use. Null for Plain.
    const GpuTexture* textureFor(core::Material material);
    // Uploads one mesh, with its material's texture, to the end of `models`.
    void addModel(std::vector<GpuModel>& models, const core::MaterialMesh& part);
    // Uploads one mesh, drawn with `texture` (null: none) and `shader` (null:
    // raylib's default), to the end of `models`.
    static void addModel(std::vector<GpuModel>& models, const core::MeshData& mesh,
                         const GpuTexture* texture, const UniqueShader* shader = nullptr);
    // Uploads the plants' meshes, textures and canopy shader.
    void addPlants(std::span<const core::Plant> plants);
    // Uploads the garden walls' and street lamps' meshes.
    void addWallsAndLamps(std::span<const core::GardenWall> walls,
                          std::span<const core::StreetLamp> lamps);

    // The models of one plant tile (see core::PlantTile). Each list holds one
    // model, or none when the tile has nothing of that sort.
    struct PlantTileModels {
        core::GroundBox bounds;
        std::vector<GpuModel> trunks;
        std::vector<GpuModel> canopies;
        std::vector<GpuModel> shadows;
    };
    // Uploads plant tiles `tileSize` meters wide to the end of `tiles`, with
    // or without trunks. Returns how many triangles they hold.
    std::size_t addPlantTiles(std::vector<PlantTileModels>& tiles,
                              std::span<const core::Plant> plants, float tileSize, bool withTrunks);
    // The models of one wall and lamp tile (see core::WallLampTile).
    struct WallLampTileModels {
        core::GroundBox bounds;
        std::vector<GpuModel> solids;
        std::vector<GpuModel> shadows;
    };

    // C++ destroys members in reverse order. The textures are declared first,
    // so they are freed last, after every model that borrows them.
    std::map<core::SurfaceTexture, GpuTexture> textures_;
    std::optional<GpuTexture> canopyTexture_;       // the canopy atlas
    std::optional<GpuTexture> canopyShadowTexture_; // its white silhouette, for the mask
    // Drops the see-through canopy pixels, so canopies can write depth.
    // Declared before the models that borrow it, like the textures.
    std::optional<UniqueShader> canopyShader_;
    std::vector<GpuModel> flatModels_;   // ground, land use, sidewalks, curbs, roads, paint
    std::vector<GpuModel> solidModels_;  // buildings
    std::vector<GpuModel> shadowModels_; // shadow shapes, drawn only into the mask
    // The plant tiles near the ground, with everything. Then the far ones for
    // a high camera: bigger, with no trunks (see core::kFarPlantTileSize).
    std::vector<PlantTileModels> plantTiles_;
    std::vector<PlantTileModels> farPlantTiles_;
    // The rooftop props of one tile (see core::RoofPropTile): one model.
    struct RoofPropTileModel {
        core::GroundBox bounds;
        std::vector<GpuModel> models; // one, or none if the upload failed
    };
    std::vector<RoofPropTileModel> roofPropTiles_;
    std::vector<WallLampTileModels> wallLampTiles_;
    ShadowMask shadowMask_;
};

} // namespace haganav::game
