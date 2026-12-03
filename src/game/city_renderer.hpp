#pragma once

#include "core/art/surface_textures.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "game/gpu_resources.hpp"
#include "game/shadow_mask.hpp"

#include <raylib.h>

#include <map>
#include <vector>

namespace haganav::game {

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
    GpuModel(const core::MeshData& data, const GpuTexture* texture);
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

// Draws a loaded city: the ground, land use, streets (sidewalks, curbs,
// roads, road paint), sun shadows, and buildings.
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
    explicit CityRenderer(const core::CityMap& map);

    CityRenderer(const CityRenderer&) = delete;
    CityRenderer& operator=(const CityRenderer&) = delete;
    CityRenderer(CityRenderer&&) = delete;
    CityRenderer& operator=(CityRenderer&&) = delete;
    ~CityRenderer() = default;

    // Draws the city seen from `camera`, with the sun shadows on the ground.
    // Call it between BeginDrawing() and EndDrawing(), outside BeginMode3D:
    // it runs its own 3D passes, with the shadow mask between them.
    void draw(const Camera3D& camera);

private:
    // The texture for `material`, uploaded on first use. Null for Plain.
    const GpuTexture* textureFor(core::Material material);
    // Uploads one mesh, with its material's texture, to the end of `models`.
    void addModel(std::vector<GpuModel>& models, const core::MaterialMesh& part);

    // C++ destroys members in reverse order. The textures are declared first,
    // so they are freed last, after every model that borrows them.
    std::map<core::SurfaceTexture, GpuTexture> textures_;
    std::vector<GpuModel> flatModels_;   // ground, land use, streets: bottom to top
    std::vector<GpuModel> solidModels_;  // buildings
    std::vector<GpuModel> shadowModels_; // shadow shapes, drawn only into the mask
    ShadowMask shadowMask_;
};

} // namespace haganav::game
