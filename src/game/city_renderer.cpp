#include "game/city_renderer.hpp"

#include "core/art/surface_textures.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/street_details.hpp"
#include "core/map/sun_shadow.hpp"

#include <rlgl.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::game {

namespace {

// Every surface texture is painted from this seed, so the city looks the
// same on every run.
constexpr std::uint32_t kTextureSeed = 1;

void drawModels(const std::vector<GpuModel>& models) {
    for (const GpuModel& model : models) {
        model.draw();
    }
}

// Uploads `image` to the GPU and returns the raylib texture. If the upload
// fails, the texture has id 0.
Texture2D uploadTexture(const core::ImageRgba& image) {
    // core::Rgba is 4 bytes in R, G, B, A order, like raylib's R8G8B8A8
    // format, so the pixels go to the GPU as they are.
    const std::span<const core::Rgba> pixels = image.pixels();
    Texture2D texture{};
    texture.id = rlLoadTexture(pixels.data(), image.width(), image.height(),
                               PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, 1);
    if (texture.id == 0) {
        TraceLog(LOG_WARNING, "TEXTURE: upload failed, the surface draws untextured");
        return texture;
    }
    texture.width = image.width();
    texture.height = image.height();
    texture.mipmaps = 1;
    texture.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
    GenTextureMipmaps(&texture);
    // Trilinear filtering blends between pixels and between mipmap sizes.
    SetTextureFilter(texture, TEXTURE_FILTER_TRILINEAR);
    // Repeat: a UV of 3.25 reads the same pixel as 0.25. World-space UVs
    // run far past 1, so this is what tiles the texture across the city.
    SetTextureWrap(texture, TEXTURE_WRAP_REPEAT);
    return texture;
}

} // namespace

// The member initializer list builds texture_ from the uploaded texture.
// So texture_ never needs an assignment. The old code assigned to it in the
// body, and MSVC 19.52's optimizer compiled that assignment wrong: release
// builds lost every texture and drew the surfaces white (#64).
GpuTexture::GpuTexture(const core::ImageRgba& image) : texture_(uploadTexture(image)) {
}

// raylib frees mesh arrays with its own allocator in UnloadModel(), so the
// arrays must come from raylib's MemAlloc(), not from new or std::vector.
GpuModel::GpuModel(const core::MeshData& data, const GpuTexture* texture) {
    if (data.positions.empty()) {
        return; // nothing to draw: stay invalid
    }
    if (data.uvs.size() != data.positions.size() || data.colors.size() != data.positions.size()) {
        // A core bug: every position needs one UV and one color.
        TraceLog(LOG_WARNING, "MODEL: mesh dropped: %d positions, %d UVs, %d colors",
                 static_cast<int>(data.positions.size()), static_cast<int>(data.uvs.size()),
                 static_cast<int>(data.colors.size()));
        return;
    }
    const auto vertexCount = static_cast<int>(data.positions.size());
    const std::size_t positionBytes = data.positions.size() * sizeof(core::Vec3);
    const std::size_t uvBytes = data.uvs.size() * sizeof(core::Vec2);
    const std::size_t colorBytes = data.colors.size() * sizeof(core::Rgba);
    Mesh mesh{};
    mesh.vertexCount = vertexCount;
    mesh.triangleCount = vertexCount / 3;
    mesh.vertices = static_cast<float*>(MemAlloc(static_cast<unsigned int>(positionBytes)));
    mesh.texcoords = static_cast<float*>(MemAlloc(static_cast<unsigned int>(uvBytes)));
    mesh.colors = static_cast<unsigned char*>(MemAlloc(static_cast<unsigned int>(colorBytes)));
    if (mesh.vertices == nullptr || mesh.texcoords == nullptr || mesh.colors == nullptr) {
        MemFree(mesh.vertices); // MemFree(nullptr) is safe, like free(nullptr)
        MemFree(mesh.texcoords);
        MemFree(mesh.colors);
        TraceLog(LOG_WARNING, "MODEL: mesh dropped: out of memory");
        return;
    }
    // core::Vec3 is three floats, core::Vec2 two, and core::Rgba four bytes,
    // laid out like raylib's arrays, so one memcpy each copies them.
    static_assert(sizeof(core::Vec3) == 3 * sizeof(float));
    static_assert(sizeof(core::Vec2) == 2 * sizeof(float));
    static_assert(sizeof(core::Rgba) == 4);
    std::memcpy(mesh.vertices, data.positions.data(), positionBytes);
    std::memcpy(mesh.texcoords, data.uvs.data(), uvBytes);
    std::memcpy(mesh.colors, data.colors.data(), colorBytes);
    UploadMesh(&mesh, false);
    model_ = LoadModelFromMesh(mesh);
    if (texture != nullptr && texture->texture().id != 0) {
        // A copy of the Texture2D struct: the model only borrows the GPU id.
        model_.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = texture->texture();
    }
}

GpuModel::~GpuModel() {
    if (valid()) {
        UnloadModel(model_); // frees the mesh, not the borrowed texture
    }
}

GpuModel::GpuModel(GpuModel&& other) noexcept : model_(std::exchange(other.model_, Model{})) {
}

GpuModel& GpuModel::operator=(GpuModel&& other) noexcept {
    if (this != &other) {
        if (valid()) {
            UnloadModel(model_);
        }
        model_ = std::exchange(other.model_, Model{});
    }
    return *this;
}

void GpuModel::draw() const {
    DrawModel(model_, Vector3{0.0F, 0.0F, 0.0F}, 1.0F, WHITE);
}

CityRenderer::CityRenderer(const core::CityMap& map) {
    // The flat layers, bottom to top.
    addModel(flatModels_, core::buildGroundMesh(map.city));
    for (const core::MaterialMesh& part : core::buildLandUseMeshes(map.landuse)) {
        addModel(flatModels_, part);
    }
    // Sidewalks and curbs go under the roads: each road covers their middle.
    for (const core::MaterialMesh& part : core::buildSidewalkAndCurbMeshes(map)) {
        addModel(flatModels_, part);
    }
    for (const core::MaterialMesh& part : core::buildRoadMeshes(map.roads)) {
        addModel(flatModels_, part);
    }
    for (const core::MaterialMesh& part : core::buildBuildingMeshes(map.buildings)) {
        addModel(solidModels_, part);
    }
    // The shadow shapes only need coverage, so they have no texture.
    addModel(shadowModels_, {core::Material::Plain, core::buildShadowMesh(map.buildings)});
    // One draw call per model. Weak GPUs (such as Intel UHD 630) need this to stay small.
    TraceLog(LOG_INFO, "CITY: %d models (draw calls), %d textures",
             static_cast<int>(flatModels_.size() + solidModels_.size() + shadowModels_.size()),
             static_cast<int>(textures_.size()));
}

const GpuTexture* CityRenderer::textureFor(core::Material material) {
    const std::optional<core::SurfaceTexture> surface = core::materialTexture(material);
    if (!surface) {
        return nullptr; // Plain: raylib's default white texture
    }
    // Upload each texture once, the first time a material needs it.
    // try_emplace builds the GpuTexture right inside the map.
    auto found = textures_.find(*surface);
    if (found == textures_.end()) {
        found =
            textures_.try_emplace(*surface, core::makeSurfaceTexture(*surface, kTextureSeed)).first;
    }
    return &found->second;
}

void CityRenderer::addModel(std::vector<GpuModel>& models, const core::MaterialMesh& part) {
    // A local RAII object: if push_back below throws, the destructor still
    // frees the GPU memory.
    GpuModel model(part.mesh, textureFor(part.material));
    if (model.valid()) {
        models.push_back(std::move(model));
    }
}

void CityRenderer::draw(const Camera3D& camera) {
    // 1. Every building shadow goes into one mask, as plain coverage. A map
    // with no buildings casts no shadow, so it skips the mask altogether.
    const bool hasShadows = !shadowModels_.empty();
    if (hasShadows) {
        shadowMask_.render(camera, [this] { drawModels(shadowModels_); });
    }

    // 2. The ground, land use, sidewalks, curbs and roads. These flat layers lie a few
    // centimeters apart. At a distance, the depth buffer cannot tell them
    // apart, and they would flicker ("z-fighting", #32). So they are drawn in
    // painter's order: each layer simply covers the ones drawn before it.
    // They write no depth, so the buildings drawn later always cover them.
    BeginMode3D(camera); // also draws anything still queued, before the change
    rlDisableDepthMask();
    drawModels(flatModels_);
    // Depth writes go back on at once. A clear only clears depth while depth
    // writes are on, and the next frame starts with clears (the screen and
    // the shadow mask).
    rlEnableDepthMask();
    EndMode3D();

    // 3. The mask darkens the ground, once. Later things such as cars and
    // people will be drawn after this, so the shade falls under them too.
    if (hasShadows) {
        shadowMask_.blend();
    }

    // 4. The buildings cover the mask where they stand. So shadows fall on
    // the ground only, never on walls or roofs.
    BeginMode3D(camera);
    drawModels(solidModels_);
    EndMode3D();
}

} // namespace haganav::game
