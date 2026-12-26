#include "game/city_renderer.hpp"

#include "core/art/canopy_textures.hpp"
#include "core/art/surface_textures.hpp"
#include "core/camera_rig.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/plants.hpp"
#include "core/map/rooftop_props.hpp"
#include "core/map/street_details.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "game/triangle_drawing.hpp"

#include <rlgl.h>

#include <algorithm>
#include <array>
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

// The canopy pixel shader, in GLSL: the GPU's own small C-like language.
// raylib's default vertex shader runs first. It hands over each pixel's
// texture coordinate and vertex color under these names.
//
// A pixel less than half solid is dropped ("discard"). It writes no color
// and no depth, so what lies under it still shows. Every other pixel writes
// depth, so it covers whatever is drawn under it later, at any height. Its
// alpha still mixes it softly over what was drawn before.
//
// The C++ raw string literal R"(...)" keeps the GLSL as it is written:
// line breaks and all, with no escapes needed.
constexpr const char* kCanopyShader = R"(#version 330
in vec2 fragTexCoord;
in vec4 fragColor;
uniform sampler2D texture0;
uniform vec4 colDiffuse;
out vec4 finalColor;
void main() {
    vec4 texel = texture(texture0, fragTexCoord);
    if (texel.a < 0.5) {
        discard;
    }
    finalColor = texel * colDiffuse * fragColor;
}
)";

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

// Uploads `levels`, an image and its smaller copies, as one texture with
// those mipmaps and no others. If the upload fails, the texture has id 0.
Texture2D uploadMipChain(std::span<const core::ImageRgba> levels) {
    Texture2D texture{};
    if (levels.empty()) {
        return texture;
    }
    const int width = levels.front().width();
    const int height = levels.front().height();
    // rlLoadTexture reads every level from one block of memory, biggest
    // first, each half the size of the one before. So check the sizes, and
    // copy the levels one after another into one vector.
    std::vector<core::Rgba> pixels;
    int levelWidth = width;
    int levelHeight = height;
    for (const core::ImageRgba& level : levels) {
        if (level.width() != levelWidth || level.height() != levelHeight) {
            TraceLog(LOG_WARNING,
                     "TEXTURE: mipmap sizes do not halve, the surface draws untextured");
            return texture;
        }
        pixels.insert(pixels.end(), level.pixels().begin(), level.pixels().end());
        levelWidth = std::max(levelWidth / 2, 1);
        levelHeight = std::max(levelHeight / 2, 1);
    }
    const auto count = static_cast<int>(levels.size());
    texture.id =
        rlLoadTexture(pixels.data(), width, height, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, count);
    if (texture.id == 0) {
        TraceLog(LOG_WARNING, "TEXTURE: upload failed, the surface draws untextured");
        return texture;
    }
    texture.width = width;
    texture.height = height;
    texture.mipmaps = count; // rlLoadTexture tells the GPU to use no smaller level
    texture.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
    SetTextureFilter(texture, TEXTURE_FILTER_TRILINEAR);
    // Clamp: a UV past an edge reads the edge pixel. With repeat, the GPU's
    // blending at the left edge would read pixels from the right edge too.
    SetTextureWrap(texture, TEXTURE_WRAP_CLAMP);
    return texture;
}

} // namespace

// The ground the camera sees. The camera looks straight down
// (core::kCameraPitchDegrees is 90), so it sits right above its target.
//
// Plant tiles and cars are culled with this box. That is only safe for a
// camera that looks straight down: then a tall thing leans outward on
// screen, so its foot is in view whenever any part of it is. A tilted camera
// would make trees and cars pop in at the screen edge. This check stops the
// build if the pitch ever changes, so the culling gets fixed at the same time.
static_assert(core::kCameraPitchDegrees == 90.0F, "culling assumes a straight-down camera");
core::GroundBox groundInView(const Camera3D& camera) {
    const float aspect =
        static_cast<float>(GetScreenWidth()) / static_cast<float>(std::max(GetScreenHeight(), 1));
    return core::groundInView({camera.target.x, -camera.target.z},
                              camera.position.y - camera.target.y, camera.fovy, aspect);
}

// The member initializer list builds texture_ from the uploaded texture.
// So texture_ never needs an assignment. The old code assigned to it in the
// body, and MSVC 19.52's optimizer compiled that assignment wrong: release
// builds lost every texture and drew the surfaces white (#64).
GpuTexture::GpuTexture(const core::ImageRgba& image) : texture_(uploadTexture(image)) {
}

GpuTexture::GpuTexture(std::span<const core::ImageRgba> levels) : texture_(uploadMipChain(levels)) {
}

// raylib frees mesh arrays with its own allocator in UnloadModel(), so the
// arrays must come from raylib's MemAlloc(), not from new or std::vector.
GpuModel::GpuModel(const core::MeshData& data, const GpuTexture* texture,
                   const UniqueShader* shader) {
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
    if (shader != nullptr && shader->valid()) {
        // A copy of the Shader struct: the model only borrows the GPU program.
        model_.materials[0].shader = shader->get();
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
    if (this != &other) { // moving into itself must not free the model
        // Take the new model first, then free the old one. The other order
        // (UnloadModel(), then std::exchange) is correct C++ too, but MSVC
        // 19.52 with /O2 compiled it wrong in UniqueTexture when `other` was
        // a temporary: the member ended up empty, and the GPU data leaked (#64).
        const Model incoming = std::exchange(other.model_, Model{});
        if (valid()) {
            UnloadModel(model_);
        }
        model_ = incoming;
    }
    return *this;
}

void GpuModel::draw() const {
    DrawModel(model_, Vector3{0.0F, 0.0F, 0.0F}, 1.0F, WHITE);
}

CityRenderer::CityRenderer(const core::CityMap& map, const core::CityProps& props) {
    // The flat layers, bottom to top.
    addModel(flatModels_, core::buildGroundMesh(map.city));
    for (const core::MaterialMesh& part : core::buildLandUseMeshes(map.landuse)) {
        addModel(flatModels_, part);
    }
    // Sidewalks and curbs go under the roads: each road covers their middle.
    // The road paint goes on top of the roads.
    const core::StreetMeshes streets = core::buildStreetMeshes(map);
    std::array<int, 3> triangles{};
    const std::array groups{&streets.underRoads, &streets.roads, &streets.overRoads};
    for (std::size_t g = 0; g < groups.size(); ++g) {
        for (const core::MaterialMesh& part : *groups.at(g)) {
            addModel(flatModels_, part);
            triangles.at(g) += static_cast<int>(part.mesh.triangleCount());
        }
    }
    TraceLog(LOG_INFO, "STREETS: %d sidewalk and curb, %d road, %d paint triangles", triangles[0],
             triangles[1], triangles[2]);
    for (const core::MaterialMesh& part : core::buildBuildingMeshes(map.buildings)) {
        addModel(solidModels_, part);
    }
    // Solar water heaters and AC units on the roofs, one model per tile.
    std::size_t propTriangles = 0;
    for (const core::RoofPropTile& tile : core::buildRoofPropTiles(map.buildings)) {
        RoofPropTileModel& models = roofPropTiles_.emplace_back();
        models.bounds = tile.bounds;
        addModel(models.models, tile.mesh, nullptr); // Plain: vertex colors only
        propTriangles += tile.mesh.triangleCount();
    }
    TraceLog(LOG_INFO, "ROOF PROPS: %d triangles in %d tiles", static_cast<int>(propTriangles),
             static_cast<int>(roofPropTiles_.size()));
    // The shadow shapes only need coverage, so they have no texture.
    addModel(shadowModels_, {core::Material::Plain, core::buildShadowMesh(map.buildings)});
    addWallsAndLamps(props.walls, props.lamps);
    addPlants(props.plants);
    // One draw call per model. Weak GPUs (such as Intel UHD 630) need this to stay small.
    // Plant tiles add up to 3 more each, roof prop tiles 1 more each, and
    // wall and lamp tiles up to 2 more each, but only for the few tiles in view.
    // The texture count adds the canopy atlas and its silhouette, but only
    // the ones that uploaded. A failed upload leaves texture id 0.
    const auto uploaded = [](const std::optional<GpuTexture>& texture) {
        return texture.has_value() && texture->texture().id != 0 ? 1 : 0;
    };
    TraceLog(LOG_INFO, "CITY: %d models (draw calls), %d textures",
             static_cast<int>(flatModels_.size() + solidModels_.size() + shadowModels_.size()),
             static_cast<int>(textures_.size()) + uploaded(canopyTexture_) +
                 uploaded(canopyShadowTexture_));
}

void CityRenderer::addPlants(std::span<const core::Plant> plants) {
    // The GPU gets the atlas at a few sizes, and never a smaller one, so the
    // pictures never bleed into each other (see core::kCanopyMipLevels).
    const core::ImageRgba atlas = core::makeCanopyAtlas(kTextureSeed);
    canopyTexture_.emplace(core::mipChain(atlas, core::kCanopyMipLevels));
    canopyShadowTexture_.emplace(
        core::mipChain(core::canopySilhouette(atlas), core::kCanopyMipLevels));
    canopyShader_.emplace(kCanopyShader);
    if (!canopyShader_->valid()) {
        TraceLog(LOG_WARNING, "canopy shader did not compile: canopies write no depth");
    }
    const std::size_t triangles = addPlantTiles(plantTiles_, plants, core::kPlantTileSize, true);
    const std::size_t farTriangles =
        addPlantTiles(farPlantTiles_, plants, core::kFarPlantTileSize, false);
    std::array<int, core::kPlantKindCount> kinds{};
    for (const core::Plant& plant : plants) {
        ++kinds.at(static_cast<std::size_t>(plant.kind));
    }
    TraceLog(LOG_INFO,
             "PLANTS: %d (%d trees, %d palms, %d bushes, %d bougainvillea), "
             "%d triangles in %d tiles, far: %d triangles in %d tiles",
             static_cast<int>(plants.size()), kinds[0], kinds[1], kinds[2], kinds[3],
             static_cast<int>(triangles), static_cast<int>(plantTiles_.size()),
             static_cast<int>(farTriangles), static_cast<int>(farPlantTiles_.size()));
}

std::size_t CityRenderer::addPlantTiles(std::vector<PlantTileModels>& tiles,
                                        std::span<const core::Plant> plants, float tileSize,
                                        bool withTrunks) {
    std::size_t triangles = 0;
    for (const core::PlantTile& tile : core::buildPlantTiles(plants, tileSize)) {
        PlantTileModels& models = tiles.emplace_back();
        models.bounds = tile.bounds;
        if (withTrunks) {
            addModel(models.trunks, tile.meshes.trunks, nullptr);
            triangles += tile.meshes.trunks.triangleCount();
        }
        addModel(models.canopies, tile.meshes.canopies, &*canopyTexture_, &*canopyShader_);
        addModel(models.shadows, tile.meshes.shadows, &*canopyShadowTexture_);
        triangles += tile.meshes.canopies.triangleCount() + tile.meshes.shadows.triangleCount();
    }
    return triangles;
}

void CityRenderer::addWallsAndLamps(std::span<const core::GardenWall> walls,
                                    std::span<const core::StreetLamp> lamps) {
    std::size_t triangles = 0;
    for (const core::WallLampTile& tile : core::buildWallLampTiles(walls, lamps)) {
        WallLampTileModels& models = wallLampTiles_.emplace_back();
        models.bounds = tile.bounds;
        addModel(models.solids, tile.meshes.solids, nullptr);
        addModel(models.shadows, tile.meshes.shadows, nullptr);
        triangles += tile.meshes.solids.triangleCount() + tile.meshes.shadows.triangleCount();
    }
    TraceLog(LOG_INFO, "WALLS AND LAMPS: %d wall runs, %d lamps, %d triangles in %d tiles",
             static_cast<int>(walls.size()), static_cast<int>(lamps.size()),
             static_cast<int>(triangles), static_cast<int>(wallLampTiles_.size()));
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
    addModel(models, part.mesh, textureFor(part.material));
}

void CityRenderer::addModel(std::vector<GpuModel>& models, const core::MeshData& mesh,
                            const GpuTexture* texture, const UniqueShader* shader) {
    // A local RAII object: if push_back below throws, the destructor still
    // frees the GPU memory.
    GpuModel model(mesh, texture, shader);
    if (model.valid()) {
        models.push_back(std::move(model));
    }
}

void CityRenderer::draw(const Camera3D& camera, const core::MeshData& moverShadows,
                        const core::MeshData& groundMarks) {
    // Roof props, plants, walls and lamps are drawn only for the tiles the
    // camera can see.
    const core::GroundBox view = groundInView(camera);
    // High up, the far plant tiles draw the same canopies and shadows with
    // far fewer draw calls (see core::kFarPlantTileSize).
    const std::vector<PlantTileModels>& plantTiles =
        core::useFarPlantTiles(camera.position.y - camera.target.y) ? farPlantTiles_ : plantTiles_;
    const auto forTilesInView = [&](const auto& tiles, const auto& drawTile) {
        for (const auto& tile : tiles) {
            if (core::overlaps(tile.bounds, view)) {
                drawTile(tile);
            }
        }
    };

    // 1. Every building, plant, wall, lamp and car shadow goes into one mask,
    // as plain coverage. With nothing that casts a shadow, skip the mask.
    const bool hasShadows = !shadowModels_.empty() || !plantTiles_.empty() ||
                            !wallLampTiles_.empty() || !moverShadows.positions.empty();
    if (hasShadows) {
        shadowMask_.render(camera, [&] {
            drawModels(shadowModels_);
            forTilesInView(plantTiles,
                           [](const PlantTileModels& tile) { drawModels(tile.shadows); });
            forTilesInView(wallLampTiles_,
                           [](const WallLampTileModels& tile) { drawModels(tile.shadows); });
            drawTriangles(moverShadows);
        });
    }

    // 2. The ground, land use, sidewalks, curbs, roads and road paint. These
    // flat layers lie a few centimeters apart. At a distance, the depth
    // buffer cannot tell them apart, and they would flicker ("z-fighting",
    // #32). So they are drawn in painter's order: each layer simply covers
    // the ones drawn before it.
    // They write no depth, so the buildings drawn later always cover them.
    BeginMode3D(camera); // also draws anything still queued, before the change
    rlDisableDepthMask();
    drawModels(flatModels_);
    if (!groundMarks.positions.empty()) {
        drawTriangles(groundMarks);
        rlDrawRenderBatchActive(); // raylib queued them: draw them before the change below
    }
    // Depth writes go back on at once. A clear only clears depth while depth
    // writes are on, and the next frame starts with clears (the screen and
    // the shadow mask).
    rlEnableDepthMask();
    EndMode3D();

    // 3. The mask darkens the ground, once. The cars and the player are
    // drawn after this, so the shade falls under them, never on them.
    if (hasShadows) {
        shadowMask_.blend();
    }

    // 4. The buildings, their roof props, the trunks, walls and lamps cover
    // the mask where they stand. So shadows fall on the ground only, never on
    // walls or roofs.
    BeginMode3D(camera);
    drawModels(solidModels_);
    forTilesInView(roofPropTiles_, [](const RoofPropTileModel& tile) { drawModels(tile.models); });
    forTilesInView(plantTiles, [](const PlantTileModels& tile) { drawModels(tile.trunks); });
    forTilesInView(wallLampTiles_, [](const WallLampTileModels& tile) { drawModels(tile.solids); });
    // 5. The canopies come after the mask, so their own shadow never darkens
    // them. They test depth, so a higher roof still hides a canopy below it.
    // The canopy shader drops their see-through pixels, and the rest write
    // depth. So a higher canopy covers a lower one, even across two tiles,
    // and a canopy hides what is drawn under it later, such as the player.
    // If the shader did not compile, the canopies write no depth instead: a
    // clear corner must not hide what is drawn after it. Core sorts each
    // tile's canopies lowest first, so a higher one still covers a lower one.
    const bool canopyDepth = canopyShader_.has_value() && canopyShader_->valid();
    if (!canopyDepth) {
        rlDisableDepthMask();
    }
    forTilesInView(plantTiles, [](const PlantTileModels& tile) { drawModels(tile.canopies); });
    rlEnableDepthMask();
    EndMode3D();
}

} // namespace haganav::game
