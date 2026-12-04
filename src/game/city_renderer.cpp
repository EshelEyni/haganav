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

#include <rlgl.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::game {

namespace {

// Every surface texture is painted from this seed, so the city looks the
// same on every run.
constexpr std::uint32_t kTextureSeed = 1;
// The plants grow from this seed, so they stand in the same spots every run.
constexpr std::uint32_t kPlantSeed = 1;
// The garden walls get their colors and heights from this seed.
constexpr std::uint32_t kWallSeed = 1;

void drawModels(const std::vector<GpuModel>& models) {
    for (const GpuModel& model : models) {
        model.draw();
    }
}

// The ground the camera sees. The camera looks straight down
// (core::kCameraPitchDegrees is 90), so it sits right above its target.
//
// Plant tiles are culled with this box. That is only safe for a camera that
// looks straight down: then a tall thing leans outward on screen, so its
// foot is in view whenever any part of it is. A tilted camera would make
// trees pop in at the screen edge. This check stops the build if the pitch
// ever changes, so the culling gets fixed at the same time.
static_assert(core::kCameraPitchDegrees == 90.0F, "plant culling assumes a straight-down camera");
core::GroundBox groundInView(const Camera3D& camera) {
    const float aspect =
        static_cast<float>(GetScreenWidth()) / static_cast<float>(std::max(GetScreenHeight(), 1));
    return core::groundInView({camera.target.x, -camera.target.z},
                              camera.position.y - camera.target.y, camera.fovy, aspect);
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

CityRenderer::CityRenderer(const core::CityMap& map) {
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
    // Walls go first: plants keep out of them.
    const std::vector<core::GardenWall> walls = addWallsAndLamps(map);
    addPlants(map, walls);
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

void CityRenderer::addPlants(const core::CityMap& map, std::span<const core::GardenWall> walls) {
    const double start = GetTime();
    const std::vector<core::Plant> plants = core::placePlants(map, kPlantSeed, walls);
    const double placed = GetTime();
    const core::ImageRgba atlas = core::makeCanopyAtlas(kTextureSeed);
    canopyTexture_.emplace(atlas);
    canopyShadowTexture_.emplace(core::canopySilhouette(atlas));
    std::size_t triangles = 0;
    for (const core::PlantTile& tile : core::buildPlantTiles(plants)) {
        PlantTileModels& models = plantTiles_.emplace_back();
        models.bounds = tile.bounds;
        addModel(models.trunks, tile.meshes.trunks, nullptr);
        addModel(models.canopies, tile.meshes.canopies, &*canopyTexture_);
        addModel(models.shadows, tile.meshes.shadows, &*canopyShadowTexture_);
        triangles += tile.meshes.trunks.triangleCount() + tile.meshes.canopies.triangleCount() +
                     tile.meshes.shadows.triangleCount();
    }
    std::array<int, core::kPlantKindCount> kinds{};
    for (const core::Plant& plant : plants) {
        ++kinds.at(static_cast<std::size_t>(plant.kind));
    }
    TraceLog(LOG_INFO,
             "PLANTS: %d (%d trees, %d palms, %d bushes, %d bougainvillea) placed in %.0f ms, "
             "%d triangles in %d tiles",
             static_cast<int>(plants.size()), kinds[0], kinds[1], kinds[2], kinds[3],
             (placed - start) * 1000.0, static_cast<int>(triangles),
             static_cast<int>(plantTiles_.size()));
}

std::vector<core::GardenWall> CityRenderer::addWallsAndLamps(const core::CityMap& map) {
    const double start = GetTime();
    std::vector<core::GardenWall> walls = core::placeGardenWalls(map, kWallSeed);
    const std::vector<core::StreetLamp> lamps = core::placeStreetLamps(map);
    const double placed = GetTime();
    std::size_t triangles = 0;
    for (const core::WallLampTile& tile : core::buildWallLampTiles(walls, lamps)) {
        WallLampTileModels& models = wallLampTiles_.emplace_back();
        models.bounds = tile.bounds;
        addModel(models.solids, tile.meshes.solids, nullptr);
        addModel(models.shadows, tile.meshes.shadows, nullptr);
        triangles += tile.meshes.solids.triangleCount() + tile.meshes.shadows.triangleCount();
    }
    TraceLog(LOG_INFO,
             "WALLS AND LAMPS: %d wall runs, %d lamps placed in %.0f ms, %d triangles in %d tiles",
             static_cast<int>(walls.size()), static_cast<int>(lamps.size()),
             (placed - start) * 1000.0, static_cast<int>(triangles),
             static_cast<int>(wallLampTiles_.size()));
    return walls;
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
                            const GpuTexture* texture) {
    // A local RAII object: if push_back below throws, the destructor still
    // frees the GPU memory.
    GpuModel model(mesh, texture);
    if (model.valid()) {
        models.push_back(std::move(model));
    }
}

void CityRenderer::draw(const Camera3D& camera, const std::function<void()>& moreShadows) {
    // Roof props, plants, walls and lamps are drawn only for the tiles the
    // camera can see.
    const core::GroundBox view = groundInView(camera);
    const auto forTilesInView = [&](const auto& tiles, const auto& drawTile) {
        for (const auto& tile : tiles) {
            if (core::overlaps(tile.bounds, view)) {
                drawTile(tile);
            }
        }
    };

    // 1. Every building, plant, wall, lamp and player shadow goes into one
    // mask, as plain coverage. With nothing that casts a shadow, skip the mask.
    // A std::function converts to true when it holds something to call.
    const bool hasShadows = !shadowModels_.empty() || !plantTiles_.empty() ||
                            !wallLampTiles_.empty() || static_cast<bool>(moreShadows);
    if (hasShadows) {
        shadowMask_.render(camera, [&] {
            drawModels(shadowModels_);
            forTilesInView(plantTiles_,
                           [](const PlantTileModels& tile) { drawModels(tile.shadows); });
            forTilesInView(wallLampTiles_,
                           [](const WallLampTileModels& tile) { drawModels(tile.shadows); });
            if (moreShadows) {
                moreShadows();
            }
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

    // 4. The buildings, their roof props, the trunks, walls and lamps cover
    // the mask where they stand. So shadows fall on the ground only, never on
    // walls or roofs.
    BeginMode3D(camera);
    drawModels(solidModels_);
    forTilesInView(roofPropTiles_, [](const RoofPropTileModel& tile) { drawModels(tile.models); });
    forTilesInView(plantTiles_, [](const PlantTileModels& tile) { drawModels(tile.trunks); });
    forTilesInView(wallLampTiles_, [](const WallLampTileModels& tile) { drawModels(tile.solids); });
    // 5. The canopies come after the mask, so their own shadow never darkens
    // them. Their edges are see-through, so they write no depth: a clear
    // corner must not hide a lower canopy drawn after it. Core sorts each
    // tile's canopies lowest first, so a higher canopy still covers a lower
    // one. They do test depth, so a higher roof still hides a canopy below it.
    rlDisableDepthMask();
    forTilesInView(plantTiles_, [](const PlantTileModels& tile) { drawModels(tile.canopies); });
    rlEnableDepthMask();
    EndMode3D();
}

} // namespace haganav::game
