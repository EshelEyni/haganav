#include "game/city_renderer.hpp"

#include "core/map/city_mesh.hpp"
#include "core/map/sun_shadow.hpp"

#include <cstddef>
#include <cstring>
#include <optional>
#include <vector>

namespace haganav::game {

namespace {

constexpr Color kGround{218, 206, 182, 255}; // dry limestone dust
constexpr float kGroundMargin = 400.0F;      // meters of ground beyond the map edge

// Copies core mesh data into a raylib Model on the GPU.
//
// raylib frees mesh arrays with its own allocator in UnloadModel(), so the
// arrays must come from raylib's MemAlloc(), not from new or std::vector.
// Returns nothing if raylib cannot allocate the memory.
std::optional<Model> uploadModel(const core::MeshData& data) {
    const auto vertexCount = static_cast<int>(data.positions.size());
    Mesh mesh{};
    mesh.vertexCount = vertexCount;
    mesh.triangleCount = vertexCount / 3;
    const std::size_t positionBytes = data.positions.size() * sizeof(core::Vec3);
    const std::size_t colorBytes = data.colors.size() * sizeof(core::Rgba);
    mesh.vertices = static_cast<float*>(MemAlloc(static_cast<unsigned int>(positionBytes)));
    mesh.colors = static_cast<unsigned char*>(MemAlloc(static_cast<unsigned int>(colorBytes)));
    if (mesh.vertices == nullptr || mesh.colors == nullptr) {
        MemFree(mesh.vertices); // MemFree(nullptr) is safe, like free(nullptr)
        MemFree(mesh.colors);
        return std::nullopt;
    }
    // core::Vec3 is three floats and core::Rgba is four bytes, laid out like
    // raylib's arrays, so one memcpy each copies them.
    static_assert(sizeof(core::Vec3) == 3 * sizeof(float));
    static_assert(sizeof(core::Rgba) == 4);
    std::memcpy(mesh.vertices, data.positions.data(), positionBytes);
    std::memcpy(mesh.colors, data.colors.data(), colorBytes);
    UploadMesh(&mesh, false);
    return LoadModelFromMesh(mesh);
}

void drawLayer(const std::vector<Model>& layer) {
    for (const Model& model : layer) {
        DrawModel(model, Vector3{0.0F, 0.0F, 0.0F}, 1.0F, WHITE);
    }
}

} // namespace

CityRenderer::CityRenderer(const core::CityMap& map) {
    const core::Vec2 min = map.city.boundsMin;
    const core::Vec2 max = map.city.boundsMax;
    const core::Vec3 center =
        core::groundToRender({(min.x + max.x) / 2.0F, (min.y + max.y) / 2.0F}, 0.0F);
    groundCenter_ = Vector3{center.x, center.y, center.z};
    groundSize_ =
        Vector2{max.x - min.x + (2.0F * kGroundMargin), max.y - min.y + (2.0F * kGroundMargin)};

    // Room for every model first. Then push_back cannot throw (it never
    // has to grow), so an uploaded model can never be lost before the
    // destructor would see it.
    ground_.reserve(2);
    buildings_.reserve(1);
    shadows_.reserve(1);
    const auto upload = [](std::vector<Model>& layer, const core::MeshData& data) {
        if (data.positions.empty()) {
            return;
        }
        if (const std::optional<Model> model = uploadModel(data)) {
            layer.push_back(*model);
        }
    };
    upload(ground_, core::buildLandUseMesh(map.landuse));
    upload(ground_, core::buildRoadMesh(map.roads));
    upload(buildings_, core::buildBuildingMesh(map.buildings));
    upload(shadows_, core::buildShadowMesh(map.buildings));
}

CityRenderer::~CityRenderer() {
    for (const std::vector<Model>* layer : {&ground_, &buildings_, &shadows_}) {
        for (const Model& model : *layer) {
            UnloadModel(model);
        }
    }
}

void CityRenderer::draw(const Camera3D& camera) {
    // 1. Every building shadow goes into one mask, as plain coverage.
    shadowMask_.render(camera, [this] { drawLayer(shadows_); });

    // 2. The ground: the ground plane, land use, and roads.
    BeginMode3D(camera);
    DrawPlane(groundCenter_, groundSize_, kGround);
    drawLayer(ground_);
    EndMode3D();

    // 3. The mask darkens the ground, once. Later things such as cars and
    // people will be drawn after this, so the shade falls under them too.
    shadowMask_.blend();

    // 4. The buildings cover the mask where they stand. So shadows fall on
    // the ground only, never on walls or roofs.
    BeginMode3D(camera);
    drawLayer(buildings_);
    EndMode3D();
}

} // namespace haganav::game
