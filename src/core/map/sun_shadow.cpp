#include "core/map/sun_shadow.hpp"

#include "core/map/building_shape.hpp"
#include "core/map/triangulate.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Twice the signed area of a ground triangle. Positive when it is
// counter-clockwise seen from above.
float area2(Vec2 a, Vec2 b, Vec2 c) {
    return ((b.x - a.x) * (c.y - a.y)) - ((b.y - a.y) * (c.x - a.x));
}

// Adds a triangle, turned counter-clockwise if it is not. Swapping two
// corners flips the winding but keeps the same covered area. A sliver with
// no area covers nothing, so it is left out.
void addCounterClockwise(std::vector<GroundTriangle>& out, Vec2 a, Vec2 b, Vec2 c) {
    constexpr float kMinArea2 = 1e-6F; // square meters, times 2
    const float area = area2(a, b, c);
    if (std::abs(area) <= kMinArea2) {
        return;
    }
    if (area < 0.0F) {
        std::swap(b, c);
    }
    out.push_back({a, b, c});
}

// Adds the shadow of a flat polygon `height` meters above the ground: the
// polygon itself, moved by the sun. `indices` is its triangulation.
void addFlatShadow(std::vector<GroundTriangle>& out, std::span<const Vec2> ring,
                   std::span<const std::uint32_t> indices, float height) {
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
        addCounterClockwise(out, shadowPoint(ring[indices[i]], height),
                            shadowPoint(ring[indices[i + 1]], height),
                            shadowPoint(ring[indices[i + 2]], height));
    }
}

} // namespace

std::vector<GroundTriangle> buildingShadow(const MapBuilding& building) {
    std::vector<GroundTriangle> triangles;
    // Skip the same buildings as buildBuildingMeshes(): those are not drawn.
    if (building.footprint.size() < 3 || building.height <= 0.0F) {
        return triangles;
    }
    // The map format promises counter-clockwise rings, but a bad file could
    // break that promise. The triangulation needs it, so fix it here.
    std::vector<Vec2> ring = building.footprint;
    if (signedArea2(ring) < 0.0F) {
        std::ranges::reverse(ring);
    }
    const BuildingShape shape = shapeBuilding(building);

    // 1. The footprint, and the footprint moved to where the wall tops cast
    // their shadow. The building stands on the first one and hides it. It is
    // still part of the shade, so the triangles hold the whole shadow.
    const std::vector<std::uint32_t> indices = triangulate(ring);
    addFlatShadow(triangles, ring, indices, 0.0F);
    addFlatShadow(triangles, ring, indices, shape.wallHeight);

    // 2. One quad per wall, from the wall's foot to its shadow. On the sunny
    // side of the building the quad winds one way, and on the far side the
    // other way. addCounterClockwise() makes them all wind the same way.
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 c = ring[(i + 1) % ring.size()];
        const Vec2 cTop = shadowPoint(c, shape.wallHeight);
        const Vec2 aTop = shadowPoint(a, shape.wallHeight);
        addCounterClockwise(triangles, a, c, cTop);
        addCounterClockwise(triangles, a, cTop, aTop);
    }

    // 3. A hip roof rises above the walls. Each roof face lands on the ground
    // as a triangle. Today's sun is high: its rays are steeper than the roof
    // faces, so this part mostly falls inside the walls' shadow. A lower sun
    // (a later time of day) would push it further out, so we add it anyway.
    if (shape.roof == RoofShape::Hip) {
        // Render space has y up and z = -north. See groundToRender().
        const auto cast = [](Vec3 p) { return shadowPoint({p.x, -p.z}, p.y); };
        for (const Triangle3& face : hipRoofTriangles(ring, shape)) {
            addCounterClockwise(triangles, cast(face.a), cast(face.b), cast(face.c));
        }
    }
    return triangles;
}

MeshData buildShadowMesh(std::span<const MapBuilding> buildings) {
    MeshData mesh;
    for (const MapBuilding& building : buildings) {
        for (const GroundTriangle& t : buildingShadow(building)) {
            mesh.addTriangle(groundToRender(t.a, 0.0F), groundToRender(t.b, 0.0F),
                             groundToRender(t.c, 0.0F), kShadowCoverage);
        }
    }
    return mesh;
}

MeshData shadowOfMesh(const MeshData& mesh) {
    // A render-space point back on the ground plane (render z is minus
    // north), then moved along the sun's direction by its height.
    const auto press = [](Vec3 p) { return shadowPoint({p.x, -p.z}, p.y); };
    std::vector<GroundTriangle> triangles;
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        addCounterClockwise(triangles, press(mesh.positions[i]), press(mesh.positions[i + 1]),
                            press(mesh.positions[i + 2]));
    }
    MeshData shadow;
    for (const GroundTriangle& t : triangles) {
        shadow.addGroundTriangle(t.a, t.b, t.c, 0.0F, kShadowCoverage);
    }
    return shadow;
}

float sunShade(Vec2 facing) {
    // Shadows fall away from the sun, so the sun lies the other way.
    constexpr Vec2 kTowardSun{-kShadowPerMeter.x, -kShadowPerMeter.y};
    const float length = std::hypot(facing.x, facing.y) * std::hypot(kTowardSun.x, kTowardSun.y);
    if (length <= 0.0F) {
        return 1.0F;
    }
    const float cosine = ((facing.x * kTowardSun.x) + (facing.y * kTowardSun.y)) / length;
    return 1.0F - (kMaxSunDarkening * (1.0F - cosine) / 2.0F);
}

} // namespace haganav::core
