#include "core/map/city_mesh.hpp"

#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

namespace {

// Haganav's city palette: warm limestone, sun-bleached plaster, and dusty greens.
constexpr std::array<Rgba, 6> kBuildingPalette{{
    {226, 214, 190, 255}, // limestone
    {236, 228, 212, 255}, // white plaster
    {204, 184, 156, 255}, // sand
    {184, 196, 190, 255}, // pale sage
    {214, 170, 140, 255}, // clay
    {190, 196, 210, 255}, // concrete blue-grey
}};
constexpr Rgba kRoofTint{250, 244, 232, 255};

// Direction of the sun, used to shade walls. It comes from the south-west,
// and points from the ground toward the sun (render space, y up).
constexpr Vec3 kSun{-0.45F, 0.80F, 0.40F};

Rgba scale(Rgba c, float factor) {
    const auto channel = [factor](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::clamp(static_cast<float>(v) * factor, 0.0F, 255.0F));
    };
    return {channel(c.r), channel(c.g), channel(c.b), c.a};
}

Rgba multiply(Rgba c, Rgba tint) {
    const auto channel = [](std::uint8_t a, std::uint8_t b) {
        return static_cast<std::uint8_t>((static_cast<unsigned>(a) * b) / 255U);
    };
    return {channel(c.r, tint.r), channel(c.g, tint.g), channel(c.b, tint.b), c.a};
}

// Brightness of a surface with the given unit normal.
float shade(Vec3 normal) {
    const float len = std::sqrt((kSun.x * kSun.x) + (kSun.y * kSun.y) + (kSun.z * kSun.z));
    const float dot = ((normal.x * kSun.x) + (normal.y * kSun.y) + (normal.z * kSun.z)) / len;
    return 0.62F + (0.38F * std::max(0.0F, dot));
}

Rgba buildingColor(const MapBuilding& b) {
    // The same building always gets the same color: pick by OSM id.
    // Converting to unsigned is always defined (it wraps), while -osmId would
    // overflow, which is undefined behavior, for the smallest int64 value.
    const auto index = static_cast<std::uint64_t>(b.osmId) % kBuildingPalette.size();
    return kBuildingPalette.at(static_cast<std::size_t>(index));
}

bool isMajorRoad(std::string_view kind) {
    return kind == "motorway" || kind == "trunk" || kind == "primary" || kind == "secondary" ||
           kind.ends_with("_link");
}

Rgba roadColor(const Road& road) {
    if (!road.drivable) {
        return {196, 186, 168, 255}; // pale paving
    }
    if (isMajorRoad(road.kind)) {
        return {70, 72, 80, 255}; // dark asphalt
    }
    return {92, 94, 100, 255}; // lighter asphalt
}

float roadHeight(const Road& road) {
    if (!road.drivable) {
        return kPathLayerHeight;
    }
    return isMajorRoad(road.kind) ? kMajorRoadLayerHeight : kRoadLayerHeight;
}

Rgba landUseColor(LandUseKind kind) {
    switch (kind) {
    case LandUseKind::Residential:
        return {214, 204, 184, 255};
    case LandUseKind::Commercial:
        return {222, 196, 182, 255};
    case LandUseKind::Industrial:
        return {200, 196, 200, 255};
    case LandUseKind::Park:
        return {150, 176, 112, 255};
    case LandUseKind::Grass:
        return {170, 186, 120, 255};
    case LandUseKind::Forest:
        return {110, 140, 92, 255};
    case LandUseKind::Farmland:
        return {196, 190, 128, 255};
    case LandUseKind::Water:
        return {96, 150, 180, 255};
    }
    return {214, 204, 184, 255};
}

// The mesh code needs counter-clockwise rings. The map format promises
// that, but a bad file could break the promise. Returns the ring itself when
// it is already CCW, else a reversed copy kept in `storage`.
std::span<const Vec2> counterClockwise(std::span<const Vec2> ring, std::vector<Vec2>& storage) {
    if (signedArea2(ring) >= 0.0F) {
        return ring;
    }
    storage.assign(ring.rbegin(), ring.rend());
    return storage;
}

// Adds a flat polygon at `height`, facing up.
void addFlatPolygon(MeshData& mesh, std::span<const Vec2> input, float height, Rgba color) {
    std::vector<Vec2> storage;
    const std::span<const Vec2> polygon = counterClockwise(input, storage);
    const std::vector<std::uint32_t> indices = triangulate(polygon);
    for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
        mesh.addTriangle(groundToRender(polygon[indices[i]], height),
                         groundToRender(polygon[indices[i + 1]], height),
                         groundToRender(polygon[indices[i + 2]], height), color);
    }
}

// Adds a flat disc (an octagon) at `center`, to round off road joints.
void addDisc(MeshData& mesh, Vec2 center, float radius, float height, Rgba color) {
    constexpr int kSides = 8;
    constexpr float kStep = 2.0F * std::numbers::pi_v<float> / kSides;
    for (int i = 0; i < kSides; ++i) {
        const float a0 = static_cast<float>(i) * kStep;
        const float a1 = static_cast<float>(i + 1) * kStep;
        const Vec2 p0{center.x + (radius * std::cos(a0)), center.y + (radius * std::sin(a0))};
        const Vec2 p1{center.x + (radius * std::cos(a1)), center.y + (radius * std::sin(a1))};
        mesh.addTriangle(groundToRender(center, height), groundToRender(p0, height),
                         groundToRender(p1, height), color);
    }
}

} // namespace

void MeshData::addTriangle(Vec3 a, Vec3 b, Vec3 c, Rgba color) {
    positions.insert(positions.end(), {a, b, c});
    colors.insert(colors.end(), {color, color, color});
}

MeshData buildBuildingMesh(std::span<const MapBuilding> buildings) {
    MeshData mesh;
    for (const MapBuilding& b : buildings) {
        std::vector<Vec2> storage;
        const std::span<const Vec2> ring = counterClockwise(b.footprint, storage);
        if (ring.size() < 3 || b.height <= 0.0F) {
            continue;
        }
        const Rgba base = buildingColor(b);

        // Walls. The footprint is counter-clockwise, so the outside of each
        // edge a -> b is on its right. Listing the quad as a0, b0, b1, a1
        // makes it face outward.
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const Vec2 a = ring[i];
            const Vec2 c = ring[(i + 1) % ring.size()];
            const float dx = c.x - a.x;
            const float dy = c.y - a.y;
            const float len = std::sqrt((dx * dx) + (dy * dy));
            if (len <= 0.0F) {
                continue;
            }
            // Outward normal on the ground is (dy, -dx); in render space y -> -z.
            const Vec3 normal{dy / len, 0.0F, dx / len};
            const Rgba wall = scale(base, shade(normal));
            const Vec3 a0 = groundToRender(a, 0.0F);
            const Vec3 b0 = groundToRender(c, 0.0F);
            const Vec3 b1 = groundToRender(c, b.height);
            const Vec3 a1 = groundToRender(a, b.height);
            mesh.addTriangle(a0, b0, b1, wall);
            mesh.addTriangle(a0, b1, a1, wall);
        }

        addFlatPolygon(mesh, ring, b.height, multiply(scale(base, shade({0, 1, 0})), kRoofTint));
    }
    return mesh;
}

MeshData buildRoadMesh(std::span<const Road> roads) {
    MeshData mesh;
    // Draw paths first and big roads last, so big roads win where they overlap.
    std::vector<const Road*> order;
    order.reserve(roads.size());
    for (const Road& road : roads) {
        order.push_back(&road);
    }
    std::ranges::stable_sort(order, {}, [](const Road* r) { return roadHeight(*r); });

    for (const Road* road : order) {
        const std::span<const Vec2> points = road->points;
        const float half = road->width / 2.0F;
        const float height = roadHeight(*road);
        const Rgba color = roadColor(*road);
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            const Vec2 p = points[i];
            const Vec2 q = points[i + 1];
            const float dx = q.x - p.x;
            const float dy = q.y - p.y;
            const float len = std::sqrt((dx * dx) + (dy * dy));
            if (len <= 0.0F) {
                continue;
            }
            // Left side of the direction p -> q.
            const Vec2 offset{-dy / len * half, dx / len * half};
            const Vec2 pl{p.x + offset.x, p.y + offset.y};
            const Vec2 pr{p.x - offset.x, p.y - offset.y};
            const Vec2 ql{q.x + offset.x, q.y + offset.y};
            const Vec2 qr{q.x - offset.x, q.y - offset.y};
            // pr -> qr -> ql is counter-clockwise on the ground, so it faces up.
            mesh.addTriangle(groundToRender(pr, height), groundToRender(qr, height),
                             groundToRender(ql, height), color);
            mesh.addTriangle(groundToRender(pr, height), groundToRender(ql, height),
                             groundToRender(pl, height), color);
        }
        for (const Vec2 p : points) {
            addDisc(mesh, p, half, height, color);
        }
    }
    return mesh;
}

MeshData buildLandUseMesh(std::span<const LandUse> areas) {
    MeshData mesh;
    for (const LandUse& area : areas) {
        addFlatPolygon(mesh, area.polygon, kLandUseLayerHeight, landUseColor(area.kind));
    }
    return mesh;
}

} // namespace haganav::core
