#include "core/art/patch_mesh.hpp"
#include "core/map/city_mesh.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

using namespace haganav::core;

namespace {

constexpr Vec2 kMiddle{4.0F, -7.0F};
constexpr Rgba kColor{10, 20, 30, 200};

MeshData patchMesh(float radius, std::uint32_t seed) {
    MeshData mesh;
    addPatch(mesh,
             {.center = kMiddle, .radius = radius, .height = 0.5F, .color = kColor, .seed = seed});
    return mesh;
}

} // namespace

TEST_CASE("a patch lies flat, faces up, and has an uneven edge") {
    const MeshData mesh = patchMesh(2.0F, 5);
    REQUIRE(mesh.triangleCount() == kPatchTriangles);
    REQUIRE(mesh.colors.size() == mesh.positions.size());
    float shortest = 1e9F;
    float longest = 0.0F;
    for (std::size_t i = 0; i < mesh.positions.size(); i += 3) {
        const Vec3 a = mesh.positions[i];
        const Vec3 b = mesh.positions[i + 1];
        const Vec3 c = mesh.positions[i + 2];
        // The up part of the cross product: positive for a face that looks up.
        CHECK(((b.z - a.z) * (c.x - a.x)) - ((b.x - a.x) * (c.z - a.z)) > 0.0F);
        // The first corner is the middle, and the other two are on the edge.
        CHECK(a.x == kMiddle.x);
        CHECK(a.z == -kMiddle.y);
        for (const Vec3 p : {b, c}) {
            const float reach = std::hypot(p.x - kMiddle.x, p.z + kMiddle.y);
            shortest = std::min(shortest, reach);
            longest = std::max(longest, reach);
            CHECK(p.y == 0.5F);
        }
        CHECK(mesh.colors[i] == kColor);
    }
    CHECK(shortest >= (kPatchMinReach * 2.0F) - 1e-4F);
    CHECK(longest <= 2.0F + 1e-4F);
    CHECK(longest - shortest > 0.1F);
}

TEST_CASE("the seed picks the shape of a patch, at any size") {
    const MeshData small = patchMesh(1.0F, 5);
    const MeshData big = patchMesh(2.0F, 5);
    const MeshData other = patchMesh(1.0F, 6);
    bool differs = false;
    REQUIRE(small.positions.size() == big.positions.size());
    for (std::size_t i = 0; i < small.positions.size(); ++i) {
        const float reach = small.positions[i].x - kMiddle.x;
        CHECK(big.positions[i].x - kMiddle.x == doctest::Approx(2.0F * reach).epsilon(1e-3));
        differs = differs || other.positions[i].x != small.positions[i].x;
    }
    CHECK(differs);
}

TEST_CASE("a patch with no size adds nothing") {
    CHECK(patchMesh(0.0F, 1).positions.empty());
    CHECK(patchMesh(-1.0F, 1).positions.empty());
    CHECK(patchMesh(std::numeric_limits<float>::quiet_NaN(), 1).positions.empty());
}
