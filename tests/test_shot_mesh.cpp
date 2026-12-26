#include "core/art/patch_mesh.hpp"
#include "core/art/shot_mesh.hpp"
#include "core/input.hpp"
#include "core/map/wall_colors.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

using namespace haganav::core;

namespace {

// A shot of 20 m to the east.
Shot shotAt(ShotTarget target, int age = 0) {
    return {.from = {1.0F, 2.0F}, .to = {21.0F, 2.0F}, .target = target, .age = age};
}

MeshData meshOf(const Shot& shot) {
    return buildShotMesh(std::array{shot}, WallColors{});
}

// True for the colors of the line, at any fade.
bool isLine(Rgba c) {
    return c.r == kShotColor.r && c.g == kShotColor.g && c.b == kShotColor.b;
}

} // namespace

TEST_CASE("a shot is a thin line from the end of the gun to where it stopped") {
    const MeshData mesh = meshOf(shotAt(ShotTarget::Nothing));
    REQUIRE(mesh.triangleCount() == 2);
    // The gun ends in front of the player's body.
    CHECK(kShotLineStart > kPlayerRadius);
    float west = 1e9F;
    float east = -1e9F;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        const Vec3 p = mesh.positions[i];
        west = std::min(west, p.x);
        east = std::max(east, p.x);
        CHECK(p.y == kAimHeight);
        CHECK(std::abs(-p.z - 2.0F) == doctest::Approx(kShotLineWidth / 2.0F));
        CHECK(mesh.colors[i] == kShotColor);
    }
    CHECK(west == doctest::Approx(1.0F + kShotLineStart));
    CHECK(east == doctest::Approx(21.0F));
    // Both triangles face up, or the GPU would not draw them.
    for (std::size_t i = 0; i < mesh.positions.size(); i += 3) {
        const Vec3 a = mesh.positions[i];
        const Vec3 b = mesh.positions[i + 1];
        const Vec3 c = mesh.positions[i + 2];
        CHECK(((b.z - a.z) * (c.x - a.x)) - ((b.x - a.x) * (c.z - a.z)) > 0.0F);
    }
}

TEST_CASE("only a shot that hits a solid raises dust, in front of it") {
    CHECK(meshOf(shotAt(ShotTarget::Nothing)).triangleCount() == 2);
    CHECK(meshOf(shotAt(ShotTarget::Car)).triangleCount() == 2);
    CHECK(meshOf(shotAt(ShotTarget::Person)).triangleCount() == 2); // no splash
    const MeshData mesh = meshOf(shotAt(ShotTarget::Solid));
    CHECK(mesh.triangleCount() == kShotTriangles);
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        CHECK(mesh.positions[i].x <= 21.0F + 1e-4F); // not inside the wall
        if (!isLine(mesh.colors[i])) {
            CHECK(mesh.colors[i] == kPlainDust);     // no wall is near
            CHECK(mesh.positions[i].y < kAimHeight); // the line lies on top
        }
    }
}

TEST_CASE("dust has the color of the wall") {
    CityMap map;
    map.city.boundsMin = {-100.0F, -100.0F};
    map.city.boundsMax = {100.0F, 100.0F};
    MapBuilding house;
    house.osmId = 12;
    house.height = 6.0F;
    house.footprint = {{21.0F, -5.0F}, {30.0F, -5.0F}, {30.0F, 9.0F}, {21.0F, 9.0F}};
    map.buildings.push_back(house);
    const MeshData mesh =
        buildShotMesh(std::array{shotAt(ShotTarget::Solid)}, WallColors(map, CityProps{}));
    CHECK(std::ranges::count(mesh.colors, buildingWallColor(house)) == 3 * kPatchTriangles);
}

TEST_CASE("a shot fades while it is shown, and its dust grows") {
    int alphaBefore = 256;
    float dustBefore = 0.0F;
    for (int age = 0; age < kShotShownSteps; ++age) {
        CAPTURE(age);
        const MeshData mesh = meshOf(shotAt(ShotTarget::Solid, age));
        REQUIRE(mesh.triangleCount() == kShotTriangles);
        const int alpha = mesh.colors.front().a;
        CHECK(alpha < alphaBefore);
        CHECK(alpha > 0);
        CHECK(std::ranges::all_of(mesh.colors, [alpha](Rgba c) { return c.a == alpha; }));
        alphaBefore = alpha;
        float dust = 0.0F;
        for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
            if (!isLine(mesh.colors[i])) {
                dust = std::max(dust, 21.0F - mesh.positions[i].x);
            }
        }
        CHECK(dust > dustBefore);
        dustBefore = dust;
    }
    CHECK(meshOf(shotAt(ShotTarget::Solid, kShotShownSteps)).positions.empty());
}

TEST_CASE("a shot from close by has dust and no line, and a broken shot has nothing") {
    Shot close = shotAt(ShotTarget::Solid);
    close.to = {close.from.x + (kShotLineStart / 2.0F), close.from.y};
    CHECK(meshOf(close).triangleCount() == kPatchTriangles);

    Shot nowhere = shotAt(ShotTarget::Solid);
    nowhere.to = nowhere.from;
    CHECK(meshOf(nowhere).positions.empty());
    Shot broken = shotAt(ShotTarget::Solid);
    broken.to.x = std::numeric_limits<float>::quiet_NaN();
    CHECK(meshOf(broken).positions.empty());

    // All the shots go into one mesh.
    const std::vector<Shot> shots{shotAt(ShotTarget::Car, 1), nowhere, shotAt(ShotTarget::Solid)};
    CHECK(buildShotMesh(shots, WallColors{}).triangleCount() == 2 + kShotTriangles);
    CHECK(buildShotMesh({}, WallColors{}).positions.empty());
}
