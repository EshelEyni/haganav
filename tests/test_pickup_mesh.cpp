#include "core/art/pickup_mesh.hpp"
#include "core/map/street_details.hpp"
#include "core/people/pedestrian_size.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr GroundBox kView{{-50.0F, -30.0F}, {50.0F, 30.0F}};
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

MeshData crateMesh(const WeaponCrate& crate) {
    return buildPickupMesh(std::array{crate}, {}, kView);
}

MeshData cashMesh(Vec2 position, int amount = 25, int stepsLeft = kCashDropSteps) {
    return buildPickupMesh(
        {}, std::array{CashDrop{.position = position, .amount = amount, .stepsLeft = stepsLeft}},
        kView);
}

// The way a triangle faces, times twice its area (a cross product).
Vec3 normalOf(const MeshData& mesh, std::size_t first) {
    const Vec3 a = mesh.positions[first];
    const Vec3 b = mesh.positions[first + 1];
    const Vec3 c = mesh.positions[first + 2];
    const Vec3 u{b.x - a.x, b.y - a.y, b.z - a.z};
    const Vec3 v{c.x - a.x, c.y - a.y, c.z - a.z};
    return {(u.y * v.z) - (u.z * v.y), (u.z * v.x) - (u.x * v.z), (u.x * v.y) - (u.y * v.x)};
}

// The size of the mesh, measured along the axes of the world.
struct Extent {
    Vec3 min{1e9F, 1e9F, 1e9F};
    Vec3 max{-1e9F, -1e9F, -1e9F};
};
Extent extentOf(const MeshData& mesh) {
    Extent e;
    for (const Vec3 p : mesh.positions) {
        e.min = {std::min(e.min.x, p.x), std::min(e.min.y, p.y), std::min(e.min.z, p.z)};
        e.max = {std::max(e.max.x, p.x), std::max(e.max.y, p.y), std::max(e.max.z, p.z)};
    }
    return e;
}

// The color seen from straight above at a ground point: the one of the highest
// triangle there that faces up.
Rgba colorFromAbove(const MeshData& mesh, Vec2 at) {
    Rgba color{0, 0, 0, 0};
    float highest = -1.0F;
    for (std::size_t i = 0; i < mesh.positions.size(); i += 3) {
        if (!(normalOf(mesh, i).y > 1e-6F) || mesh.positions[i].y <= highest) {
            continue;
        }
        const auto side = [&](Vec3 a, Vec3 b) { // > 0: `at` is to the left of a-b
            return ((b.x - a.x) * (at.y + a.z)) - ((-b.z + a.z) * (at.x - a.x));
        };
        const Vec3 a = mesh.positions[i];
        const Vec3 b = mesh.positions[i + 1];
        const Vec3 c = mesh.positions[i + 2];
        if (side(a, b) >= 0.0F && side(b, c) >= 0.0F && side(c, a) >= 0.0F) {
            highest = a.y;
            color = mesh.colors[i];
        }
    }
    return color;
}

Road street(std::vector<Vec2> points, const char* kind = "residential") {
    Road road;
    road.kind = kind;
    road.drivable = true;
    road.width = 6.0F;
    road.points = std::move(points);
    return road;
}

} // namespace

TEST_CASE("a weapon crate is low, open, and has its size") {
    const MeshData mesh = crateMesh({.position = {10.0F, 5.0F}});
    CHECK(mesh.triangleCount() == kCrateTriangles);
    CHECK(mesh.colors.size() == mesh.positions.size());
    CHECK(mesh.uvs.size() == mesh.positions.size());
    const Extent e = extentOf(mesh);
    CHECK(e.min.x == doctest::Approx(10.0F - (kCrateLength / 2.0F)));
    CHECK(e.max.x == doctest::Approx(10.0F + (kCrateLength / 2.0F)));
    // Render z is minus north.
    CHECK(e.min.z == doctest::Approx(-5.0F - (kCrateWidth / 2.0F)));
    CHECK(e.max.z == doctest::Approx(-5.0F + (kCrateWidth / 2.0F)));
    CHECK(e.min.y == 0.0F);
    CHECK(e.max.y == doctest::Approx(kCrateHeight));
    // People walk through it, so it must stay below their knees.
    CHECK(kCrateHeight < 0.5F * kPedestrianFigureScale);
    // It is open: from above, the inside shows between the sides.
    CHECK(colorFromAbove(mesh, {10.4F, 5.0F}) == kCrateInside);
    CHECK(colorFromAbove(mesh, {10.4F, 5.42F}) == kCrateWood);
    CHECK(colorFromAbove(mesh, {10.67F, 5.0F}) == kCrateWood);
}

TEST_CASE("one orange stripe runs right across the crate") {
    const MeshData mesh = crateMesh({.position = {0.0F, 0.0F}});
    for (const float y : {-0.42F, -0.2F, 0.05F, 0.2F, 0.42F}) {
        CAPTURE(y);
        CHECK(colorFromAbove(mesh, {0.03F, y}) == kCrateStripe);
        CHECK_FALSE(colorFromAbove(mesh, {0.4F, y}) == kCrateStripe);
        CHECK_FALSE(colorFromAbove(mesh, {-0.4F, y}) == kCrateStripe);
    }
}

TEST_CASE("every face of a crate and of the cash faces outward, at every heading") {
    // The GPU skips a triangle that faces the wrong way. Each triangle and the
    // origin make a small pyramid. Added up, with a minus sign for a triangle
    // that faces the origin, the pyramids give the volume of the solid. One
    // triangle that is turned the wrong way would change the sum.
    // (The missing undersides of the crate lie at height 0, as the origin does.
    // So their pyramids are flat, and nothing is missing from the sum.)
    const auto volumeOf = [](const MeshData& mesh) {
        float sum = 0.0F;
        for (std::size_t i = 0; i < mesh.positions.size(); i += 3) {
            const Vec3 n = normalOf(mesh, i);
            const Vec3 a = mesh.positions[i];
            sum += ((a.x * n.x) + (a.y * n.y) + (a.z * n.z)) / 6.0F;
        }
        return sum;
    };
    // The boards are 9 cm thick, and the floor inside is 6 cm high.
    const float insideArea = (kCrateLength - 0.18F) * (kCrateWidth - 0.18F);
    const float boards = ((kCrateLength * kCrateWidth) - insideArea) * kCrateHeight;
    const float volume = boards + (insideArea * 0.06F);
    for (int i = 0; i < 12; ++i) {
        const float heading = static_cast<float>(i) * kPi / 6.0F;
        CAPTURE(heading);
        CHECK(volumeOf(crateMesh({.position = {0.0F, 0.0F}, .heading = heading})) ==
              doctest::Approx(volume).epsilon(1e-3));
    }
    // Three notes of 0.68 x 0.34 x 0.04 m. The undersides of the upper two lie
    // at 4 and 8 cm. Their missing pyramids are as big as one more note.
    CHECK(volumeOf(cashMesh({0.0F, 0.0F})) ==
          doctest::Approx(4.0F * 0.68F * 0.34F * 0.04F).epsilon(1e-3));
}

TEST_CASE("the sides of a crate that face the sun are the lit ones") {
    // The sun is in the south-west. So the west end is brighter than the east end.
    const MeshData mesh = crateMesh({.position = {0.0F, 0.0F}});
    int west = 0;
    int east = 0;
    for (std::size_t i = 0; i < mesh.positions.size(); i += 3) {
        const Vec3 n = normalOf(mesh, i);
        const float x = mesh.positions[i].x;
        if (n.x < -1e-4F && x < -0.69F) {
            west = mesh.colors[i].r;
        } else if (n.x > 1e-4F && x > 0.69F) {
            east = mesh.colors[i].r;
        }
    }
    CHECK(east > 0);
    CHECK(west > east);
    CHECK(west <= kCrateWood.r);
}

TEST_CASE("a crate stands along the closest street with a sidewalk") {
    CityMap map;
    map.roads.push_back(street({{0.0F, 0.0F}, {100.0F, 0.0F}}));      // east
    map.roads.push_back(street({{200.0F, -50.0F}, {200.0F, 50.0F}})); // north
    // Closer to the first spot, but a footway has no sidewalk.
    map.roads.push_back(street({{40.0F, 0.0F}, {60.0F, 20.0F}}, "footway"));
    // Two points in the same place have no direction. They must not count.
    map.roads.push_back(street({{204.2F, 0.0F}, {204.2F, 0.0F}}));
    REQUIRE(streetStyle(map.roads[0]).sidewalk > 0.0F);
    REQUIRE_FALSE(streetStyle(map.roads[2]).sidewalk > 0.0F);

    const std::array<Vec2, 2> spots{{{50.0F, 4.2F}, {204.2F, 0.0F}}};
    const std::vector<WeaponCrate> crates = placeWeaponCrates(map, spots);
    REQUIRE(crates.size() == 2);
    CHECK(crates[0].position.x == 50.0F);
    CHECK(crates[0].position.y == 4.2F);
    CHECK(crates[0].heading == doctest::Approx(0.0F));
    CHECK(crates[1].heading == doctest::Approx(kPi / 2.0F));

    // The drawn crate fits on the paving of the narrowest usual street.
    CHECK(kCrateWidth < streetStyle(map.roads[0]).sidewalk - kCurbWidth);
    const Extent e =
        extentOf(buildPickupMesh(std::array{crates[1]}, {}, {{150.0F, -50.0F}, {250.0F, 50.0F}}));
    CHECK(e.max.x - e.min.x == doctest::Approx(kCrateWidth));
    CHECK(e.max.z - e.min.z == doctest::Approx(kCrateLength));

    CHECK(placeWeaponCrates(map, {}).empty());
    CHECK(placeWeaponCrates(CityMap{}, spots)[0].heading == 0.0F);
}

TEST_CASE("cash is a small flat stack in the cash color") {
    const MeshData mesh = cashMesh({3.0F, -4.0F});
    CHECK(mesh.triangleCount() == kCashTriangles);
    const Extent e = extentOf(mesh);
    CHECK(e.min.y == 0.0F);
    CHECK(e.max.y < 0.2F);
    CHECK(colorFromAbove(mesh, {3.0F, -4.0F}) == kCashColor);
    // No other hue and no print: every face is the cash color, or a darker one.
    for (const Rgba c : mesh.colors) {
        const float shade = static_cast<float>(c.r) / static_cast<float>(kCashColor.r);
        CHECK(shade <= 1.0F);
        CHECK(std::abs(static_cast<float>(c.g) - (shade * static_cast<float>(kCashColor.g))) <
              2.0F);
        CHECK(std::abs(static_cast<float>(c.b) - (shade * static_cast<float>(kCashColor.b))) <
              2.0F);
        CHECK(c.a == 255);
    }
}

TEST_CASE("the lower two notes of a stack are darker, and their edges show") {
    const MeshData mesh = cashMesh({3.0F, -4.0F});
    // Every face that looks straight up is the top of a note.
    std::map<float, int> redByHeight; // sorted by height, the lowest note first
    for (std::size_t i = 0; i < mesh.positions.size(); i += 3) {
        const Vec3 n = normalOf(mesh, i);
        if (n.y > 1e-6F) {
            redByHeight[mesh.positions[i].y] = mesh.colors[i].r;
        }
    }
    REQUIRE(redByHeight.size() == 3);
    std::vector<int> reds;
    for (const auto& [height, red] : redByHeight) {
        reds.push_back(red);
    }
    CHECK(reds[0] < reds[1]);
    CHECK(reds[1] < reds[2]);
    CHECK(reds[2] == kCashColor.r);

    // Look at the stack from above, on a grid of points 2 cm apart. Each of
    // the three colors shows somewhere.
    std::set<int> seen;
    for (int x = -25; x <= 25; ++x) {
        for (int y = -25; y <= 25; ++y) {
            const Vec2 at{3.0F + (0.02F * static_cast<float>(x)),
                          -4.0F + (0.02F * static_cast<float>(y))};
            const Rgba color = colorFromAbove(mesh, at);
            if (color.a > 0) {
                seen.insert(color.r);
            }
        }
    }
    CHECK(seen == std::set<int>(reds.begin(), reds.end()));
}

TEST_CASE("each stack of cash keeps its own turn") {
    const MeshData first = cashMesh({3.0F, 4.0F});
    // What it is worth and how long it has left do not change how it looks.
    const MeshData later = cashMesh({3.0F, 4.0F}, 40, 1);
    const MeshData other = cashMesh({4.0F, 4.0F});
    REQUIRE(first.positions.size() == later.positions.size());
    REQUIRE(first.positions.size() == other.positions.size());
    float difference = 0.0F;
    for (std::size_t i = 0; i < first.positions.size(); ++i) {
        CHECK(first.positions[i].x == later.positions[i].x);
        CHECK(first.positions[i].z == later.positions[i].z);
        difference = std::max(
            difference, std::abs((first.positions[i].x - 3.0F) - (other.positions[i].x - 4.0F)));
    }
    CHECK(difference > 0.01F);
}

TEST_CASE("only the crates and the cash in view are drawn") {
    const std::vector<WeaponCrate> crates{
        {.position = {0.0F, 0.0F}},
        {.position = {50.5F, 0.0F}, .heading = 1.0F}, // its middle is just out of view
        {.position = {52.0F, 0.0F}},
        {.position = {0.0F, -200.0F}},
        {.position = {kNaN, 0.0F}},
    };
    const std::vector<CashDrop> cash{
        {.position = {-49.0F, 29.0F}, .amount = 10},
        {.position = {0.0F, 32.0F}, .amount = 10},
        {.position = {0.0F, kNaN}, .amount = 10},
    };
    CHECK(buildPickupMesh(crates, cash, kView).triangleCount() ==
          (2 * kCrateTriangles) + kCashTriangles);
    CHECK(buildPickupMesh({}, {}, kView).positions.empty());

    // From far up, a crate would be a speck.
    const float half = kMaxPickupViewHeight / 2.0F;
    CHECK_FALSE(buildPickupMesh(crates, cash, {{-half, -half}, {half, half}}).positions.empty());
    CHECK(buildPickupMesh(crates, cash, {{-half, -half - 1.0F}, {half, half}}).positions.empty());
}

TEST_CASE("a drawn crate or stack never reaches past kPickupReach") {
    for (int i = 0; i < 16; ++i) {
        const float heading = static_cast<float>(i) * kPi / 16.0F;
        MeshData mesh = crateMesh({.position = {0.0F, 0.0F}, .heading = heading});
        const MeshData cash = cashMesh({0.0F, 0.0F});
        mesh.positions.insert(mesh.positions.end(), cash.positions.begin(), cash.positions.end());
        const Extent e = extentOf(mesh);
        CHECK(std::max({e.max.x, -e.min.x, e.max.z, -e.min.z}) <= kPickupReach);
    }
}
