#include "core/map/triangulate.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <vector>

using namespace haganav::core;

namespace {

// Total area of the triangles, so we can compare with the polygon's area.
float trianglesArea(const std::vector<Vec2>& poly, const std::vector<std::uint32_t>& tri) {
    float total = 0.0F;
    for (std::size_t i = 0; i + 2 < tri.size(); i += 3) {
        const std::vector<Vec2> t{poly.at(tri[i]), poly.at(tri[i + 1]), poly.at(tri[i + 2])};
        const float a2 = signedArea2(t);
        CHECK(a2 > 0.0F); // every triangle is counter-clockwise
        total += a2 / 2.0F;
    }
    return total;
}

} // namespace

TEST_CASE("a square gives two triangles with the same area") {
    const std::vector<Vec2> square{{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    const auto tri = triangulate(square);
    REQUIRE(tri.size() == 6);
    CHECK(trianglesArea(square, tri) == doctest::Approx(100.0F));
}

TEST_CASE("a concave L shape is covered exactly") {
    // An L: the notch at the top right must not be filled.
    const std::vector<Vec2> l{{0, 0}, {20, 0}, {20, 10}, {10, 10}, {10, 20}, {0, 20}};
    const auto tri = triangulate(l);
    REQUIRE(tri.size() == 12); // n - 2 = 4 triangles
    CHECK(trianglesArea(l, tri) == doctest::Approx(300.0F));
    CHECK(signedArea2(l) / 2.0F == doctest::Approx(300.0F));
}

TEST_CASE("a many-sided star shape keeps its area") {
    std::vector<Vec2> star;
    constexpr int kPoints = 40;
    for (int i = 0; i < kPoints; ++i) {
        const float angle = 6.2831853F * static_cast<float>(i) / kPoints;
        const float radius = (i % 2 == 0) ? 50.0F : 20.0F;
        star.push_back({radius * std::cos(angle), radius * std::sin(angle)});
    }
    const auto tri = triangulate(star);
    REQUIRE(tri.size() == (kPoints - 2) * 3);
    CHECK(trianglesArea(star, tri) == doctest::Approx(signedArea2(star) / 2.0F).epsilon(0.001));
}

TEST_CASE("too few points give no triangles") {
    CHECK(triangulate(std::vector<Vec2>{{0, 0}, {1, 1}}).empty());
    CHECK(triangulate(std::vector<Vec2>{}).empty());
}

TEST_CASE("broken input still ends with n - 2 triangles") {
    // A bow tie: its edges cross. There is no correct answer, but the
    // function must not hang.
    const std::vector<Vec2> bowTie{{0, 0}, {10, 10}, {10, 0}, {0, 10}};
    CHECK(triangulate(bowTie).size() == 6);
    // Repeated points.
    const std::vector<Vec2> repeated{{0, 0}, {0, 0}, {10, 0}, {10, 10}, {10, 10}};
    CHECK(triangulate(repeated).size() == 9);
}
