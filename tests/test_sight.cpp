#include "core/collision_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/math.hpp"
#include "core/police/sight.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <limits>
#include <vector>

using namespace haganav::core;

namespace {

// More than any distance in these tests.
constexpr float kFar = 200.0F;

CollisionMap openGround() {
    return {{-100.0F, -100.0F}, {100.0F, 100.0F}};
}

} // namespace

TEST_CASE("a solid on the line blocks the view, both ways") {
    CollisionMap solids = openGround();
    solids.addPolygon(
        std::vector<Vec2>{{10.0F, -5.0F}, {20.0F, -5.0F}, {20.0F, 5.0F}, {10.0F, 5.0F}});
    solids.addPolygon(wallOutline({.a = {0.0F, 20.0F}, .b = {0.0F, 40.0F}, .height = 1.0F}));
    solids.addCircle({-20.0F, 0.0F}, 0.2F);

    const auto check = [&solids](Vec2 a, Vec2 b, bool expected) {
        CAPTURE(a.y);
        CHECK(canSee(solids, a, b, kFar) == expected);
        CHECK(canSee(solids, b, a, kFar) == expected);
    };
    check({0.0F, 0.0F}, {30.0F, 0.0F}, false);     // a building
    check({0.0F, 6.0F}, {30.0F, 6.0F}, true);      // past it
    check({0.0F, 0.0F}, {9.0F, 0.0F}, true);       // it stands behind the target
    check({-5.0F, 30.0F}, {5.0F, 30.0F}, false);   // a garden wall, however low
    check({-5.0F, 41.0F}, {5.0F, 41.0F}, true);    // past its end
    check({-30.0F, 0.0F}, {-10.0F, 0.0F}, false);  // a trunk
    check({-30.0F, 0.5F}, {-10.0F, 0.5F}, true);   // right beside the trunk
    check({90.0F, 50.0F}, {110.0F, 50.0F}, false); // the city edge
}

TEST_CASE("sight ends at the range") {
    const CollisionMap solids = openGround();
    const Vec2 eye{1.0F, 2.0F};
    const Vec2 target{31.0F, 42.0F}; // 30 m east and 40 m north: 50 m away
    CHECK(canSee(solids, eye, target, 50.0F));
    CHECK_FALSE(canSee(solids, eye, target, std::nextafter(50.0F, 0.0F)));
    CHECK_FALSE(canSee(solids, eye, {31.0F, 42.01F}, 50.0F));

    CHECK(canSee(solids, eye, eye, 0.0F));
    CHECK_FALSE(canSee(solids, eye, eye, -1.0F));
}

TEST_CASE("a broken value sees nothing") {
    const CollisionMap solids = openGround();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float infinity = std::numeric_limits<float>::infinity();
    CHECK(canSee(solids, {0.0F, 0.0F}, {5.0F, 0.0F}, infinity));
    for (const float bad : {nan, infinity, -infinity}) {
        CHECK_FALSE(canSee(solids, {bad, 0.0F}, {5.0F, 0.0F}, infinity));
        CHECK_FALSE(canSee(solids, {0.0F, 0.0F}, {5.0F, bad}, infinity));
    }
    CHECK_FALSE(canSee(solids, {0.0F, 0.0F}, {5.0F, 0.0F}, nan));
}
