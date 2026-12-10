#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/traffic/road_cover.hpp"

#include <doctest/doctest.h>

#include <limits>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kReach = 10.0F; // meters

Road roadOf(std::vector<Vec2> points, float width, bool drivable = true) {
    Road road;
    road.kind = drivable ? "residential" : "footway";
    road.drivable = drivable;
    road.width = width;
    road.points = std::move(points);
    return road;
}

} // namespace

TEST_CASE("a point is outside a road by its distance to the center line, less half the width") {
    // An 8 m road along the x axis, from x = 0 to x = 100.
    CityMap map;
    map.roads.push_back(roadOf({{0.0F, 0.0F}, {100.0F, 0.0F}}, 8.0F));
    const RoadCover cover(map, kReach);

    CHECK(cover.outside({50.0F, 0.0F}) == doctest::Approx(-4.0F)); // on the center line
    CHECK(cover.outside({50.0F, 3.0F}) == doctest::Approx(-1.0F)); // on the road
    CHECK(cover.outside({50.0F, -4.0F}) == doctest::Approx(0.0F)); // on the curb
    CHECK(cover.outside({50.0F, 6.5F}) == doctest::Approx(2.5F));  // off the road
    // Past the road's end, it measures to the end point.
    CHECK(cover.outside({103.0F, 0.0F}) == doctest::Approx(-1.0F));
    CHECK(cover.outside({106.0F, 0.0F}) == doctest::Approx(2.0F));
    // Farther than the reach, it gives the reach.
    CHECK(cover.outside({50.0F, 30.0F}) == doctest::Approx(kReach));
    CHECK(cover.outside({5000.0F, 5000.0F}) == doctest::Approx(kReach));
}

TEST_CASE("the nearest road counts, even far along a long segment") {
    // A 6 m road from (0, 0) to (300, 300), much longer than a grid cell,
    // and a 10 m road that crosses it.
    CityMap map;
    map.roads.push_back(roadOf({{0.0F, 0.0F}, {300.0F, 300.0F}}, 6.0F));
    map.roads.push_back(roadOf({{0.0F, 200.0F}, {300.0F, 200.0F}}, 10.0F));
    const RoadCover cover(map, kReach);

    // Halfway along the long road, 2 m off its center line.
    const float side = 2.0F / std::numbers::sqrt2_v<float>;
    CHECK(cover.outside({150.0F - side, 150.0F + side}) == doctest::Approx(-1.0F));
    // Where the roads cross, the point is deepest inside the wider road.
    CHECK(cover.outside({200.0F, 200.0F}) == doctest::Approx(-5.0F));
    // 7 m north of the crossing road's center line, far from the long road.
    CHECK(cover.outside({100.0F, 207.0F}) == doctest::Approx(2.0F));
}

TEST_CASE("a road that is not drivable, or has no proper width, is not a road surface") {
    CityMap map;
    map.roads.push_back(roadOf({{0.0F, 0.0F}, {100.0F, 0.0F}}, 4.0F, false)); // a footway
    map.roads.push_back(
        roadOf({{0.0F, 50.0F}, {100.0F, 50.0F}}, std::numeric_limits<float>::quiet_NaN()));
    map.roads.push_back(roadOf({{0.0F, 80.0F}, {100.0F, 80.0F}}, -6.0F));
    const RoadCover cover(map, kReach);
    CHECK(cover.outside({50.0F, 0.0F}) == doctest::Approx(kReach));
    CHECK(cover.outside({50.0F, 50.0F}) == doctest::Approx(kReach));
    CHECK(cover.outside({50.0F, 80.0F}) == doctest::Approx(kReach));

    // A map with no roads, and a point that is not a number.
    const RoadCover empty(CityMap{}, kReach);
    CHECK(empty.outside({0.0F, 0.0F}) == doctest::Approx(kReach));
    map.roads.push_back(roadOf({{0.0F, 0.0F}, {100.0F, 0.0F}}, 4.0F));
    const RoadCover one(map, kReach);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(one.outside({nan, 0.0F}) == doctest::Approx(kReach));
    CHECK(one.outside({std::numeric_limits<float>::infinity(), 0.0F}) == doctest::Approx(kReach));
}
