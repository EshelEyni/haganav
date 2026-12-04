#include "core/map/street_labels.hpp"
#include "core/text/bidi.hpp"

#include <doctest/doctest.h>

#include <string>
#include <vector>

using namespace haganav::core;

namespace {

Road namedRoad(std::string name, std::vector<Vec2> points) {
    Road road;
    road.kind = "residential";
    road.width = 6.0F;
    road.drivable = true;
    road.nameHe = std::move(name);
    road.points = std::move(points);
    return road;
}

const std::string kHerzl = encodeUtf8(U"הרצל"); // a street name
const std::string kOther = encodeUtf8(U"אב");

} // namespace

TEST_CASE("polyline length adds up the segments") {
    const std::vector<Vec2> line{{0, 0}, {3, 4}, {3, 10}};
    CHECK(polylineLength(line) == doctest::Approx(11.0));
    CHECK(polylineLength(std::vector<Vec2>{}) == 0.0F);
}

TEST_CASE("pointAlong walks the polyline and clamps at the ends") {
    const std::vector<Vec2> line{{0, 0}, {10, 0}, {10, 10}};
    const Vec2 mid = pointAlong(line, 10.0F);
    CHECK(mid.x == doctest::Approx(10.0));
    CHECK(mid.y == doctest::Approx(0.0));
    const Vec2 later = pointAlong(line, 15.0F);
    CHECK(later.x == doctest::Approx(10.0));
    CHECK(later.y == doctest::Approx(5.0));
    CHECK(pointAlong(line, -5.0F).x == doctest::Approx(0.0));
    CHECK(pointAlong(line, 99.0F).y == doctest::Approx(10.0));
    CHECK(pointAlong(std::vector<Vec2>{}, 1.0F).x == 0.0F);
}

TEST_CASE("a named road gets one label at its middle, in visual order") {
    CityMap map;
    map.roads.push_back(namedRoad(kHerzl, {{0, 0}, {200, 0}}));
    const std::vector<StreetLabel> labels = buildStreetLabels(map);
    REQUIRE(labels.size() == 1);
    CHECK(labels[0].position.x == doctest::Approx(100.0));
    CHECK(labels[0].position.y == doctest::Approx(0.0));
    CHECK(labels[0].visualText == toVisualOrder(std::string_view(kHerzl)));
    CHECK(labels[0].streetLength == doctest::Approx(200.0));
}

TEST_CASE("unnamed and very short roads get no label") {
    CityMap map;
    map.roads.push_back(namedRoad("", {{0, 0}, {500, 0}}));
    map.roads.push_back(namedRoad(kHerzl, {{0, 0}, {kStreetLabelMinRoadLength - 1.0F, 0}}));
    CHECK(buildStreetLabels(map).empty());
}

TEST_CASE("a name the label font cannot draw gets no label") {
    // The label font has no Arabic letters. This name would draw as "?".
    CityMap map;
    map.roads.push_back(namedRoad(encodeUtf8(U"دوار"), {{0, 0}, {500, 0}}));
    CHECK(buildStreetLabels(map).empty());
}

TEST_CASE("the same name is not repeated closer than the spacing") {
    CityMap map;
    // Three pieces of one street. The middle of piece 2 is 150 m from
    // piece 1, so it is dropped. Piece 3 is far away, so it stays.
    map.roads.push_back(namedRoad(kHerzl, {{0, 0}, {300, 0}}));    // mid at 150
    map.roads.push_back(namedRoad(kHerzl, {{250, 0}, {350, 0}}));  // mid at 300
    map.roads.push_back(namedRoad(kHerzl, {{900, 0}, {1000, 0}})); // mid at 950
    // A different name right next to the first one is still kept.
    map.roads.push_back(namedRoad(kOther, {{0, 10}, {300, 10}}));
    const std::vector<StreetLabel> labels = buildStreetLabels(map, 300.0F);
    REQUIRE(labels.size() == 3);
    // Longest first: the two 300 m pieces (file order for the tie), then the 100 m piece.
    CHECK(labels[0].position.x == doctest::Approx(150.0));
    CHECK(labels[1].position.y == doctest::Approx(10.0));
    CHECK(labels[2].position.x == doctest::Approx(950.0));
}
