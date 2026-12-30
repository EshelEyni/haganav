#include "core/map/city_map.hpp"

#include <doctest/doctest.h>

#include <array>
#include <filesystem>
#include <string>
#include <string_view>
#include <utility>

using haganav::core::HeightSource;
using haganav::core::LandUseKind;
using haganav::core::loadCityMap;
using haganav::core::MapLoadResult;
using haganav::core::parseCityMap;
using haganav::core::PlaceKind;

namespace {

const std::filesystem::path kDataDir = HAGANAV_TEST_DATA_DIR;

// "רחוב הרצל" (Herzl Street) written as raw UTF-8 bytes, so the test does
// not depend on how the compiler reads this source file.
constexpr std::string_view kHerzlHe =
    "\xD7\xA8\xD7\x97\xD7\x95\xD7\x91 \xD7\x94\xD7\xA8\xD7\xA6\xD7\x9C";

// A small valid map. Tests replace one piece of it to break one rule.
constexpr std::string_view kSmallMap = R"({
  "format": "haganav-map",
  "version": 2,
  "attribution": "Map data",
  "city": {"id": "t", "name": "T", "name_he": "", "center": [32.0, 35.0],
           "bounds": [-10, -10, 10, 10], "osm_timestamp": ""},
  "roads": [
    {"id": 0, "osm_id": 1, "kind": "primary", "width": 8, "oneway": false,
     "drivable": true, "name_he": "", "name_en": "", "points": [[0, 0], [5, 0]]}
  ],
  "buildings": [
    {"osm_id": 2, "kind": "house", "height": 6, "height_source": "default",
     "footprint": [[1, 1], [2, 1], [2, 2]]}
  ],
  "landuse": [
    {"osm_id": 3, "kind": "park", "polygon": [[3, 3], [4, 3], [4, 4]]}
  ],
  "graph": {
    "nodes": [[0, 0], [5, 0]],
    "edges": [{"from": 0, "to": 1, "length": 5, "road": 0}]
  }
})";

// Returns `text` with the first `from` replaced by `to`.
std::string replaced(std::string text, std::string_view from, std::string_view to) {
    const auto pos = text.find(from);
    REQUIRE(pos != std::string::npos);
    text.replace(pos, from.size(), to);
    return text;
}

// Returns kSmallMap with the first `from` replaced by `to`.
std::string smallMapWith(std::string_view from, std::string_view to) {
    return replaced(std::string(kSmallMap), from, to);
}

// Returns kSmallMap with a top-level "places" field that holds `value`.
std::string smallMapWithPlaces(std::string_view value) {
    return smallMapWith("\"version\": 2", "\"version\": 2, \"places\": " + std::string(value));
}

// Checks that parsing fails and that the error contains `expected`.
void checkError(const MapLoadResult& result, std::string_view expected) {
    CHECK_FALSE(result.map);
    INFO("error was: " << result.error);
    CHECK(result.error.find(expected) != std::string::npos);
}

} // namespace

TEST_CASE("the sample map file loads with every field") {
    const auto result = loadCityMap(kDataDir / "sample_map.json");
    INFO("error was: " << result.error);
    REQUIRE(result.map);
    CHECK(result.error.empty());
    const auto& map = *result.map;

    CHECK(map.attribution.find("OpenStreetMap contributors") != std::string::npos);
    CHECK(map.city.id == "sample-town");
    CHECK(map.city.centerLat == doctest::Approx(32.0956));
    CHECK(map.city.centerLon == doctest::Approx(34.9566));
    CHECK(map.city.boundsMin.x == doctest::Approx(-100.0F));
    CHECK(map.city.boundsMax.y == doctest::Approx(90.0F));

    REQUIRE(map.roads.size() == 3);
    CHECK(map.roads[0].osmId == 1001);
    CHECK(map.roads[0].kind == "primary");
    CHECK(map.roads[0].width == doctest::Approx(12.0F));
    CHECK(map.roads[0].nameEn == "Herzl Street");
    CHECK(map.roads[0].points.size() == 3);
    CHECK(map.roads[1].oneway);
    CHECK_FALSE(map.roads[2].drivable);

    REQUIRE(map.buildings.size() == 2);
    CHECK(map.buildings[0].heightSource == HeightSource::Kind);
    CHECK(map.buildings[1].height == doctest::Approx(24.5F));
    CHECK(map.buildings[1].heightSource == HeightSource::Tag);
    CHECK(map.buildings[1].footprint.size() == 3);

    REQUIRE(map.landuse.size() == 1);
    CHECK(map.landuse[0].kind == LandUseKind::Park);
    CHECK(haganav::core::landUseKindName(map.landuse[0].kind) == "park");

    CHECK(map.graph.nodes.size() == 4);
    REQUIRE(map.graph.edges.size() == 5);
    CHECK(map.graph.edges[4].from == 1);
    CHECK(map.graph.edges[4].to == 3);
    CHECK(map.graph.edges[4].road == 1);
    CHECK(map.graph.edges[4].length == doctest::Approx(40.0F));
}

TEST_CASE("a Hebrew street name keeps its exact UTF-8 bytes") {
    const auto result = loadCityMap(kDataDir / "sample_map.json");
    REQUIRE(result.map);
    CHECK(result.map->roads[0].nameHe == kHerzlHe);
    CHECK(result.map->roads[0].nameHe.size() == 17); // 8 letters x 2 bytes + 1 space
}

TEST_CASE("the small in-test map is valid") {
    const auto result = parseCityMap(kSmallMap);
    INFO("error was: " << result.error);
    CHECK(result.map);
}

TEST_CASE("a missing file gives an error, not a crash") {
    const auto result = loadCityMap(kDataDir / "no_such_map.json");
    checkError(result, "cannot open map file");
    checkError(result, "no_such_map.json");
}

TEST_CASE("text that is not JSON gives an error") {
    checkError(parseCityMap("{ this is not json"), "bad JSON");
    checkError(parseCityMap(""), "bad JSON");
    checkError(parseCityMap("[1, 2, 3]"), "top level");
}

TEST_CASE("a wrong format string is rejected") {
    checkError(parseCityMap(smallMapWith("\"haganav-map\"", "\"other-map\"")),
               "\"format\" is \"other-map\"");
}

TEST_CASE("a wrong version is rejected") {
    checkError(parseCityMap(smallMapWith("\"version\": 2", "\"version\": 3")),
               "unsupported version 3 (this game reads 1 to 2)");
    checkError(parseCityMap(smallMapWith("\"version\": 2", "\"version\": 0")),
               "unsupported version 0");
    checkError(parseCityMap(smallMapWith("\"version\": 2", "\"version\": \"2\"")),
               "\"version\" must be an integer");
}

TEST_CASE("a version 1 file still loads, with no height source") {
    // An old file has no height_source. If one turns up anyway, version 1
    // does not know it, so it is ignored like any unknown field.
    const std::string withSource = smallMapWith("\"version\": 2", "\"version\": 1");
    const std::string v1 = replaced(withSource, "\"height_source\": \"default\",", "");
    for (const std::string& text : {v1, withSource}) {
        const auto result = parseCityMap(text);
        INFO("error was: " << result.error);
        REQUIRE(result.map);
        REQUIRE(result.map->buildings.size() == 1);
        CHECK(result.map->buildings[0].height == doctest::Approx(6.0F));
        CHECK(result.map->buildings[0].heightSource == HeightSource::Unknown);
    }
}

TEST_CASE("every height source name loads") {
    const std::array<std::pair<std::string_view, HeightSource>, 4> names{{
        {"tag", HeightSource::Tag},
        {"levels", HeightSource::Levels},
        {"kind", HeightSource::Kind},
        {"default", HeightSource::Default},
    }};
    for (const auto& [name, source] : names) {
        const auto result =
            parseCityMap(smallMapWith("\"default\"", '"' + std::string(name) + '"'));
        INFO("name: " << name << ", error was: " << result.error);
        REQUIRE(result.map);
        CHECK(result.map->buildings[0].heightSource == source);
    }
}

TEST_CASE("a missing field is named in the error") {
    checkError(parseCityMap(smallMapWith("\"kind\": \"house\", ", "")),
               "buildings[0]: missing field \"kind\"");
}

TEST_CASE("road rules are checked") {
    checkError(parseCityMap(smallMapWith("\"points\": [[0, 0], [5, 0]]", "\"points\": [[0, 0]]")),
               "roads[0]: \"points\" needs at least 2 points");
    checkError(parseCityMap(smallMapWith("\"width\": 8", "\"width\": 0")),
               "roads[0]: width must be > 0");
    checkError(parseCityMap(smallMapWith("\"id\": 0", "\"id\": 3")),
               "roads[0]: \"id\" must equal the road's index");
    checkError(parseCityMap(smallMapWith("[5, 0]]", "[5]]")), "roads[0].points[1]");
}

TEST_CASE("building rules are checked") {
    checkError(parseCityMap(smallMapWith("\"height\": 6", "\"height\": -1")),
               "buildings[0]: height must be > 0");
    checkError(parseCityMap(smallMapWith("\"height_source\": \"default\",", "")),
               "buildings[0]: missing field \"height_source\"");
    checkError(parseCityMap(smallMapWith("\"default\"", "\"guess\"")),
               "buildings[0]: unknown height_source \"guess\"");
    checkError(parseCityMap(smallMapWith("\"default\"", "6")),
               "buildings[0]: \"height_source\" must be a string");
    checkError(parseCityMap(smallMapWith("[[1, 1], [2, 1], [2, 2]]", "[[1, 1], [2, 1]]")),
               "buildings[0]: \"footprint\" needs at least 3 points");
}

TEST_CASE("land use rules are checked") {
    checkError(parseCityMap(smallMapWith("\"park\"", "\"swamp\"")),
               "landuse[0]: unknown kind \"swamp\"");
    checkError(parseCityMap(smallMapWith("[[3, 3], [4, 3], [4, 4]]", "[[3, 3], [4, 3]]")),
               "landuse[0]: \"polygon\" needs at least 3 points");
}

TEST_CASE("places load with their kind and point") {
    const auto result = parseCityMap(smallMapWithPlaces(
        R"([{"osm_id": 7, "kind": "clinic", "point": [1.5, -2.5]},
            {"osm_id": 8, "kind": "hospital", "point": [10, 10]},
            {"osm_id": 9, "kind": "police", "point": [0, 0]}])")); // 8 is on the edge: inside
    INFO("error was: " << result.error);
    REQUIRE(result.map);
    const auto& places = result.map->places;
    REQUIRE(places.size() == 3);
    CHECK(places[0].osmId == 7);
    CHECK(places[0].kind == PlaceKind::Clinic);
    CHECK(places[0].point.x == doctest::Approx(1.5F));
    CHECK(places[0].point.y == doctest::Approx(-2.5F));
    CHECK(places[1].osmId == 8);
    CHECK(places[1].kind == PlaceKind::Hospital);
    CHECK(places[2].osmId == 9);
    CHECK(places[2].kind == PlaceKind::Police);
}

TEST_CASE("a file with no places list, or an empty one, has no places") {
    for (const std::string& text : {std::string(kSmallMap), smallMapWithPlaces("[]")}) {
        const auto result = parseCityMap(text);
        INFO("error was: " << result.error);
        REQUIRE(result.map);
        CHECK(result.map->places.empty());
    }
}

TEST_CASE("place rules are checked") {
    const auto parse = [](std::string_view places) {
        return parseCityMap(smallMapWithPlaces(places));
    };
    checkError(parse("7"), "places: must be an array");
    checkError(parse("null"), "places: must be an array");
    checkError(parse("[7]"), "places[0]: expected an object");
    checkError(parse(R"([{"kind": "clinic", "point": [1, 2]}])"),
               "places[0]: missing field \"osm_id\"");
    checkError(parse(R"([{"osm_id": 7, "point": [1, 2]}])"), "places[0]: missing field \"kind\"");
    checkError(parse(R"([{"osm_id": 7, "kind": "clinic"}])"), "places[0]: missing field \"point\"");
    checkError(parse(R"([{"osm_id": 7, "kind": "bakery", "point": [1, 2]}])"),
               "places[0]: unknown kind \"bakery\"");
    checkError(parse(R"([{"osm_id": 7, "kind": "clinic", "point": [1]}])"),
               "places[0].point: expected an array of 2 numbers");
    checkError(parse(R"([{"osm_id": 7, "kind": "clinic", "point": [1, 10.5]}])"),
               "places[0]: point is outside city.bounds");
}

TEST_CASE("graph rules are checked") {
    checkError(parseCityMap(smallMapWith("\"to\": 1", "\"to\": 2")),
               "graph.edges[0]: \"to\" index 2 is out of range");
    checkError(parseCityMap(smallMapWith("\"from\": 0", "\"from\": -1")),
               "graph.edges[0]: \"from\" index -1 is out of range");
    checkError(parseCityMap(smallMapWith("\"road\": 0", "\"road\": 1")),
               "graph.edges[0]: \"road\" index 1 is out of range");
    checkError(parseCityMap(smallMapWith("\"length\": 5", "\"length\": -0.5")),
               "graph.edges[0]: length must be >= 0");
}

TEST_CASE("city.center must be a real latitude and longitude") {
    checkError(parseCityMap(smallMapWith("[32.0, 35.0]", "[91.0, 35.0]")),
               "city.center: latitude must be between -90 and 90");
    checkError(parseCityMap(smallMapWith("[32.0, 35.0]", "[32.0, -180.5]")),
               "city.center: longitude must be between -180 and 180");
    // The limits themselves are fine.
    const auto result = parseCityMap(smallMapWith("[32.0, 35.0]", "[-90.0, 180.0]"));
    INFO("error was: " << result.error);
    CHECK(result.map);
}

TEST_CASE("every point must lie inside city.bounds") {
    checkError(parseCityMap(smallMapWith("[[0, 0], [5, 0]]", "[[0, 0], [11, 0]]")),
               "roads[0].points[1]: point is outside city.bounds");
    checkError(parseCityMap(smallMapWith("[[1, 1], [2, 1], [2, 2]]", "[[1, 1], [2, 1], [2, 12]]")),
               "buildings[0].footprint[2]: point is outside city.bounds");
    checkError(parseCityMap(smallMapWith("[[3, 3], [4, 3], [4, 4]]", "[[3, 3], [40, 3], [4, 4]]")),
               "landuse[0].polygon[1]: point is outside city.bounds");
    checkError(
        parseCityMap(smallMapWith("\"nodes\": [[0, 0], [5, 0]]", "\"nodes\": [[0, 0], [5, -20]]")),
        "graph.nodes[1]: point is outside city.bounds");
    // Points on the edge of the box count as inside. Here the road and the
    // graph nodes touch the south and west edges, and the park touches the
    // north-east corner.
    const auto result = parseCityMap(smallMapWith("[-10, -10, 10, 10]", "[0, 0, 5, 4]"));
    INFO("error was: " << result.error);
    CHECK(result.map);
}

TEST_CASE("polygons must be counter-clockwise with no repeated closing point") {
    checkError(parseCityMap(smallMapWith("[[1, 1], [2, 1], [2, 2]]", "[[1, 1], [2, 2], [2, 1]]")),
               "buildings[0]: \"footprint\" must be counter-clockwise");
    checkError(parseCityMap(smallMapWith("[[3, 3], [4, 3], [4, 4]]", "[[3, 3], [4, 4], [4, 3]]")),
               "landuse[0]: \"polygon\" must be counter-clockwise");
    // All points on one line: the area is zero, so there is no direction.
    checkError(parseCityMap(smallMapWith("[[1, 1], [2, 1], [2, 2]]", "[[1, 1], [2, 1], [3, 1]]")),
               "buildings[0]: \"footprint\" must be counter-clockwise");
    checkError(
        parseCityMap(smallMapWith("[[1, 1], [2, 1], [2, 2]]", "[[1, 1], [2, 1], [2, 2], [1, 1]]")),
        "buildings[0]: \"footprint\" repeats its first point at the end");
    checkError(
        parseCityMap(smallMapWith("[[3, 3], [4, 3], [4, 4]]", "[[3, 3], [4, 3], [4, 4], [3, 3]]")),
        "landuse[0]: \"polygon\" repeats its first point at the end");
}

TEST_CASE("a thin counter-clockwise footprint far from the origin is accepted") {
    // A 0.3 m x 5 m triangle about 5 km out. Twice its area is only 1.5 m^2.
    // The products in the area formula are about 25 million here. In float,
    // each one can be off by about 1, which could flip the sign.
    const std::string farMap = replaced(
        smallMapWith("[-10, -10, 10, 10]", "[-10, -10, 6000, 6000]"), "[[1, 1], [2, 1], [2, 2]]",
        "[[5000.1, 5000.1], [5000.4, 5000.1], [5000.4, 5005.1]]");
    const auto result = parseCityMap(farMap);
    INFO("error was: " << result.error);
    CHECK(result.map);
}

TEST_CASE("graph edges must use drivable roads") {
    checkError(parseCityMap(smallMapWith("\"drivable\": true", "\"drivable\": false")),
               "graph.edges[0]: road 0 is not drivable");
}

TEST_CASE("a one-way road has edges only along its point order") {
    const std::string oneway = smallMapWith("\"oneway\": false", "\"oneway\": true");
    const auto forward = parseCityMap(oneway);
    INFO("error was: " << forward.error);
    CHECK(forward.map);

    // Add an edge back from node 1 to node 0. That breaks the rule.
    const std::string bothWays = replaced(oneway, R"({"from": 0, "to": 1, "length": 5, "road": 0})",
                                          R"({"from": 0, "to": 1, "length": 5, "road": 0},
                    {"from": 1, "to": 0, "length": 5, "road": 0})");
    checkError(parseCityMap(bothWays),
               "graph.edges[1]: road 0 is one-way, but this edge goes against its point order");

    // A closed one-way loop, like a roundabout, goes 0 -> 1 on one half and
    // 1 -> 0 on the other half. Both edges follow the point order.
    const std::string loop =
        replaced(replaced(bothWays, "\"points\": [[0, 0], [5, 0]]",
                          "\"points\": [[0, 0], [5, 0], [5, 5], [0, 5], [0, 0]]"),
                 "\"nodes\": [[0, 0], [5, 0]]", "\"nodes\": [[0, 0], [5, 5]]");
    const auto loopResult = parseCityMap(loop);
    INFO("loop error was: " << loopResult.error);
    CHECK(loopResult.map);
}

TEST_CASE("numbers too large for a float are rejected") {
    checkError(parseCityMap(smallMapWith("\"width\": 8", "\"width\": 1e300")),
               "roads[0]: \"width\" is too large");
    checkError(parseCityMap(smallMapWith("\"height\": 6", "\"height\": 1e300")),
               "buildings[0]: \"height\" is too large");
    checkError(parseCityMap(smallMapWith("\"length\": 5", "\"length\": 1e300")),
               "graph.edges[0]: \"length\" is too large");
    checkError(parseCityMap(smallMapWith("[[0, 0], [5, 0]]", "[[1e300, 0], [5, 0]]")),
               "roads[0].points[0]: x is too large");
    checkError(parseCityMap(smallMapWith("[-10, -10, 10, 10]", "[-1e300, -10, 10, 10]")),
               "city.bounds: min_x is too large");
}

TEST_CASE("an osm_id above the int64 range is rejected, not wrapped") {
    // 2^63 is one more than INT64_MAX.
    checkError(parseCityMap(smallMapWith("\"osm_id\": 1", "\"osm_id\": 9223372036854775808")),
               "roads[0]: \"osm_id\" is too large");
    const auto result =
        parseCityMap(smallMapWith("\"osm_id\": 1", "\"osm_id\": 9223372036854775807"));
    REQUIRE(result.map);
    CHECK(result.map->roads[0].osmId == 9223372036854775807LL);
}

TEST_CASE("fields with the wrong type are rejected") {
    checkError(parseCityMap(smallMapWith("\"oneway\": false", "\"oneway\": 1")),
               "roads[0]: \"oneway\" must be true or false");
    checkError(parseCityMap(smallMapWith("\"points\": [[0, 0], [5, 0]]", "\"points\": \"x\"")),
               "roads[0]: \"points\" must be an array of points");
    checkError(parseCityMap(smallMapWith("\"kind\": \"house\"", "\"kind\": 7")),
               "buildings[0]: \"kind\" must be a string");
    checkError(parseCityMap(smallMapWith("\"width\": 8", "\"width\": \"wide\"")),
               "roads[0]: \"width\" must be a number");
}

TEST_CASE("unknown fields are ignored") {
    const auto result =
        parseCityMap(smallMapWith("\"version\": 2", "\"version\": 2, \"future\": [1, 2]"));
    INFO("error was: " << result.error);
    CHECK(result.map);
}
