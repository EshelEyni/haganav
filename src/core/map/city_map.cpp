#include "core/map/city_map.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <ios>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

using Json = nlohmann::json;

constexpr std::string_view kFormatName = "haganav-map";

// The land use names in the file, in the same order as LandUseKind.
constexpr std::array<std::pair<std::string_view, LandUseKind>, 8> kLandUseNames = {{
    {"residential", LandUseKind::Residential},
    {"commercial", LandUseKind::Commercial},
    {"industrial", LandUseKind::Industrial},
    {"park", LandUseKind::Park},
    {"grass", LandUseKind::Grass},
    {"forest", LandUseKind::Forest},
    {"farmland", LandUseKind::Farmland},
    {"water", LandUseKind::Water},
}};

// The height_source names in a version 2 file. Unknown has no name: it only
// stands for a version 1 file, which has no such field.
constexpr std::array<std::pair<std::string_view, HeightSource>, 4> kHeightSourceNames = {{
    {"tag", HeightSource::Tag},
    {"levels", HeightSource::Levels},
    {"kind", HeightSource::Kind},
    {"default", HeightSource::Default},
}};

// A problem in the map data. We throw it deep inside the parser and catch it
// in parseCityMap(). It never leaves this file, so callers only ever see a
// MapLoadResult. Throwing keeps the many small checks short: no need to pass
// an error back up through every helper by hand.
class MapFormatError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

[[noreturn]] void fail(const std::string& where, std::string_view what) {
    throw MapFormatError(where + ": " + std::string(what));
}

std::string indexed(std::string_view name, std::size_t index) {
    return std::string(name) + "[" + std::to_string(index) + "]";
}

// Returns obj[key]. Fails with a clear message if obj is not an object or the key is missing.
const Json& field(const Json& obj, const char* key, const std::string& where) {
    if (!obj.is_object()) {
        fail(where, "expected an object");
    }
    const auto it = obj.find(key);
    if (it == obj.end()) {
        fail(where, std::string("missing field \"") + key + "\"");
    }
    return *it;
}

std::string readString(const Json& obj, const char* key, const std::string& where) {
    const Json& value = field(obj, key, where);
    if (!value.is_string()) {
        fail(where, std::string("\"") + key + "\" must be a string");
    }
    // nlohmann stores JSON strings as UTF-8 bytes in a std::string.
    // We copy the bytes as they are, so Hebrew text is not changed.
    return value.get<std::string>();
}

bool readBool(const Json& obj, const char* key, const std::string& where) {
    const Json& value = field(obj, key, where);
    if (!value.is_boolean()) {
        fail(where, std::string("\"") + key + "\" must be true or false");
    }
    return value.get<bool>();
}

std::int64_t readInt(const Json& obj, const char* key, const std::string& where) {
    const Json& value = field(obj, key, where);
    if (!value.is_number_integer()) {
        fail(where, std::string("\"") + key + "\" must be an integer");
    }
    // nlohmann keeps big positive numbers as unsigned. One above INT64_MAX
    // would wrap to a negative number in get<std::int64_t>(), so reject it first.
    if (value.is_number_unsigned() &&
        std::cmp_greater(value.get<std::uint64_t>(), std::numeric_limits<std::int64_t>::max())) {
        fail(where, std::string("\"") + key + "\" is too large");
    }
    return value.get<std::int64_t>();
}

double toFiniteNumber(const Json& value, const std::string& where, std::string_view name) {
    if (!value.is_number()) {
        fail(where, std::string(name) + " must be a number");
    }
    const double number = value.get<double>();
    if (!std::isfinite(number)) {
        fail(where, std::string(name) + " must be finite");
    }
    return number;
}

// Turns a double into a float, but only if it fits.
// A cast does not check the range for you: converting a double that is
// outside float's range (such as 1e300) is undefined behavior in C++.
float toFloat(double value, const std::string& where, std::string_view name) {
    if (std::abs(value) > static_cast<double>(std::numeric_limits<float>::max())) {
        fail(where, std::string(name) + " is too large");
    }
    return static_cast<float>(value);
}

double readNumber(const Json& obj, const char* key, const std::string& where) {
    return toFiniteNumber(field(obj, key, where), where, std::string("\"") + key + "\"");
}

float readFloat(const Json& obj, const char* key, const std::string& where) {
    return toFloat(readNumber(obj, key, where), where, std::string("\"") + key + "\"");
}

// Reads a JSON array of exactly `count` numbers, such as [x, y].
std::vector<double> readNumbers(const Json& value, std::size_t count, const std::string& where) {
    if (!value.is_array() || value.size() != count) {
        fail(where, "expected an array of " + std::to_string(count) + " numbers");
    }
    std::vector<double> numbers;
    numbers.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        numbers.push_back(toFiniteNumber(value[i], where, indexed("item", i)));
    }
    return numbers;
}

Vec2 readPoint(const Json& value, const std::string& where) {
    const std::vector<double> xy = readNumbers(value, 2, where);
    return {toFloat(xy[0], where, "x"), toFloat(xy[1], where, "y")};
}

std::vector<Vec2> readPoints(const Json& obj, const char* key, const std::string& where,
                             std::size_t minCount) {
    const Json& value = field(obj, key, where);
    if (!value.is_array()) {
        fail(where, std::string("\"") + key + "\" must be an array of points");
    }
    if (value.size() < minCount) {
        fail(where,
             std::string("\"") + key + "\" needs at least " + std::to_string(minCount) + " points");
    }
    std::vector<Vec2> points;
    points.reserve(value.size());
    for (std::size_t i = 0; i < value.size(); ++i) {
        points.push_back(readPoint(value[i], where + "." + indexed(key, i)));
    }
    return points;
}

// Reads an array field and calls readItem(item, "name[i]") for each element.
template <typename T, typename ReadItem>
std::vector<T> readArray(const Json& root, const char* key, ReadItem readItem) {
    const Json& value = field(root, key, "map");
    if (!value.is_array()) {
        fail(key, "must be an array");
    }
    std::vector<T> items;
    items.reserve(value.size());
    for (std::size_t i = 0; i < value.size(); ++i) {
        items.push_back(readItem(value[i], indexed(key, i), i));
    }
    return items;
}

CityInfo readCity(const Json& root) {
    const std::string where = "city";
    const Json& obj = field(root, "city", "map");
    CityInfo city;
    city.id = readString(obj, "id", where);
    city.name = readString(obj, "name", where);
    city.nameHe = readString(obj, "name_he", where);
    const std::vector<double> center = readNumbers(field(obj, "center", where), 2, "city.center");
    city.centerLat = center[0];
    city.centerLon = center[1];
    const std::vector<double> bounds = readNumbers(field(obj, "bounds", where), 4, "city.bounds");
    city.boundsMin = {toFloat(bounds[0], "city.bounds", "min_x"),
                      toFloat(bounds[1], "city.bounds", "min_y")};
    city.boundsMax = {toFloat(bounds[2], "city.bounds", "max_x"),
                      toFloat(bounds[3], "city.bounds", "max_y")};
    if (city.boundsMin.x > city.boundsMax.x || city.boundsMin.y > city.boundsMax.y) {
        fail("city.bounds", "min must not be greater than max");
    }
    city.osmTimestamp = readString(obj, "osm_timestamp", where);
    return city;
}

Road readRoad(const Json& obj, const std::string& where, std::size_t index) {
    const std::int64_t id = readInt(obj, "id", where);
    if (std::cmp_not_equal(id, index)) {
        fail(where, "\"id\" must equal the road's index (" + std::to_string(index) + ")");
    }
    Road road;
    road.osmId = readInt(obj, "osm_id", where);
    road.kind = readString(obj, "kind", where);
    road.width = readFloat(obj, "width", where);
    if (!(road.width > 0.0F)) {
        fail(where, "width must be > 0");
    }
    road.oneway = readBool(obj, "oneway", where);
    road.drivable = readBool(obj, "drivable", where);
    road.nameHe = readString(obj, "name_he", where);
    road.nameEn = readString(obj, "name_en", where);
    road.points = readPoints(obj, "points", where, 2);
    return road;
}

HeightSource readHeightSource(const Json& obj, const std::string& where) {
    const std::string name = readString(obj, "height_source", where);
    for (const auto& [fileName, source] : kHeightSourceNames) {
        if (fileName == name) {
            return source;
        }
    }
    fail(where, "unknown height_source \"" + name + "\"");
}

MapBuilding readBuilding(const Json& obj, const std::string& where, std::int64_t version) {
    MapBuilding building;
    building.osmId = readInt(obj, "osm_id", where);
    building.kind = readString(obj, "kind", where);
    building.height = readFloat(obj, "height", where);
    if (!(building.height > 0.0F)) {
        fail(where, "height must be > 0");
    }
    // Version 1 has no height_source. The building keeps Unknown, and the
    // game reads its height the old way (see hasGuessedHeight()).
    if (version >= 2) {
        building.heightSource = readHeightSource(obj, where);
    }
    building.footprint = readPoints(obj, "footprint", where, 3);
    return building;
}

LandUse readLandUse(const Json& obj, const std::string& where, std::size_t /*index*/) {
    LandUse area;
    area.osmId = readInt(obj, "osm_id", where);
    const std::string kind = readString(obj, "kind", where);
    std::optional<LandUseKind> parsedKind;
    for (const auto& [name, value] : kLandUseNames) {
        if (name == kind) {
            parsedKind = value;
        }
    }
    if (!parsedKind) {
        fail(where, "unknown kind \"" + kind + "\"");
    }
    area.kind = *parsedKind;
    area.polygon = readPoints(obj, "polygon", where, 3);
    return area;
}

// Reads an integer index and checks that 0 <= index < count.
std::size_t readIndex(const Json& obj, const char* key, const std::string& where,
                      std::size_t count) {
    const std::int64_t value = readInt(obj, key, where);
    // std::cmp_* compare signed and unsigned numbers safely: -1 is never >= count.
    if (std::cmp_less(value, 0) || std::cmp_greater_equal(value, count)) {
        fail(where, std::string("\"") + key + "\" index " + std::to_string(value) +
                        " is out of range (count is " + std::to_string(count) + ")");
    }
    return static_cast<std::size_t>(value);
}

RoadGraph readGraph(const Json& root, std::size_t roadCount) {
    const Json& obj = field(root, "graph", "map");
    RoadGraph graph;

    const Json& nodes = field(obj, "nodes", "graph");
    if (!nodes.is_array()) {
        fail("graph.nodes", "must be an array of points");
    }
    graph.nodes.reserve(nodes.size());
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        graph.nodes.push_back(readPoint(nodes[i], indexed("graph.nodes", i)));
    }

    const Json& edges = field(obj, "edges", "graph");
    if (!edges.is_array()) {
        fail("graph.edges", "must be an array");
    }
    graph.edges.reserve(edges.size());
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const std::string where = indexed("graph.edges", i);
        RoadEdge edge;
        edge.from = readIndex(edges[i], "from", where, graph.nodes.size());
        edge.to = readIndex(edges[i], "to", where, graph.nodes.size());
        edge.length = readFloat(edges[i], "length", where);
        if (!(edge.length >= 0.0F)) {
            fail(where, "length must be >= 0");
        }
        edge.road = readIndex(edges[i], "road", where, roadCount);
        graph.edges.push_back(edge);
    }
    return graph;
}

CityMap readCityMap(const Json& root) {
    if (!root.is_object()) {
        fail("map", "the top level must be a JSON object");
    }
    const std::string format = readString(root, "format", "map");
    if (format != kFormatName) {
        fail("map",
             R"("format" is ")" + format + R"(", expected ")" + std::string(kFormatName) + '"');
    }
    const std::int64_t version = readInt(root, "version", "map");
    if (version < kOldestMapFormatVersion || version > kMapFormatVersion) {
        fail("map", "unsupported version " + std::to_string(version) + " (this game reads " +
                        std::to_string(kOldestMapFormatVersion) + " to " +
                        std::to_string(kMapFormatVersion) + ")");
    }

    CityMap map;
    map.attribution = readString(root, "attribution", "map");
    map.city = readCity(root);
    map.roads = readArray<Road>(root, "roads", readRoad);
    // readArray calls its reader with (item, where, index). A building also
    // needs the version, so this lambda "captures" it: [version] copies the
    // number into the lambda, and the lambda passes it on.
    map.buildings = readArray<MapBuilding>(
        root, "buildings",
        [version](const Json& obj, const std::string& where, std::size_t /*index*/) {
            return readBuilding(obj, where, version);
        });
    map.landuse = readArray<LandUse>(root, "landuse", readLandUse);
    map.graph = readGraph(root, map.roads.size());
    return map;
}

} // namespace

MapLoadResult parseCityMap(std::string_view json) {
    // This is the boundary. Exceptions from nlohmann and from our own checks
    // stop here and turn into an error message. Nothing is thrown to the caller.
    try {
        const Json root = Json::parse(json.begin(), json.end());
        return {readCityMap(root), {}};
    } catch (const Json::parse_error& e) {
        return {std::nullopt, std::string("bad JSON: ") + e.what()};
    } catch (const Json::exception& e) {
        return {std::nullopt, std::string("JSON error: ") + e.what()};
    } catch (const MapFormatError& e) {
        return {std::nullopt, e.what()};
    }
}

MapLoadResult loadCityMap(const std::filesystem::path& path) {
    // u8string() gives the path as UTF-8, so a Hebrew folder name prints correctly.
    const std::u8string pathU8 = path.u8string();
    const std::string pathText(pathU8.begin(), pathU8.end());

    // Binary mode: read the bytes exactly as they are on disk.
    // Text mode on Windows could change line endings, and we want raw UTF-8.
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        return {std::nullopt, "cannot open map file: " + pathText};
    }
    // Read the file in chunks. At the end of the file, read() sets eof and
    // fail, which is normal. Only bad() means a real read error.
    std::string bytes;
    std::array<char, 4096> chunk{};
    while (file.read(chunk.data(), static_cast<std::streamsize>(chunk.size())) ||
           file.gcount() > 0) {
        bytes.append(chunk.data(), static_cast<std::size_t>(file.gcount()));
    }
    if (file.bad()) {
        return {std::nullopt, "cannot read map file: " + pathText};
    }

    MapLoadResult result = parseCityMap(bytes);
    if (!result.map) {
        result.error = pathText + ": " + result.error;
    }
    return result;
}

std::string_view landUseKindName(LandUseKind kind) {
    for (const auto& [name, value] : kLandUseNames) {
        if (value == kind) {
            return name;
        }
    }
    return "unknown";
}

} // namespace haganav::core
