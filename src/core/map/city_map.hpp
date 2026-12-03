#pragma once

// Plain data for one city map, and the loader that reads it from a JSON file.
// The file format is described in docs/map-format.md.
//
// This header does not include the JSON library on purpose. Only city_map.cpp
// knows about JSON, so the rest of the game sees plain structs.

#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace haganav::core {

// The map file format version this loader understands.
inline constexpr int kMapFormatVersion = 1;

// Information about the whole city.
struct CityInfo {
    std::string id;         // config key, for example "rosh-haayin"
    std::string name;       // English name
    std::string nameHe;     // Hebrew name, UTF-8
    double centerLat = 0.0; // WGS84 degrees of the local origin (0, 0)
    double centerLon = 0.0;
    Vec2 boundsMin;           // meters, south-west corner
    Vec2 boundsMax;           // meters, north-east corner
    std::string osmTimestamp; // OSM data time, or empty
};

// One road, as a center line.
struct Road {
    std::int64_t osmId = 0;
    std::string kind;   // OSM "highway" value, for example "residential"
    float width = 0.0F; // full width in meters, > 0
    bool oneway = false;
    bool drivable = false;
    std::string nameHe;       // UTF-8, may be empty
    std::string nameEn;       // may be empty
    std::vector<Vec2> points; // at least 2
};

// One building: a footprint polygon pushed up to a height.
// It is called MapBuilding, not Building, because core/world.hpp already has a
// Building in this namespace. Two different types with one name break the
// One Definition Rule, and the program can crash with no compiler error.
struct MapBuilding {
    std::int64_t osmId = 0;
    std::string kind;            // OSM "building" value, for example "house"
    float height = 0.0F;         // meters, > 0
    std::vector<Vec2> footprint; // counter-clockwise, at least 3 points
};

enum class LandUseKind : std::uint8_t {
    Residential,
    Commercial,
    Industrial,
    Park,
    Grass,
    Forest,
    Farmland,
    Water,
};

// One land use area, such as a park or a field.
struct LandUse {
    std::int64_t osmId = 0;
    LandUseKind kind = LandUseKind::Residential;
    std::vector<Vec2> polygon; // counter-clockwise, at least 3 points
};

// A directed edge in the road graph.
struct RoadEdge {
    std::size_t from = 0; // index into RoadGraph::nodes
    std::size_t to = 0;   // index into RoadGraph::nodes
    float length = 0.0F;  // meters along the road, >= 0
    std::size_t road = 0; // index into CityMap::roads
};

// The road graph that AI drivers use to find routes.
struct RoadGraph {
    std::vector<Vec2> nodes;
    std::vector<RoadEdge> edges;
};

// A whole city map, as loaded from a map file.
struct CityMap {
    std::string attribution; // credit text; the game must show it
    CityInfo city;
    std::vector<Road> roads; // roads[i] has id i in the file
    std::vector<MapBuilding> buildings;
    std::vector<LandUse> landuse;
    RoadGraph graph;
};

// Either a loaded map, or an error message. Never both.
struct MapLoadResult {
    std::optional<CityMap> map;
    std::string error;
};

// Parses map JSON text (UTF-8) and checks it against the v1 rules.
[[nodiscard]] MapLoadResult parseCityMap(std::string_view json);

// Reads a map file from disk, then parses it like parseCityMap.
[[nodiscard]] MapLoadResult loadCityMap(const std::filesystem::path& path);

// The file name of a land use kind, for example "park".
[[nodiscard]] std::string_view landUseKindName(LandUseKind kind);

} // namespace haganav::core
