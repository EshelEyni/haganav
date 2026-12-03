#pragma once

// Israeli street details from docs/art-direction.md: paver sidewalks and
// painted curbs.

#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// Heights of the sidewalk and curb layers. They lie under the road layer
// (kRoadLayerHeight) and are drawn before it. Like the other flat layers,
// they are drawn in order with no depth writes, so these only give a lift.
inline constexpr float kSidewalkLayerHeight = 0.14F;
inline constexpr float kCurbLayerHeight = 0.16F;

// Curb sizes, in meters.
inline constexpr float kCurbWidth = 0.35F;       // the visible top of a curb stone
inline constexpr float kCurbStripeLength = 1.0F; // one painted curb stone
inline constexpr float kRedCurbReach = 20.0F;    // red-white curbs this close to a junction

// One arm of a junction: the road that leaves it toward one neighbor node.
struct JunctionArm {
    std::size_t neighbor = 0; // index into RoadGraph::nodes
    std::size_t road = 0;     // index into CityMap::roads
};

// A road graph node where 3 or more streets meet.
struct Junction {
    std::size_t node = 0; // index into RoadGraph::nodes
    Vec2 position;
    std::vector<JunctionArm> arms; // sorted by neighbor index
};

// Finds the junctions of a road graph. An arm is a distinct neighbor node.
// A two-way road has an edge each way, but it is one arm. So a road that just
// passes through a node gives it 2 arms, and the node is not a junction.
//
// Only streets count as arms. Service roads (driveways and parking aisles)
// do not: otherwise every driveway would get red curbs.
[[nodiscard]] std::vector<Junction> findJunctions(const RoadGraph& graph,
                                                  std::span<const Road> roads);

// How a curb is painted.
enum class CurbPaint : std::uint8_t {
    None,      // no curb
    White,     // small streets
    BlueWhite, // paid parking, along bigger streets
    RedWhite,  // no stopping, near junctions
};

// How one road looks at its edges.
struct StreetStyle {
    float sidewalk = 0.0F;            // meters of sidewalk on each side; 0 means none
    CurbPaint curb = CurbPaint::None; // curb paint away from junctions
};

// The style of a road, from its kind. Residential roads and bigger city
// roads get sidewalks and curbs. Shared streets are pavers from edge to edge,
// so they get none. Neither do highways, service roads and paths.
[[nodiscard]] StreetStyle streetStyle(const Road& road);

// A stretch of curb with one paint. Start and end are meters along the road,
// from its first point.
struct CurbSpan {
    float start = 0.0F;
    float end = 0.0F;
    CurbPaint paint = CurbPaint::None;
};

// Splits a curb `length` meters long into spans. Within kRedCurbReach of a
// junction (measured along the road) the curb is red-white. Elsewhere it has
// the `elsewhere` paint. `junctionStations` are the junctions' distances
// along the road. The spans cover 0 to `length` in order, with no gaps.
[[nodiscard]] std::vector<CurbSpan> curbSpans(float length, std::span<const float> junctionStations,
                                              CurbPaint elsewhere);

// Sidewalks and curbs for a whole map, in draw order: all sidewalks, then all
// curbs. Draw them before the roads.
//
// Each is a ribbon wider than its road. The road is drawn over it and covers
// its middle, so only the edges show. Where a side street joins, its asphalt
// covers the curb across its mouth, so curbs stop at corners by themselves.
[[nodiscard]] std::vector<MaterialMesh> buildSidewalkAndCurbMeshes(const CityMap& map);

} // namespace haganav::core
