#pragma once

// Israeli street details from docs/art-direction.md: paver sidewalks,
// painted curbs, and worn road markings (center lines, zebra crossings, and
// stop lines with the word עצור).

#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace haganav::core {

// Heights of the street detail layers. Like the other flat layers, they are
// drawn in order with no depth writes, so these only give a little lift.
// Sidewalks and curbs lie under the road layer (kRoadLayerHeight) and are
// drawn before it. Paint lies on top and is drawn after it.
inline constexpr float kSidewalkLayerHeight = 0.14F;
inline constexpr float kCurbLayerHeight = 0.16F;
inline constexpr float kPaintLayerHeight = 0.20F;

// Sizes, in meters.
inline constexpr float kCurbWidth = 0.35F;       // the visible top of a curb stone
inline constexpr float kCurbStripeLength = 1.0F; // one painted curb stone
inline constexpr float kRedCurbReach = 20.0F;    // red-white curbs this close to a junction
inline constexpr float kCrossingLength = 3.0F;   // zebra stripes, along the road
inline constexpr float kZebraStripeWidth = 0.5F; // one stripe, across the road
inline constexpr float kZebraGap = 0.5F;         // between two stripes
inline constexpr float kCenterDashLength = 3.0F; // dashed center line
inline constexpr float kCenterDashGap = 4.0F;
inline constexpr float kCenterLineWidth = 0.15F;
inline constexpr float kStopLineWidth = 0.5F;
inline constexpr float kStopTextLength = 1.6F; // the letters of עצור, along the road

// One arm of a junction: the road that leaves it toward one neighbor node.
struct JunctionArm {
    std::size_t neighbor = 0; // index into RoadGraph::nodes
    std::size_t road = 0;     // index into CityMap::roads
    bool inbound = false;     // cars may drive along it toward the junction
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
// do not: otherwise every driveway would get zebra crossings and red curbs.
[[nodiscard]] std::vector<Junction> findJunctions(const RoadGraph& graph,
                                                  std::span<const Road> roads);

// How a curb is painted.
enum class CurbPaint : std::uint8_t {
    None,      // no curb
    White,     // small streets
    BlueWhite, // paid parking, along bigger streets
    RedWhite,  // no stopping, near junctions
};

// How one road looks at its edges and in its middle.
struct StreetStyle {
    float sidewalk = 0.0F;            // meters of sidewalk on each side; 0 means none
    CurbPaint curb = CurbPaint::None; // curb paint away from junctions
    bool centerLine = false;          // a dashed line down the middle
    int rank = 0;                     // bigger roads rank higher
};

// The style of a road, from its kind and width. Residential roads and bigger
// city roads get sidewalks and curbs. Shared streets are pavers from edge to
// edge, so they get none. Neither do highways, service roads and paths.
// Tertiary and bigger roads with room for two lanes get a center line.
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
// along the road. A junction just past an end has a station below 0 or above
// `length`. The spans cover 0 to `length` in order, with no gaps.
[[nodiscard]] std::vector<CurbSpan> curbSpans(float length, std::span<const float> junctionStations,
                                              CurbPaint elsewhere);

// The curb spans of every road, by road index, painted the way
// buildStreetMeshes paints them. Both sides of a road share its spans. The
// red-white spans also count junctions just past a road's ends, where a
// street was split into two ways. A road with no curb in streetStyle() gets
// no spans. Stations are meters along the road's center line, from its first
// point. Parked cars use this, so they never stand at a red-white curb.
[[nodiscard]] std::vector<std::vector<CurbSpan>> roadCurbSpans(const CityMap& map,
                                                               std::span<const Junction> junctions);

// The center line of each road graph edge in `edges` (indices into
// RoadGraph::edges), in the same order: the points of the edge's road from
// its `from` node to its `to` node, both included. No other graph node lies
// between them. A line is empty when the index or the edge is out of range,
// or when the road does not link the two nodes. The walk network uses this.
[[nodiscard]] std::vector<std::vector<Vec2>> edgeCenterLines(const CityMap& map,
                                                             std::span<const std::size_t> edges);

// What a piece of road paint is.
enum class PaintKind : std::uint8_t {
    CenterDash,
    ZebraStripe,
    StopLine,
    StopText, // one letter of עצור
};

// One flat piece of paint on the road.
struct PaintPiece {
    PaintKind kind = PaintKind::CenterDash;
    std::vector<Vec2> outline; // counter-clockwise
    std::uint8_t alpha = 255;  // worn paint: 55-90% (140-230)
};

// Lays out the paint on every road:
// - a dashed center line on tertiary and bigger roads, which stops short of
//   each junction;
// - a zebra crossing on every arm of a junction that has sidewalks;
// - on each minor arm (one that ranks below the junction's biggest road), a
//   stop line across the lane that drives toward the junction, and עצור
//   painted in that lane, facing the driver.
// A marking that would not fit on its arm is left out. An arm shares its
// length with the next junction, so it gets at most half of it. The arm is
// followed through nodes where a road is just split in two, so a split
// never hides the next junction.
[[nodiscard]] std::vector<PaintPiece> layoutRoadPaint(const CityMap& map,
                                                      std::span<const Junction> junctions);

// One zebra crossing that layoutRoadPaint() paints.
struct ZebraCrossing {
    std::size_t node = 0;    // the junction's road graph node
    std::size_t road = 0;    // the road under the zebra's center (index into CityMap::roads)
    Vec2 center;             // the middle of the zebra
    Vec2 across;             // unit vector across the road
    float halfLength = 0.0F; // half the road width: from the center to a curb
};

// The zebra crossings that layoutRoadPaint() paints, in the order it paints
// them. A crossing that layoutRoadPaint() leaves out (it does not fit, or it
// would overlap another marking) is left out here too: both use the same
// code. Where a street is split into two ways near the junction, a crossing
// past the split gets the second way as its road. The walk network uses this.
[[nodiscard]] std::vector<ZebraCrossing> layoutCrossings(const CityMap& map,
                                                         std::span<const Junction> junctions);

// All the street meshes for the renderer, in three groups. Draw them in this
// order: each group covers the one before it.
struct StreetMeshes {
    std::vector<MaterialMesh> underRoads; // sidewalks, then curbs
    std::vector<MaterialMesh> roads;      // the road surfaces (buildRoadMeshes)
    std::vector<MaterialMesh> overRoads;  // the road paint
};

// Builds sidewalks, curbs, roads and paint for a whole map.
//
// Sidewalks and curbs are ribbons wider than their road, drawn under it. The
// road then covers their middle, and only the edges show. Where a side street
// joins, its asphalt covers the curb across its mouth, so curbs stop at
// corners by themselves.
[[nodiscard]] StreetMeshes buildStreetMeshes(const CityMap& map);

} // namespace haganav::core
