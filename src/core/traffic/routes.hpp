#pragma once

// Traffic routes: how the lanes join up at the road graph's nodes.
//
// A lane (lanes.hpp) runs from one graph node to the next. An AI car drives
// a lane, then turns into the next lane at the node, and so on. This file
// gives the pieces of that route:
// - lanePath(): a lane, cut back short of the nodes at its two ends, so the
//   car has room to turn.
// - turnPath(): a smooth curve from the end of one lane to the start of the
//   next one.
// - pickNextEdge(): which road the car takes at the next node.
//
// Both paths are PathPoint lists (path.hpp), ready for the traffic driver
// (driver.hpp). Their points are at most kPathStep apart, and each point has
// a speed cap that slows the car down for curves.
//
// This is pure logic with no raylib and no Box2D.

#include "core/art/mulberry32.hpp"
#include "core/map/city_map.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- Setbacks -------------------------------------------------------------------
// A lane's path stops a little before each node. The turn to the next lane
// fills the gap. The gap is the node's "setback".

// At a junction (a node with 3 or more arms) the setback is the widest arm's
// half width plus kJunctionSetbackExtra, kept between the two limits. So a
// turn starts at the edge of the crossing road, not in its middle. The
// lower limit keeps a turn wide enough for an AI car. The tightest circle a
// car can drive has a radius of about 3.7 m at rest, and more as it speeds
// up (see maxSteerAngle() in core/car.hpp). With this limit, a right turn
// between two 6.5 m streets has a radius of about 4.7 m at its tightest.
inline constexpr float kJunctionSetbackExtra = 1.5F; // meters
inline constexpr float kMinJunctionSetback = 6.5F;   // meters
inline constexpr float kMaxJunctionSetback = 12.0F;  // meters

// A node with 2 arms is a bend, or a place where one road becomes another.
// A short setback is enough to round off a gentle bend. A bend sharper than
// kSharpTurnDegrees gets the junction setback, like a junction's turn. A
// dead end (1 arm) has no setback at all.
inline constexpr float kTwoArmSetback = 3.0F; // meters

// A lane shorter than its two setbacks plus this keeps only its middle point.
inline constexpr float kMinTrimmedLane = 1.0F; // meters

// --- Paths ----------------------------------------------------------------------

// The largest gap between two points of a lane path or a turn path.
inline constexpr float kPathStep = 1.0F; // meters

// A turn is a cubic Bezier curve. Its two inner control points sit this
// many times the distance between its two ends along each lane's direction.
inline constexpr float kTurnHandle = 0.4F;

// --- Speed caps -----------------------------------------------------------------
// A car in a curve of radius R at speed v needs v * v / R of sideways
// acceleration. A calm driver keeps that under kLateralAccel. So a point's
// cap is sqrt(kLateralAccel * R), but never above the lane's speed limit and
// never below kMinCornerSpeed.
inline constexpr float kLateralAccel = 2.5F;   // m/s per second
inline constexpr float kMinCornerSpeed = 3.0F; // meters per second

// R is the radius of the circle through a point and the two points on the
// path this far before and after it.
inline constexpr float kCurveReach = 2.0F; // meters

// A turn path that turns more than kSharpTurnDegrees is also capped at
// kSharpTurnSpeed. A turn under kSharpTurnDegrees counts as "nearly straight" when
// pickNextEdge() picks a road.
inline constexpr float kSharpTurnDegrees = 30.0F;
inline constexpr float kSharpTurnSpeed = 7.0F; // meters per second

// --- Picking the next road ------------------------------------------------------
// The chance of each road out of a node is its weight over the sum of all
// the weights. So straight on is twice as likely as each turn.
inline constexpr std::size_t kStraightWeight = 2;
inline constexpr std::size_t kTurnWeight = 1;

// Where a lane's path starts and ends, in meters along the lane from its
// first point. When the lane is too short for its setbacks, both are the
// lane's middle, and the path is that one point.
struct LaneTrim {
    float start = 0.0F;
    float end = 0.0F;
};

// The lanes of a city, joined up at the road graph's nodes. It answers
// questions about the graph that every AI car asks again and again, so it
// works them out once, up front.
//
// It copies what it needs from the map. So the map may go away afterward.
class Routes {
public:
    // `lanes` must come from buildLanes() for this same map: one lane per
    // graph edge, in edge order. An edge whose lane is missing or broken
    // (fewer than 2 points, a point that is not finite, or no proper speed
    // limit) is left out: it has no path, it is not usable, and it does not
    // count as an arm of its nodes.
    Routes(const CityMap& map, std::vector<Lane> lanes);

    [[nodiscard]] std::span<const Lane> lanes() const { return lanes_; }
    [[nodiscard]] std::span<const RoadEdge> edges() const { return edges_; }

    // The edges that leave a node, in edge order. Empty for a bad index.
    [[nodiscard]] std::span<const std::size_t> outEdges(std::size_t node) const;

    // How far before a node every lane path stops, in meters. 0 for a bad index.
    [[nodiscard]] float setback(std::size_t node) const;

    // True when an AI car may drive this edge: its lane is open to AI cars,
    // and from it a car can keep driving forever with no U-turn. False for
    // a bad index. So the edge into a dead end is not usable, but the edge
    // out of it is: a car there can drive away.
    [[nodiscard]] bool usable(std::size_t edge) const;

    // The same road the other way: the edge from this edge's `to` node back
    // to its `from` node, along the same stretch of road. A one-way road has
    // none. Nor does a bad index.
    [[nodiscard]] std::optional<std::size_t> reverseOf(std::size_t edge) const;

    // Where the edge's lane path starts and ends. std::nullopt for an edge
    // that was left out, or a bad index.
    [[nodiscard]] std::optional<LaneTrim> trim(std::size_t edge) const;

private:
    // What Routes works out for each edge.
    struct EdgeFacts {
        bool hasLane = false; // the edge's lane is fine to drive on
        bool usable = false;
        std::optional<std::size_t> reverse;
        LaneTrim trim;
    };

    std::vector<Lane> lanes_;
    std::vector<RoadEdge> edges_;
    std::vector<EdgeFacts> facts_;                   // one per edge
    std::vector<std::vector<std::size_t>> outEdges_; // one list per node
    std::vector<float> setbacks_;                    // one per node
};

// The edge's lane, cut back to its trim. It has a point at least every
// kPathStep meters, and each point's cap is the lane's speed limit, or less
// in a curve. An edge that was left out, or a bad index, gives an empty path.
//
// A route joins paths end to start: a lane path, a turn path, the next lane
// path. Each joint point is in both paths. A route should keep the lower of
// its two caps, so the car slows down before the turn, not in it.
[[nodiscard]] std::vector<PathPoint> lanePath(const Routes& routes, std::size_t edge);

// The turn at a node, from the end of the in-edge's lane path to the start
// of the out-edge's. Its first point is the in-lane path's last point, and
// its last point is the out-lane path's first point.
//
// Its points are evenly spaced along the curve, at most kPathStep apart. The
// caps use the lower speed limit of the two lanes, and kSharpTurnSpeed for a
// turn of more than kSharpTurnDegrees.
//
// It gives an empty path when the out-edge does not start where the in-edge
// ends, when either edge was left out, or for a bad index. It does not check
// usable(): a test may ask for any turn.
[[nodiscard]] std::vector<PathPoint> turnPath(const Routes& routes, std::size_t inEdge,
                                              std::size_t outEdge);

// Picks the edge a car takes after `edge`, at the edge's `to` node. The
// candidates are the usable edges out of that node, except the reverse of
// `edge` (no U-turns). A nearly straight one has weight kStraightWeight,
// any other one kTurnWeight. `rng` makes the choice, so the same seed gives
// the same picks.
//
// It gives std::nullopt when there is no candidate, or for an edge that was
// left out or a bad index. Then the car has nowhere to go and should stop.
[[nodiscard]] std::optional<std::size_t> pickNextEdge(const Routes& routes, std::size_t edge,
                                                      Mulberry32& rng);

} // namespace haganav::core
