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
// - pickWayOn(): which road the car takes at the next node.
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

// A road can bend sharply between two nodes, too. A lane path rounds off
// each corner sharper than kSharpTurnDegrees with a turn curve. The curve
// starts this far before the corner and ends this far after it, or less on
// a short segment.
inline constexpr float kLaneCornerCut = 3.0F; // meters

// A lane shorter than its two setbacks plus this keeps only its middle point.
// It is a "one-point lane". Such a lane joins two nodes that are very close,
// such as the two halves of a junction. A car does not stop and turn at its
// point. It drives through the lane on one curve, from the lane before it to
// the lane after it (see WayOn).
inline constexpr float kMinTrimmedLane = 1.0F; // meters

// The most one-point lanes in a row that one turn drives through.
inline constexpr std::size_t kMaxThroughLanes = 3;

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
// pickWayOn() picks a road.
inline constexpr float kSharpTurnDegrees = 30.0F;
inline constexpr float kSharpTurnSpeed = 7.0F; // meters per second

// A turn whose curve bends tighter than this anywhere is too tight for an
// AI car, so no car takes it. The car's own tightest circle has a radius of
// about 3.7 m. The driver cuts a corner a little, so a car can still follow
// a short bend that is a bit tighter. But on the Rosh HaAyin roads, a turn
// tighter than this made most cars that took it run off their path.
inline constexpr float kMinTurnRadius = 2.5F; // meters

// --- Picking the next road ------------------------------------------------------
// The chance of each road out of a node is its weight over the sum of all
// the weights. So straight on is twice as likely as each turn.
inline constexpr std::size_t kStraightWeight = 2;
inline constexpr std::size_t kTurnWeight = 1;

// A way on from an edge: the next lane the car turns into, and the one-point
// lanes it drives through on the way there.
struct WayOn {
    std::size_t to = 0; // the edge of the next lane. Its lane path has 2 or more points.
    std::vector<std::size_t> through; // one-point lanes, in driving order. Often none.
};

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
    // and from it a car can keep driving forever, with no U-turn and no
    // turn too tight to drive. False for a bad index. So the edge into a
    // dead end is not usable, but the edge out of it is: a car there can
    // drive away.
    [[nodiscard]] bool usable(std::size_t edge) const;

    // The ways on from the end of this edge. A way goes into an edge out of
    // the edge's `to` node, or through one-point lanes (at most
    // kMaxThroughLanes, each open to AI cars) to a lane with a real path.
    // No step of it is a U-turn: it never takes the reverse of the edge
    // before. And its curve (see turnPath()) never bends tighter than
    // kMinTurnRadius. Some ways may go to an edge that is not usable. Empty
    // for an edge that was left out, or a bad index.
    [[nodiscard]] std::span<const WayOn> waysOn(std::size_t edge) const;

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
        std::vector<WayOn> waysOn;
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
// its last point is the out-lane path's first point. `through` lists the
// one-point lanes between the two, in driving order (see WayOn). The curve
// goes straight from the in-lane to the out-lane. It does not stop at their
// points.
//
// Its points are evenly spaced along the curve, at most kPathStep apart. The
// caps use the lowest speed limit of the lanes, and kSharpTurnSpeed for a
// turn of more than kSharpTurnDegrees.
//
// It gives an empty path when an edge does not start where the edge before
// it ends, when any edge was left out, or for a bad index. It does not check
// usable() or waysOn(): a test may ask for any turn.
[[nodiscard]] std::vector<PathPoint> turnPath(const Routes& routes, std::size_t inEdge,
                                              std::size_t outEdge,
                                              std::span<const std::size_t> through = {});

// Picks the way a car takes after `edge`. The candidates are the ways on
// from `edge` (see Routes::waysOn()) into a usable edge. A nearly straight
// one has weight kStraightWeight, any other one kTurnWeight. `rng` makes the
// choice, so the same seed gives the same picks.
//
// It gives std::nullopt when there is no candidate, or for an edge that was
// left out or a bad index. Then the car has nowhere to go and should stop.
[[nodiscard]] std::optional<WayOn> pickWayOn(const Routes& routes, std::size_t edge,
                                             Mulberry32& rng);

} // namespace haganav::core
