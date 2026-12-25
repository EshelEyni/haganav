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
#include "core/math.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/road_cover.hpp"

#include <array>
#include <cstddef>
#include <functional>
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
//
// Unlike a turn, a rounded corner is not checked against kMinTurnRadius: a
// lane has no other way to go. On a short segment it can be tight. In Rosh
// HaAyin, 11 usable lanes have one tighter than kMinTurnRadius. The speed
// cap slows a car down there, and the city drive test strands no car on them.
inline constexpr float kLaneCornerCut = 3.0F; // meters

// A lane shorter than its two setbacks plus this keeps only its middle point.
// It is a "one-point lane". Such a lane joins two nodes that are very close,
// such as the two halves of a junction, or two arms of a small roundabout.
// A car does not stop and turn at its point. Its turn from the lane before
// to the lane after drives through the lane on the way (see WayOn).
inline constexpr float kMinTrimmedLane = 1.0F; // meters

// The most one-point lanes in a row that one turn drives through.
inline constexpr std::size_t kMaxThroughLanes = 3;

// A turn through one-point lanes is one curve when that curve passes within
// this of each one-point lane's middle point, and never strays farther than
// this from the line through those points. Otherwise one curve would cut a
// corner off the roads, such as across a small roundabout's island. Then
// the turn is a chain of curves, through each middle point (see turnPath()).
//
// On the Rosh HaAyin roads, 1.5 m lost the exits of three small roundabouts:
// their one curve strayed too far, and their chain was too tight. Cars
// could then drive round those rings but never leave. 3 m let two turns
// cut more than 1 m off the roads. 2 m keeps every turn within 0.5 m of a
// road.
inline constexpr float kThroughGap = 2.0F; // meters

// On a roundabout or a junction, a turn's one curve can stray a little more
// than kThroughGap from the line through the middle points, and still stay
// on the asphalt. Its chain may then bend too tight for a car (see
// kMinChainRadius). Then the turn is the one curve after all, if two things
// hold. It strays no more than kWideThroughGap, so it still follows the
// lanes. And no point of it is more than kMaxTurnOffRoad outside every
// drivable road (see RoadCover), so it does not cut across an island or a
// block.
//
// In Rosh HaAyin, this brings back the exits of the Hotmei HaMegila and
// Moshe Dayan roundabouts, and all of Shmuel HaNavi street. Their one
// curves stray 2.0 to 2.6 m, and their chains bend at 0.9 to 3.5 m.
//
// The wider gap stops a worse shortcut. On a tiny roundabout, the one curve
// of a left turn can pass the island on the wrong side, against the traffic
// on the ring. Such a curve strays far from the lanes: about 10 m on a ring
// of 6.5 m. In Rosh HaAyin, 4 m loses no lane.
inline constexpr float kWideThroughGap = 4.0F; // meters
inline constexpr float kMaxTurnOffRoad = 0.5F; // meters

// --- Paths ----------------------------------------------------------------------

// The largest gap between two points of a lane path or a turn path.
inline constexpr float kPathStep = 1.0F; // meters

// A turn is a cubic Bezier curve, or a chain of them. Each curve's two inner
// control points sit this many times the distance between its two ends
// along the direction at each end.
inline constexpr float kTurnHandle = 0.4F;

// tightestRadius() looks at this many pieces of a curve.
inline constexpr int kRadiusSamples = 32;

// The radius of the tightest bend of the cubic Bezier curve with these four
// control points, in meters. It looks at kRadiusSamples + 1 evenly spaced
// points along the curve's t. It gives 0 when the curve stops or turns back
// on itself, and infinity for a straight line.
[[nodiscard]] float tightestRadius(const std::array<Vec2, 4>& controls);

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
//
// A car swings wide on a tight turn. In the Rosh HaAyin drive tests, a
// turn this tight takes a car up to 1.44 m off its lane. That is within
// kMaxLaneError (1.5 m). At 2.75 m it would still be 1.36 m, and 3 more
// lanes would be cut off.
inline constexpr float kMinTurnRadius = 2.5F; // meters

// Each curve of a chain (see kThroughGap) must not bend tighter than this.
// A chain is often a U-turn through a gap in a median: two tight bends in a
// row, with no straight bit between them where the car could get back on
// its line. In the Rosh HaAyin drive test, chains bent down to 2.5 m
// stranded 18 cars, and chains down to 3 m stranded 1. Chains down to 3.5 m
// stranded none. But three of them, which bend at 3.51 to 3.56 m, took cars
// up to 1.93 m off their lane, past kMaxLaneError (1.5 m). A car on each
// chain that bends at 4 m or more stays within 0.7 m of its lane.
inline constexpr float kMinChainRadius = 4.0F; // meters

// --- Keeping clear of buildings (#260) --------------------------------------------
// A lane runs a fixed distance from its road's middle. But in the map data, a
// building can reach into the road. In Rosh HaAyin, one corner pokes a meter
// into a 6.5 m street, right at a sharp bend. The lane there runs 7 cm from
// it, so every car on that lane scraped the building and got stuck. A lane
// path also rounds off a sharp corner (kLaneCornerCut). That cuts toward the
// inside of the bend, where a building often stands. And a car cuts a bend a
// little more than its path does.
//
// So a lane path and a turn path move sideways away from a solid that stops
// a car (a building, a garden wall or the city edge). At each point of the
// path, three boxes must be clear of every such solid:
// - the car's box on the path, facing along it, and
// - the car's box on the chord that cuts the bend there: the line between the
//   path's points kSolidChordReach before and after this one. The driver
//   steers by pure pursuit, and a car that aims kMinLookAhead ahead drives
//   about that chord through a bend, and
// - the car's box on the path, facing the way the path ran kNoseLag before.
//   A car's nose comes round later than the path does. A car that came out of
//   a turn was right on its path, and still caught a building with its front
//   corner, because its nose was 16 degrees behind (#289).
// All three boxes are kSolidClearance bigger than the car on every side.
// Where one of them touches a solid, the path moves to the side by the
// smallest step of kSolidPushStep that clears them all, up to kMaxSolidPush.
// Where no step clears them, the path stays where it is: the road there is
// too narrow, and moving the path would not help.
//
// A path stays on its street. With the roads given (RoadCover), no point
// moves to where its car would stick out over the curb, onto the sidewalk or
// through a garden wall. So it mostly moves toward the middle of the street.
// If that takes it too close to the oncoming lane, the stretch gets a tight
// zone, where the cars take turns (see kTightLaneGap in junctions.hpp).
//
// The path slides over to its new line and back again. It keeps each shift
// for kSolidPushHold on both sides of the point that needs it, so a bend
// moves out evenly and does not get sharper. It moves sideways no more than
// kSolidPushSlope meters per meter along.
//
// --- The ends of a path (#289) ---
// Paths join end to start, so the end of a path can only move together with
// every other path that meets it there. Before #289, no end ever moved. In
// Rosh HaAyin, a car on 24 lane paths and 32 turn paths then touched a
// building or a wall, nearly always just beside such an end. AI cars got
// caught on the corner, and some stood there for ten minutes.
//
// Now Routes works out one shift for each end of a lane (LaneTrim), from what
// the lane path and all the turns there need. The lane path and the turns
// all use the moved end, so they still meet. In Rosh HaAyin, 69 of the ends
// move, by up to 3 m, and no path that a car drives touches a solid.
inline constexpr float kSolidClearance = 0.3F;                  // meters, on every side of the car
inline constexpr float kSolidChordReach = kMinLookAhead / 2.0F; // meters
inline constexpr float kNoseLag = 2.0F;                         // meters
inline constexpr float kSolidPushStep = 0.1F;                   // meters
inline constexpr float kSolidPushHold = 4.0F;                   // meters
inline constexpr float kSolidPushSlope = 0.2F;                  // meters sideways per meter along
// In Rosh HaAyin, the widest shift that a path needs is 3.4 m, where a
// building covers half of a 6.5 m street. With 2 m, five paths could not get
// clear, and cars got caught there.
inline constexpr float kMaxSolidPush = 3.5F; // meters

// A test the traffic passes in: true if a car's box touches a solid that
// stops a car. An empty test means "no solids", and no path moves.
using CarSolidTest = std::function<bool(const TurnedBox& box)>;

// How far the two ends of a line move to the side, in meters: + is left.
struct EndShifts {
    float start = 0.0F;
    float end = 0.0F;
};

// The line, moved sideways away from the solids that `touchesSolid` finds
// (see the numbers above). It keeps every point, in the same order, and
// moves each one only to its side. Its first and last points move by `ends`,
// so by default they stay exactly where they are. A line with fewer than 2
// points, or an empty test, comes back as it is. With `roads`, no point moves
// off the street.
[[nodiscard]] std::vector<Vec2> clearOfSolids(std::span<const Vec2> line,
                                              const CarSolidTest& touchesSolid, EndShifts ends = {},
                                              const RoadCover* roads = nullptr);

// --- Picking the next road ------------------------------------------------------
// The chance of each road out of a node is its weight over the sum of all
// the weights. So straight on is twice as likely as each turn.
inline constexpr std::size_t kStraightWeight = 2;
inline constexpr std::size_t kTurnWeight = 1;

// A way on from an edge: the next lane the car turns into, and the one-point
// lanes it drives through on the way there. The turn between them is
// turnPath(routes, edge, to, through).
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
    // How far each end moves to the left of its lane, to keep clear of the
    // solids (see "The ends of a path" above). Below zero is to the right.
    float startShift = 0.0F;
    float endShift = 0.0F;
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
    //
    // The lanes' ends, lanePath() and turnPath() keep clear of the solids
    // that `touchesSolid` finds (see clearOfSolids()). Routes keeps the test
    // and calls it later, so whatever the test reads must outlive the Routes.
    // With no test, the paths keep to their lanes.
    Routes(const CityMap& map, std::vector<Lane> lanes, CarSolidTest touchesSolid = {});

    [[nodiscard]] std::span<const Lane> lanes() const { return lanes_; }
    [[nodiscard]] std::span<const RoadEdge> edges() const { return edges_; }
    // The map's drivable road surfaces. turnPath() checks a turn against them.
    [[nodiscard]] const RoadCover& cover() const { return cover_; }
    // The solid test that lanePath() and turnPath() keep clear of.
    [[nodiscard]] const CarSolidTest& solidTest() const { return touchesSolid_; }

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
    // before. And its turn (see turnPath()) never bends tighter than
    // kMinTurnRadius, or kMinChainRadius for a chain. Each lane is the `to`
    // of one way at most. When two ways lead to the same lane, the one
    // through the fewest one-point lanes stays (the first one found, if
    // they tie). Some ways may go to an edge that is not usable. Empty for
    // an edge that was left out, or a bad index.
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

    // Works out facts_[e].waysOn for every edge, from the lanes and the trims.
    void findWays();

    // Moves the lanes' ends clear of the solids (see "The ends of a path"
    // above): it sets the shifts of every trim. It needs the ways on, for
    // the turns. True if any end moved.
    bool moveEnds();
    // True if AI cars drive the edge's lane path, and it is more than one point.
    [[nodiscard]] bool hasAiPath(std::size_t edge) const;
    // What the paths at one end of a lane want. routes.cpp defines it: only
    // the functions here use it.
    struct EndWants;
    // Adds what the turn from the lane of edge `from` along `way` still wants
    // of the two ends it joins: the `end` of that lane, and the `start` of
    // the next one.
    void addTurnWants(std::size_t from, const WayOn& way, EndWants& end, EndWants& start) const;
    // Moves the start and the end of each edge's lane path by what is wanted.
    // True if any of them moved.
    bool applyWants(std::span<const EndWants> starts, std::span<const EndWants> ends);

    std::vector<Lane> lanes_;
    std::vector<RoadEdge> edges_;
    RoadCover cover_;
    CarSolidTest touchesSolid_;
    std::vector<EdgeFacts> facts_;                   // one per edge
    std::vector<std::vector<std::size_t>> outEdges_; // one list per node
    std::vector<float> setbacks_;                    // one per node
};

// The edge's lane, cut back to its trim. It has a point at least every
// kPathStep meters, and each point's cap is the lane's speed limit, or less
// in a curve. It keeps clear of the routes' solids (clearOfSolids()), so it
// may run a little to the side of its lane. An edge that was left out, or a
// bad index, gives an empty path.
//
// A route joins paths end to start: a lane path, a turn path, the next lane
// path. Each joint point is in both paths. A route should keep the lower of
// its two caps, so the car slows down before the turn, not in it.
[[nodiscard]] std::vector<PathPoint> lanePath(const Routes& routes, std::size_t edge);

// The turn at a node, from the end of the in-edge's lane path to the start
// of the out-edge's. Its first point is the in-lane path's last point, and
// its last point is the out-lane path's first point. `through` lists the
// one-point lanes between the two, in driving order (see WayOn).
//
// With no one-point lanes, the turn is one curve. With some, it is one curve
// when that curve stays near their middle points (see kThroughGap).
// Otherwise it is a chain of curves that passes through each middle point.
// At a middle point, the chain runs from the point before toward the point
// after, so it has no kink and no hook. A chain that bends tighter than
// kMinChainRadius is the one curve after all, if that curve stays near
// enough and on the roads (see kWideThroughGap).
//
// Its points are evenly spaced along the curve, at most kPathStep apart,
// before the curve moves clear of the routes' solids (clearOfSolids()). The
// caps use the lowest speed limit of the lanes, and kSharpTurnSpeed for a
// turn of more than kSharpTurnDegrees.
//
// It gives an empty path when an edge does not start where the edge before
// it ends, when a `through` edge is not a one-point lane, when any edge was
// left out, or for a bad index. It does not check usable() or waysOn(): a
// test may ask for any turn.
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
