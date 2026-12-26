#pragma once

// Right of way at junctions (#199). There are no traffic lights. AI cars
// take turns at junctions by give-way rules. The same rules hold at every
// junction and at every roundabout node.
//
// --- Zones ---
// Each junction node has a zone: a circle around the node. A junction node
// is a node where AI cars come in or go out on 3 or more arms. An arm is a
// stretch of road between two nodes, with its lanes both ways. Two stretches
// that lead to the same next node are two arms (#286). The circle's
// radius is the node's setback (routes.hpp) plus kZoneMargin. Where a zebra
// crossing lies farther out, the circle reaches past the zebra instead.
// Each car stops kStopLineGap before the circle's edge: at its "stop line".
// So a car that waits never stands on a zebra, and people can cross in
// front of it. The gap also keeps it clear of a car that comes out of a
// turn beside it (see kStopLineGap).
//
// --- Narrow bends (#255) ---
// A sharp bend of a narrow two-way street gets a zone too, a "bend zone"
// (see kBendZoneDegrees). Two cars that meet there cannot pass each other.
// The same rules make them take turns, as at a junction.
//
// --- Tight stretches (#275) ---
// Where a lane moved away from a wall, it can run so close to the oncoming
// lane that two cars cannot pass. That stretch gets a zone too, a "tight
// zone" (see kTightLaneGap).
//
// --- Streets that cross on a bridge (#318) ---
// The city is flat, so a bridge is only a place where two streets cross with
// no junction. The cars take turns there too. The spot gets a tight zone
// (see "Streets that cross on a bridge" below).
//
// --- Groups ---
// Two junctions can lie so close that a car has no room to wait between
// them, such as the two halves of a junction on a divided road, or two
// nodes of a small roundabout. So a car asks for the next zone together
// with every zone that follows it closely (see kChainRoom). That is its
// "group". It stops at the first zone's stop line, and it goes only when
// every zone of the group lets it in. A group can be longer than the car's
// path window (agent.hpp). So a car that is about to ask first grows its
// window until it sees where its group ends (see kMaxGroupAhead).
//
// A car is "near" a later zone of its group once it would ask there if that
// zone came first, or once it is kMainRoadSeconds from that zone's line
// (see nearZone()). Before that, a committed car is still on its way to
// that zone, like a main-road car that is far off (rule 3). So another car
// may go in before it, and the committed car follows it there (the gap rule,
// gap.hpp). On a roundabout, a car that has just come in is far from the
// exits on the other side. The cars at those entries need not wait for it.
//
// But "far" alone does not say who is there first (#276). Both cars could
// get there at the same time, and neither one stops for these rules any
// more. The asking car can be far from the zone too, with other zones of its
// group in between. Or it waits right at the zone, but it turns slowly, and
// the committed car comes fast on a main road. So the rules compare times:
// the asking car goes only if it gets there clearly first (see
// clearlyFirst()).
// This has a cost. A committed car can stand for a while, such as in a queue
// on a roundabout. It may drive off at any moment. So a car at the next
// entry, up to about 20 m ahead of it, waits for as long as it stands,
// unless the committed car stands because of it (see "Queues" below).
//
// A car that asks keeps its place in the line (rule 4) of every zone of
// its group, near or far. So first come, first served still holds there.
//
// --- Tracks and conflicts ---
// A car's "track" in a zone is the line its center follows through that
// zone, along its path window (agent.hpp). It starts half a car before the
// zone's edge and ends half a car past the zone's far edge. So it covers
// every spot where a part of the car is in the zone. Two cars "conflict"
// in a zone when their tracks there come closer than kConflictGap: if both
// drove at once, they could touch. A car on a detour needs more room
// (kDetourConflictGap). Two cars that came in on the same lane
// never conflict. They follow each other through, and the gap rule
// (gap.hpp) keeps them apart.
//
// --- The rules ---
// A car "asks" to enter once its stop line is within its braking distance
// plus kAskMargin. It may enter when all of these hold:
// 1. No car in the zone conflicts with it. A committed car that is already
//    ahead of it on its way, on the same lane, does not count. The asking
//    car only follows that car, and the gap rule keeps it behind (see
//    aheadOnTrack()). This happens at a merge, such as where a roundabout's
//    entry meets the ring. Once the car on the ring is past the merge, the
//    car at the entry need not wait until it has left the whole zone.
//    A committed car that is still far from the zone does not count
//    either, if the asking car gets there clearly first (see "Groups").
//    The same holds the other way round. A push can leave the asking car
//    in the zone, ahead of another car on that car's way. That car only
//    follows the asking car, so it does not count either (#265).
//    A committed car also does not count if its queue waits for the asking
//    car, and the asking car can drive past it (see "Queues" below).
// 2. Its way has room: no car slower than kExitCrawlSpeed and no person who
//    stays there is on its way through the group, or in the first
//    kExitRoom meters past it. Otherwise it could stop in the junction, in
//    someone else's way. A person "stays" on the way if they will still be
//    on it kWayPersonSeconds from now (see personLater()). A person who
//    walks across will be gone by the time the car gets there. The way
//    starts at the zone's edge. A car that a push left past that edge has
//    only the way ahead of its front bumper left (#265).
//    Where cars have no room to pass, it also needs room to wait past its
//    group (see "Room to wait" below).
// 3. Main roads first. A car on a minor arm (its road ranks below the
//    zone's biggest road, as for the painted stop lines in
//    street_details.hpp) must first stand still at its stop line for
//    kMinorStopSteps. And no car on a top-rank arm that conflicts with it
//    may be within kMainRoadSeconds of its own stop line.
// 4. First come, first served. No car ahead of it in the line conflicts
//    with it. The line puts the cars on top-rank arms first, then the car
//    that began to ask first, then the lower car index. A car ahead whose
//    own way is full (rule 2) cannot go yet, so it does not hold up the
//    cars behind it.
// Otherwise it stops at its stop line.
//
// A car that may enter and can no longer stop before its stop line at
// kComfortBrake "commits". A committed car never stops for these rules
// again until it has left its group. Only the gap rule can stop it there.
//
// --- Queues ---
// A car does not wait for a car whose queue cannot move before it does.
// Take three cars. Car B asks at a junction. Car A asks there too, a little
// later. Car C has committed, but A stands on its way. So A waits for B
// (rule 4), and C waits for A (the gap rule). If B waited for C as well
// (rule 1), the three would stand in a circle for good.
//
// So rule 1 follows C's queue, from each car to the one that it waits for
// (ZoneCar::waitsFor). The walk comes to A. A needs the rules to let it in,
// and they do not do that while B is in its way. So C cannot move before B
// does, and C does not hold B. C does not hold A either: it waits for A
// itself.
//
// The walk must end at a car that the rules hold. A car that drives, a
// person, a parked car, the player's car or a stranded car may go at any
// moment. Then the queue behind it moves, too. So behind one of those, a
// committed car counts, as always.
//
// The car that goes first must also leave C behind for good. So C still
// counts in two cases:
// - The car could not drive past C. C may stand in front of it, nose to nose
//   or at an angle. So the car's way must keep kDetourConflictGap from the
//   spot where C stands.
// - The ways of the two cars split and meet again at a later zone of their
//   groups. Then C could overtake the car, and meet it there.
// In both cases the cars may stand for good. That is better than a crash.
//
// --- Room to wait ---
// Take two narrow bends on one street, with room for one car between them.
// Two cars follow each other through the first bend. The first one has to
// wait at the second bend, for a car that comes the other way. The second
// one stops behind it, still in the first bend. If the same happens from
// the other side, the four cars wait for each other for good.
//
// So a car goes into a bend zone or a tight zone only if it can come out of
// it again. Every car ahead of it may have to wait at the next zone. Behind
// them all, there must be room for this car between its group and the next
// zone (see roomToWait()). Otherwise it waits at its own stop line, as if a
// car stood on its way out (rule 2). A car ahead that has committed to the
// next zone drives on, so it needs no room.
//
// This counts the cars. So it holds for a long gap as well as a short one,
// and for any number of cars. A gap with no room for one car makes a group
// instead. A car looks for the next zone up to about kMaxGroupAhead ahead.
//
// --- The watchdog ---
// Main roads first could keep a minor car waiting forever on a busy road.
// So a minor car that has asked for kJunctionWatchdogSteps stops giving way
// as a minor car: it skips rule 3, and it takes its place in the line by
// when it began to ask. Rules 1, 2 and 4 still hold. So it never drives
// into a car, and it never stops in a junction with nowhere to go.
//
// --- Why the cars do not lock up ---
// Rule 4 never makes two cars wait for each other: the line is one fixed
// order, and a car only waits for cars ahead of it. Rule 1 waits for
// committed cars. They never wait for these rules, but they can stand
// behind a car that does. "Queues" above ends most of those circles. Rule 1
// skips some more committed cars (far ones, and ones ahead on the lane),
// but skipping only takes waits away. Rule 3 waits for a main-road car that
// is coming. It soon asks, and it is then ahead of every minor car in the
// line. What is left is rule 2, a full exit, which only clears when the cars
// ahead drive on.
// Where cars have no room to pass, those cars wait past the zone, so a car
// that comes the other way can still get out ("Room to wait" above). That
// does not hold for two plain junctions close together on a narrow street.
// Cars can still lock up there (#300).
// A car that stands still for good never drives on. So a car that rule 2
// holds for such a car drives around it, in its turn (#246, see
// kDetourTurnLine in traffic.hpp).
//
// In a group, a car takes its place in the line of each zone. The lines
// all use the same order, except that a car can be minor at one zone and
// not at the next. Two such cars could each wait for the other. The
// watchdog ends that: after kJunctionWatchdogSteps neither one gives way
// as a minor car any more, and the lines agree again.
//
// This is pure logic with no raylib and no Box2D.

#include "core/car.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- Zones ----------------------------------------------------------------------

// A zone's circle reaches this far past the node's setback.
inline constexpr float kZoneMargin = 2.0F; // meters

// Where a zebra crossing lies farther out, the circle reaches past the
// zebra's far edge by this much. street_details.cpp paints the stop line
// there.
inline constexpr float kZoneZebraGap = 1.0F; // meters

// A car waits this far before the zone's edge. The driver cuts into a turn
// a little, and it swings out a little as it leaves the turn. On a narrow
// street the lane out of a junction runs 2.25 m from the lane into it, so
// two cars side by side have only 0.45 m between them. A car that waits
// this far back is beside a car that left the zone a few meters ago, and
// that car is nearly back on its line by then. With 3 m, a car leaving a
// right turn came within 3 to 5 cm of the waiting car. With 4 m, no two
// cars came closer than 8 cm in 3600-step runs from 22 starts.
inline constexpr float kStopLineGap = 4.0F; // meters

// --- Narrow bends ---------------------------------------------------------------
// On a narrow two-way street, parked cars take one side. The two lanes then
// lie only 2.25 m apart, so two cars that pass each other have 0.45 m of
// room. That is enough on a straight, but not at a sharp bend. There the car
// on the inner lane swings its outer corners out into the other lane, and the
// car on the outer lane cuts the corner toward the inner lane. On a winding
// street in Rosh HaAyin, two cars that met at a bend touched (#255).
//
// So a bend gets a bend zone, if its lane and the lane the other way lie
// closer than kConflictGap. Its zone reaches kBendZoneRadius around the
// corners of the bend, halfway between the two lanes. A car's track there
// conflicts with the track the other way, so the rules let only one way
// through at a time. A car waits at its stop line while a car comes through
// the bend the other way, as a driver does at a bend of a narrow street.
// Cars on the same lane follow each other through, as at a junction.
//
// What is a bend? One sharp corner of a lane's line (Lane::points) is one.
// But a map often draws a bend as many small corners, a few meters apart.
// No single corner is sharp, and yet four of them turn the street 60 degrees.
// Two cars crashed at a bend like that (#274). So a bend is a run of corners.
// - Add up the turns of the run. The turns have a sign: a turn to the left
//   takes back a turn to the right. A line that only wobbles is no bend.
// - Take off kBendEasyTurn for each meter from the first corner of the run
//   to the last one. A car can follow a wide curve closely all the way
//   round, and two cars pass each other there without trouble.
// - It is a bend if more than kBendZoneDegrees are left. For one corner
//   alone, nothing is taken off.
// Two bends of one street whose zones would overlap get one zone. That
// matters where a street turns one way and then the other, an S-bend.
// Between its two halves, a car swings wide from the first one and is not
// back on its line yet. If each half had its own zone, a car would wait
// right there. So the zone of a long bend is not a circle. It runs along a
// line, JunctionZone::line, as the zone of a tight stretch does (see below).
// A bend at a node can still overlap a bend farther along the street. Those
// two zones make one group, so no car waits between them either.
//
// A bend can also run through a node with only two arms, where one edge ends
// and the next one begins. The node is then one more corner of the run. The
// zone belongs to that node, and it reaches into both lanes. It leaves out
// the corners of a street that is wide enough to pass. A bend that runs
// through two such nodes can still be missed.
//
// The node gets no bend zone if the turn is too tight for a car in one
// direction, as at the corner of a small block. Then no two cars meet there.
//
// A bend zone sits in the same list as the junction zones. So everything
// that keeps away from a junction zone keeps away from a bend zone too:
// - No new AI car appears within kStopLineGap plus half a car of the zone,
//   14.2 m from the bend's corners (see Traffic::spawn()).
// - A detour that runs within half a car of the zone, 10.2 m from the bend's
//   corners, must take its turn there (#246). That holds for a detour round
//   a still car, and for one that brings a stranded car back to its lane.
//   The car waits where it stands, asks with the track of its detour, and
//   drives only once the rules let it in (see kDetourTurnLine in
//   traffic.hpp).
// - Rule 2 holds a car at its stop line while any car slower than
//   kExitCrawlSpeed stands on its way through the bend, or up to kExitRoom
//   past it. A parked car or a car the player left counts too. If that car
//   stands still for good, the held car drives around it, through the zone,
//   in its turn.
// So a car that stands still for good near a narrow bend no longer closes
// that lane: the cars behind it take turns to drive round it.
//
// A corner inside a junction zone, or inside the zone of a bend at a node,
// gets no bend zone of its own: that zone already makes the cars take turns.
//
// Why 15 degrees: a car that steers round a bend is a few degrees off its
// line for a moment. At 6 degrees, the front corner of a 4.4 m car sits
// 2.2 m * sin(6 degrees), about 0.23 m, to the side. That is half the
// 0.45 m of room, so two such cars touch.
//
// Both numbers were measured in Rosh HaAyin (#274): 326 runs, and how far
// the cars reached past the middle of the narrow streets. Where a street
// turned 15 to 30 degrees over 12 m in a smooth curve, two cars lost all of
// their room in less than 1% of the cases. At one corner of 15 to 20
// degrees, it was 5 to 7%. So the length of a bend must count, too. These
// two numbers catch nearly every spot where cars usually lose their room,
// and the zones cover 12% of the lanes. With 15 degrees over any 12 m, it
// was 14%, and one smooth curve got a zone of 120 m.
inline constexpr float kBendZoneDegrees = 15.0F;
inline constexpr float kBendEasyTurn = 2.0F; // degrees per meter of the bend
// A car that leaves a sharp bend is still off its line for a while. It
// cannot turn as tightly as a 90 degree corner of its path asks, so it runs
// wide and then swings back. In a test, a car that turned right at such a
// corner was still 0.4 m off its line 8 m past it. A car that waits stands
// kStopLineGap before the zone. So with 8 m, its front bumper is 12 m from
// the bend, where the car that comes out is back on its line.
inline constexpr float kBendZoneRadius = 8.0F; // meters

// --- Tight stretches (#275) -------------------------------------------------------
// A lane path moves away from a building or a wall (clearOfSolids() in
// routes.hpp), and that can take it toward the oncoming lane. In Rosh
// HaAyin, about 40 pairs of lanes come closer than 1.8 m to each other that
// way. At the worst places, the two lanes run on the same line. A car is
// 1.8 m wide, so two cars that meet there touch. The lane cannot move back:
// the wall is there. So the cars must take turns, as drivers do where a
// street is only wide enough for one.
//
// A lane path is "tight" at each point that lies closer than kTightLaneGap
// to the path of the lane the other way. buildLanes() keeps the two lanes of
// a street of Rosh HaAyin at least 2.25 m apart. So only a lane that moved
// is tight, or a turn that cuts a corner.
//
// Each tight stretch gets one zone, a "tight zone". A stretch can be long:
// a wall may run along a street for 60 m. A circle that big would reach
// over the streets next to it. So a tight zone is not a circle: it reaches
// kTightZoneRadius around a line, JunctionZone::line, that runs along the
// middle of the two lanes. It sits in the same list as the other zones, so
// the same rules hold there, and the same things keep away from it (see
// "Narrow bends" above), with the line in the place of the bend's center.
//
// - Two stretches closer than kTightMerge get one zone. A car has no room to
//   wait between them.
// - A narrow bend beside a tight stretch, or inside one, gets no zone of its
//   own. The stretch's line reaches on past the bend, so that one zone covers
//   both.
// - A turn at a node with only two arms can be tight, too. Then the node
//   gets a zone, a circle of at least kBendZoneRadius around it. So does
//   every node that the turn drives past on its way through one-point lanes.
// - A tight spot inside a junction zone needs nothing: the cars take turns
//   there already.
//
// One rule is stricter at a tight zone and at a bend zone. At a junction, a
// committed car that is still far does not hold a car that gets there
// clearly first (see "Groups" above). That car goes in first, and the
// committed car follows it. That does not work on a street with no room to
// pass: a car that comes the other way would meet the committed car head-on,
// with nowhere to go. So a committed car counts at every tight zone and bend
// zone of its group from the moment it commits, and clearlyFirst() is never
// asked there (see JunctionZone::noPassing() and ZoneCar::near).
inline constexpr float kTightLaneGap = 2.2F; // meters
// A car waits kStopLineGap before the zone. So its front bumper is 9 m from
// the tight stretch, on a part of its lane that keeps the usual gap. A lane
// slides over to the side gently (kSolidPushSlope in routes.hpp), so the car
// that comes out is not far off its line, as it is after a sharp bend. That
// is why this can be less than kBendZoneRadius. It should be short: while
// one car is in the zone, every car that comes the other way waits.
inline constexpr float kTightZoneRadius = 5.0F; // meters

// --- Streets that cross on a bridge (#318) ----------------------------------------
// In OpenStreetMap, a bridge and the street under it share no node. The game
// has no heights, so the two streets lie on one flat plane, and their lanes
// cross right in the middle of the street. The gap rule cannot help there.
// It looks along a car's own path, and the other car comes from the side.
// In a run, two cars saw each other 0.1 m before they hit, at 13 m/s.
//
// So wherever the paths of two lanes cross, and their edges share no node,
// the stretch where they lie closer than kTightLaneGap gets a tight zone.
// - It is a tight zone and not one of a new kind, because it needs the same
//   strict rule: a committed car counts from the moment it commits. Cars
//   cross here at full speed. A car that goes in "well before" a committed
//   car could still be in its way when that car comes.
// - No arm is minor. Nobody stops at a bridge in real life, so a car stops
//   only if another one comes. First come, first served (rule 4).
// - Each pair of lanes gets its own zone. A street of two lanes over another
//   one makes four zones, a few meters apart. They make one group.
// - The zone also belongs to the lane the other way, if that lane runs
//   through it. A car on a detour swings out toward that lane. It may only
//   do that near a zone that it asks for (see Traffic::clearDetour()).
// - Two lanes that share a node meet there, and that is the business of the
//   node's own zone.
// Only lanes count, not turns: a bridge that ends right above another street
// can be missed.

// The area around one junction node, a narrow bend or a tight stretch.
struct JunctionZone {
    Vec2 center;         // the node, or the middle of the bend or the stretch
    float radius = 0.0F; // meters
    // The rank (streetStyle()) of the biggest road whose lane leads into the
    // zone. A car that comes in on a lower rank is on a minor arm.
    int topRank = 0;
    bool tight = false; // the zone of a tight stretch (kTightLaneGap)
    bool bend = false;  // the zone of a narrow bend (kBendZoneDegrees)
    // The zone of a tight stretch, or of a bend with more than one corner,
    // reaches `radius` around this line. Empty for every other zone: a
    // circle around the center.
    std::vector<Vec2> line;

    // True where two cars that come from the two ends have no room to pass
    // each other.
    [[nodiscard]] bool noPassing() const { return tight || bend; }
};

// The junction zones of a city, its bend zones and its tight zones.
class JunctionZones {
public:
    // Finds the junction nodes from the lanes in `routes`: an arm counts if
    // its lane is fit to drive (Routes::trim()) and open to AI cars. The
    // zebra crossings come from layoutCrossings(), the same code that paints
    // them. Then it finds the narrow bends of the lanes that AI cars drive
    // both ways (see kBendZoneDegrees), and the stretches where their paths
    // come too close (see kTightLaneGap). It copies what it needs, so the
    // map may go away afterward.
    JunctionZones(const CityMap& map, const Routes& routes);

    // Every zone: first the ones at nodes, then the ones inside lanes.
    [[nodiscard]] std::span<const JunctionZone> zones() const { return zones_; }

    // The zone of a junction node, or of a node where a narrow street bends
    // (see kBendZoneDegrees) or a turn is tight (see kTightLaneGap).
    // std::nullopt for any other node, and for a bad index.
    [[nodiscard]] std::optional<std::size_t> zoneOf(std::size_t node) const;

    // The bend zones and tight zones inside an edge's lane, in driving
    // order. The edge the other way has the same zones, in the other order.
    // Only a zone where two streets cross on a bridge can be missing there.
    // A zone at the lane's end node is not here: zoneOf() gives it. Empty
    // for a bad index.
    [[nodiscard]] std::span<const std::size_t> bendsOf(std::size_t edge) const;

    // The rank of the edge's road (streetStyle()), or 0 for a bad index.
    [[nodiscard]] int rankOf(std::size_t edge) const;

    // True if `p` is inside a zone, or less than `margin` meters from its
    // edge. New AI cars never appear near a zone (see Traffic::spawn()).
    [[nodiscard]] bool contains(Vec2 p, float margin = 0.0F) const;

    // Every zone that has `p` inside it, or less than `margin` meters from
    // its edge. Each zone comes once, in index order. A detour checks which
    // zones its way runs into (see Traffic::clearDetour()).
    [[nodiscard]] std::vector<std::size_t> zonesAt(Vec2 p, float margin = 0.0F) const;

private:
    // Marks a node that has no zone.
    static constexpr std::size_t kNoZone = std::numeric_limits<std::size_t>::max();

    // Gives a zone to each node without one where a turn is tight.
    void addTightTurns(const CityMap& map, const Routes& routes);
    // Gives the lane of edge `e` and the lane the other way their tight
    // zones and their bend zones. `bends` are the lane's narrow bends, in
    // driving order. Each one holds the points halfway between the two lanes
    // at its corners.
    void addLaneZones(const Routes& routes, std::size_t e,
                      std::span<const std::vector<Vec2>> bends);
    // Gives a tight zone to each spot where two lanes cross and share no
    // node (see "Streets that cross on a bridge").
    void addBridgeZones(const CityMap& map, const Routes& routes);
    // Adds a zone to the ones inside the edge's lane (bendsOf()), in driving
    // order, if the lane's path runs through it.
    void fileOnLane(const Routes& routes, std::size_t edge, std::size_t zone);

    std::vector<JunctionZone> zones_;
    std::vector<std::size_t> zoneOfNode_;               // one per node, kNoZone if none
    std::vector<int> edgeRanks_;                        // one per edge
    std::vector<std::vector<std::size_t>> bendsOfEdge_; // one list per edge
    // Every zone, filed in grid cells for contains(). Each cell lists every
    // zone whose box reaches into it.
    GridIndex<std::vector<std::size_t>> zoneGrid_;
};

// --- Where a path meets a zone ------------------------------------------------------

// Where a path runs through a zone, in meters along the path.
struct ZoneCrossing {
    float in = 0.0F;  // where the path enters the zone: the zone's edge
    float out = 0.0F; // where it leaves the zone again
};

// The first stretch of the path inside the zone that ends past `from`
// meters along it. `stations` are the path's stations (pathStations()). A
// path that is inside at its first point enters there. A path that is
// still inside at its end leaves there. std::nullopt when the path does not
// enter the zone past `from`, or when the inputs do not match.
[[nodiscard]] std::optional<ZoneCrossing> crossZone(const JunctionZone& zone,
                                                    std::span<const PathPoint> path,
                                                    std::span<const float> stations, float from);

// One zone on a car's way: a junction zone, a bend zone or a tight zone.
struct ZonePass {
    std::size_t zone = 0;
    ZoneCrossing crossing;
    // The lane the car comes in on: the last edge before the zone's node on
    // the car's route, or the edge whose lane has the zone. std::nullopt
    // when that edge is behind the car's window, as for a car that is
    // already in a junction zone.
    std::optional<std::size_t> fromEdge;
};

// The zones on the agent's route, in driving order, from the first one that
// the car has not left yet: its rear bumper, `rear` meters along the agent's
// path, is not past that zone's far edge. It walks the route in the window:
// the zone of agent.edge's first node, the zones inside its lane (the bend
// zones and tight zones, see JunctionZones::bendsOf()) and the zone of its
// end node, then the same for each lane ahead. So a zone the path only
// passes near does not count. A zone inside a lane counts only where the
// window runs along that lane. It stops where the window ends. `stations`
// are the path's stations.
[[nodiscard]] std::vector<ZonePass> zonesAhead(const JunctionZones& zones, const Routes& routes,
                                               const TrafficAgent& agent,
                                               std::span<const float> stations, float rear);

// A car needs this much room between two zones to wait there: a car's
// length, the stop line gap before the second zone, and a meter to spare.
inline constexpr float kChainRoom = (2.0F * kCarHalfSize.x) + kStopLineGap + 1.0F; // meters

// Two tight stretches of one lane that lie closer than this share one zone
// (see kTightLaneGap). With a zone each, the zones would lie closer than
// kChainRoom, and a car would ask for both at once anyway.
inline constexpr float kTightMerge = (2.0F * kTightZoneRadius) + kChainRoom; // meters

// How many of the passes, from the first, make one group: each next zone's
// edge lies less than kChainRoom past the far edge of the zone before it.
// 0 for no passes, and at least 1 otherwise.
[[nodiscard]] std::size_t groupSize(std::span<const ZonePass> passes);

// The room each waiting car takes in a queue: its length, and the longest
// gap to the car ahead of it that still counts as waiting behind it.
inline constexpr float kQueueSpace = (2.0F * kCarHalfSize.x) + kWaitGap; // meters

// How much room must lie between a group and the next zone, for a car that
// comes out of the group behind `carsAhead` others, if they all have to wait
// at that zone (see "Room to wait" above).
[[nodiscard]] constexpr float roomToWait(std::size_t carsAhead) {
    return kChainRoom + (static_cast<float>(carsAhead) * kQueueSpace);
}

// True if the first group of the passes surely ends where groupSize() says.
// The path is known up to `pathEnd` meters along it. A zone that lies less
// than kChainRoom past the group could still hide beyond that. True when
// there is no group.
[[nodiscard]] bool groupEnds(std::span<const ZonePass> passes, float pathEnd);

// A car that is about to ask grows its path window until its group ends
// (groupEnds()), but not past this. In Rosh HaAyin, 99.9% of the groups are
// shorter than 200 m. The limit is there for a small block where the zones
// all touch. A group could go round such a block without an end.
inline constexpr float kMaxGroupAhead = 300.0F; // meters

// The points of the path from `from` to `to` meters along it, both ends
// included. The path goes on straight past its ends (pointAlongPath()).
[[nodiscard]] std::vector<Vec2> pathStretch(std::span<const PathPoint> path,
                                            std::span<const float> stations, float from, float to);

// --- Conflicts ------------------------------------------------------------------

// Two tracks closer than this conflict. A car is 1.8 m wide. The rest is room
// for a driver who is a little off its line, and for the corners of a car
// that swing out in a turn. Two lanes of a two-way street with no parked
// cars lie 3 m apart, so cars that pass each other there do not conflict.
inline constexpr float kConflictGap = 2.4F; // meters
// The same for a car on a detour (#246). It drives closer to the oncoming
// lane than any lane does. In a run, such a car and an oncoming car had
// tracks 2.41 m apart. Each was about 0.3 m off its line, toward the other
// one, and their corners touched. This is still less than the 3 m between
// the two lanes of a street.
inline constexpr float kDetourConflictGap = 2.9F; // meters

// The shortest distance between two tracks (polylines), in meters. A track
// with one point is that point. Infinity when either track is empty.
[[nodiscard]] float trackGap(std::span<const Vec2> a, std::span<const Vec2> b);

// A track that starts this close to another track, and runs the same way
// there, is ahead on it (see aheadOnTrack()). Two cars on one lane drive
// within a few tens of centimeters of each other's line.
inline constexpr float kFollowGap = 1.0F; // meters
// "The same way": the two directions differ by less than about 37 degrees.
// This is the cosine of that angle.
inline constexpr float kFollowCosine = 0.8F;

// True if `other` starts on `track` and runs the same way there: closer
// than kFollowGap to it, at an angle whose cosine is at least kFollowCosine.
// A car whose track is `other` is then ahead of the car on `track`, on the
// same lane. That car only follows it, and the gap rule (gap.hpp) keeps it
// behind. A track needs at least two points.
[[nodiscard]] bool aheadOnTrack(std::span<const Vec2> track, std::span<const Vec2> other);

// --- The rules ------------------------------------------------------------------

// A car asks to enter once its stop line is within its braking distance
// (at kComfortBrake) plus this.
inline constexpr float kAskMargin = 5.0F; // meters

// Rule 2: the stretch past the group that must have room.
inline constexpr float kExitRoom = 8.0F; // meters
// A car on the way that is slower than this has stopped, or it is about to.
// A car that drives on at more than this will be gone by the time the car
// gets there. The slowest a driving car takes a turn is kMinTurnSpeed.
inline constexpr float kExitCrawlSpeed = 2.0F; // meters per second
// Rule 2 counts a person on the way only if they are still on it this long
// from now, if they walk on as they walk now. A car at its stop line needs
// about 2 s to reach the zebra at the zone's edge. A person crosses a lane
// at a walk (1.4 m/s) in about 2 s. So one who is already on the zebra in
// front of the car is mostly gone by then. If not, the gap rule stops the
// car before them, as it does on any street.
inline constexpr float kWayPersonSeconds = 1.5F;

// Where a person at `position`, who walks at `velocity`, will be
// kWayPersonSeconds from now if they walk on as they walk now (rule 2). A
// person stays on the way if both this spot and `position` are on it. So a
// person who stands still stays. A velocity that is not finite counts as
// standing still.
[[nodiscard]] Vec2 personLater(Vec2 position, Vec2 velocity);

// Rule 3: a car on a minor arm stands still at its stop line this long
// first, like a driver at a stop sign. Its front bumper is at the line when
// it is no farther than kAtLineReach from it.
inline constexpr int kMinorStopSteps = kSimHz; // 1 s
inline constexpr float kAtLineReach = 1.5F;    // meters
// Rule 3: a car on a minor arm waits for a top-rank car this many seconds or
// less from its stop line, at its speed now.
inline constexpr float kMainRoadSeconds = 3.0F;

// The watchdog (see above).
inline constexpr int kJunctionWatchdogSteps = 8 * kSimHz;

// A car commits once it may enter and its front bumper is no farther from
// its stop line than its braking distance plus this. A car that stands at
// the line commits as soon as it may go.
inline constexpr float kCommitMargin = 0.5F; // meters

// How far a car at `speed` meters per second rolls while it brakes to a stop
// at kComfortBrake. A speed below zero counts as zero.
[[nodiscard]] float comfortStop(float speed);

// True if a car at `speed` asks to enter, `toLine` meters before its stop
// line (see kAskMargin).
[[nodiscard]] bool asksAt(float toLine, float speed);

// True if a car is near a later zone of its group (see "Groups" above).
// `toLine` is from its front bumper to that zone's line: kStopLineGap
// before the zone's edge, along its path. Below zero once it is past it.
// It is near once it would ask there (comfortStop(speed) + kAskMargin), or
// once it would get there within kMainRoadSeconds at `speed`.
[[nodiscard]] bool nearZone(float toLine, float speed);

// A car may go into a zone before a committed car that is still far only if
// it can be there this much earlier (rule 1, clearlyFirst()). By then it is
// well into the zone, and the other car sees it there and follows it.
inline constexpr float kFirstSeconds = 2.5F;

// One AI car at one zone, as the traffic sees it in this step. The rules
// judge every car whose group holds the zone, even one that does not ask
// yet: rule 3 looks at main-road cars that are coming.
struct ZoneCar {
    std::size_t car = 0;                 // its index in Cars, for ties
    std::optional<std::size_t> fromEdge; // the lane it comes into this zone on, if known
    // Its track through the zone, from its rear bumper or half a car before
    // the zone's edge, whichever is farther on (see "Tracks" above).
    std::vector<Vec2> track;
    // From its front bumper to its stop line, along its path. Below zero
    // once the front bumper is past the line.
    float toLine = 0.0F;
    // How soon its front bumper can be at this zone's own line, in seconds,
    // if nothing stops it (secondsAlongPath() in driver.hpp). A later zone of
    // its group lies farther on than the stop line. Zero once it is past.
    float secondsToZone = 0.0F;
    float speed = 0.0F;     // meters per second, forward
    bool minor = false;     // it comes into this zone on a minor arm (rule 3)
    bool asking = false;    // it asks to enter (see above)
    bool committed = false; // it never stops for these rules (see above)
    // It is near this zone (see "Groups" above). Always true at the first
    // zone of its group, and where cars have no room to pass (see
    // JunctionZone::noPassing()). A committed car that is near is in the zone
    // for rule 1. One that is far is not, if the asking car is clearlyFirst().
    bool near = true;
    // The car it stands and waits for, if any: an index in Cars. The rules
    // follow a queue along it (see "Queues" above). It may be a car that is
    // not at this zone, such as a parked car.
    std::optional<std::size_t> waitsFor;
    // Where its bumpers really are. The car may stand a little off its path.
    Vec2 rear;
    Vec2 front;
    // Its way from its front bumper to the end of its track. Empty once the
    // front bumper is past that end.
    std::vector<Vec2> ahead;
    // The zones of its group past this one, in the order of its way.
    std::span<const ZonePass> later;
    // Its center is in the zone, so its track starts at its rear bumper.
    // Only then does the start of its track show where the car really is
    // (see rule 1 and aheadOnTrack()).
    bool inside = false;
    // The step when it began to ask (rule 4).
    std::uint64_t askedAt = 0;
    // How long it has stood still at its stop line (rule 3), in steps.
    int stoodAtLine = 0;
    // How long it has asked so far, in steps (the watchdog).
    int waited = 0;
    bool wayClear = true; // rule 2 holds
    // It drives a detour, or backs up to start one, so it needs more room
    // (see kDetourConflictGap). While it backs up, its track is still the
    // one of its lane. The extra room does no harm then.
    bool detour = false;
};

// True if `car` can be at the zone at least kFirstSeconds before `other`
// (see `secondsToZone`). False if a time is not a number, which only ever
// makes a car wait.
[[nodiscard]] bool clearlyFirst(const ZoneCar& car, const ZoneCar& other);

// What the rules of one zone say about one car.
struct ZoneVerdict {
    // True if the car may drive on into the zone. Always true for a car that
    // does not ask yet, and for a committed car.
    bool mayEnter = true;
    // True if it may enter only because of the watchdog: as a minor car,
    // rule 3 or its place in the line would have held it.
    bool byWatchdog = false;
};

// Judges every car at one zone in one step. Entry k of the result is the
// verdict for cars[k].
//
// The cars that ask and have not committed are judged in line order (rule
// 4). So two cars that conflict never both get to go in the same step. A
// car whose front bumper is past its stop line counts as in the zone (rule
// 1), even if it has not committed: it rolled past the line while it
// braked. Such a car is first in the line, so it never waits for a car
// that waits for it.
//
// A car in a group may be let in here but held by another zone of its
// group. It still keeps its place in this zone's line, so it gets its turn
// once the other zone lets it go.
[[nodiscard]] std::vector<ZoneVerdict> judgeZone(std::span<const ZoneCar> cars);

// --- One car's pass through a group -----------------------------------------------

// What a car remembers about its group of zones, from step to step.
struct JunctionPass {
    std::optional<std::size_t> zone; // the group's first zone. std::nullopt with no zone ahead.
    bool asking = false;
    std::uint64_t askedAt = 0;
    // The zones it has committed to. Empty while it has not committed.
    std::vector<std::size_t> committedTo;
    int stoodAtLine = 0;
    bool timedOut = false; // the watchdog let it in on this pass
};

// What a car sees of its group in one step.
struct PassView {
    std::span<const ZonePass> group; // its group (see groupSize()), empty if none
    float toLine = 0.0F;             // from its front bumper to its stop line, meters
    float speed = 0.0F;              // meters per second, forward
};

// Moves a car's pass on by one step, before the rules judge it.
// - A committed car stays committed while the group's first zone is one it
//   committed to. Every zone of its group then counts as committed: the car
//   has no room to stop before any of them.
// - Any other new first zone starts a new pass.
// - It notes when the car begins to ask, and how long it has stood at its
//   stop line. `step` is the traffic's step count, for rule 4.
// - No zone ahead clears the pass.
void notePass(JunctionPass& pass, const PassView& view, std::uint64_t step);

// True if the car is committed: it never stops for these rules.
[[nodiscard]] inline bool isCommitted(const JunctionPass& pass) {
    return !pass.committedTo.empty();
}

// Takes in what the rules said this step about a car that asks: `mayEnter`
// is true if every zone of its group let it in, and `byWatchdog` if one did
// only by the watchdog. A car that may enter and cannot stop before its
// stop line any more commits to every zone of its group. It returns true
// when the watchdog let the car in for the first time on this pass, so the
// caller can count it.
bool takeVerdict(JunctionPass& pass, std::span<const ZonePass> group, bool mayEnter,
                 bool byWatchdog, float toLine, float speed);

} // namespace haganav::core
