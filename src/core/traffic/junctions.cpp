#include "core/traffic/junctions.hpp"

#include "core/car.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/math.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();

// The grid cell size for JunctionZones::contains(), in meters.
constexpr float kZoneCellSize = 32.0F;

// Two lane paths this close touch or cross. Lines that cross have a gap of
// exactly 0. A little more than 0 leaves room for rounding.
constexpr float kCrossingGap = 0.01F; // meters

// A node is a junction when AI cars use this many arms of it, or more.
constexpr std::size_t kJunctionArms = 3;

// The station where the depth crosses zero on a segment from s0 to s1, with
// depths d0 and d1 at its ends. d0 and d1 must lie on different sides of
// zero, or d0 must be zero. The depth is not quite a straight line along a
// segment, but a segment is at most kPathStep long, so this is close.
float crossingStation(float s0, float s1, float d0, float d1) {
    return s0 + ((s1 - s0) * d0 / (d0 - d1));
}

// The point of the segment from `a` to `b` closest to `p`.
Vec2 closestOnSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = sub(b, a);
    const float squared = dot(ab, ab);
    const float t = squared > 0.0F ? std::clamp(dot(sub(p, a), ab) / squared, 0.0F, 1.0F) : 0.0F;
    return add(a, scaled(ab, t));
}

// The distance from `p` to the segment from `a` to `b`.
float pointToSegment(Vec2 p, Vec2 a, Vec2 b) {
    return lengthOf(sub(p, closestOnSegment(p, a, b)));
}

// The point of a line (a polyline) closest to `p`. A line of one point is
// that point. An empty line gives `p` itself.
Vec2 closestOnLine(Vec2 p, std::span<const Vec2> line) {
    if (line.size() < 2) {
        return line.empty() ? p : line.front();
    }
    Vec2 best = line.front();
    float bestGap = kInfinity;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const Vec2 q = closestOnSegment(p, line[i], line[i + 1]);
        const float gap = lengthOf(sub(p, q));
        if (gap < bestGap) {
            best = q;
            bestGap = gap;
        }
    }
    return best;
}

// How deep `p` is inside the zone, in meters: below zero inside it, zero on
// its edge, above zero outside it.
float depthIn(const JunctionZone& zone, Vec2 p) {
    const Vec2 nearest = zone.line.empty() ? zone.center : closestOnLine(p, zone.line);
    return lengthOf(sub(p, nearest)) - zone.radius;
}

// The points of a path, without their speed caps.
std::vector<Vec2> pointsOf(std::span<const PathPoint> path) {
    std::vector<Vec2> points;
    points.reserve(path.size());
    for (const PathPoint& p : path) {
        points.push_back(p.point);
    }
    return points;
}

// True if `p`, a point of one lane or turn, is tight against `other`, the
// line of the way back (see kTightLaneGap).
bool tightAgainst(Vec2 p, std::span<const Vec2> other) {
    return !other.empty() && lengthOf(sub(p, closestOnLine(p, other))) < kTightLaneGap;
}

// The turn the other way: from the lane against `way.to` to the lane against
// `edge`, through the same one-point lanes. Empty if a road is one-way.
std::vector<Vec2> turnBack(const Routes& routes, std::size_t edge, const WayOn& way) {
    const std::optional<std::size_t> in = routes.reverseOf(way.to);
    const std::optional<std::size_t> out = routes.reverseOf(edge);
    std::vector<std::size_t> through;
    for (const std::size_t lane : way.through) {
        const std::optional<std::size_t> back = routes.reverseOf(lane);
        if (!back) {
            return {};
        }
        through.push_back(*back);
    }
    std::ranges::reverse(through); // a car the other way meets them last to first
    if (!in || !out || !routes.usable(*in) || !routes.usable(*out)) {
        return {};
    }
    return pointsOf(turnPath(routes, *in, *out, through));
}

// True if the turn from the end of `edge` into `next` is wide enough for a
// car. Routes::waysOn() leaves out a turn that is too tight. It lists only
// turns between lanes with a real path. So a turn from or into a one-point
// lane counts as wide enough, to be safe.
bool canTurn(const Routes& routes, std::size_t edge, std::size_t next) {
    const auto onePoint = [&routes](std::size_t e) {
        const std::optional<LaneTrim> trim = routes.trim(e);
        return trim && !(trim->start < trim->end);
    };
    return onePoint(edge) || onePoint(next) ||
           std::ranges::any_of(routes.waysOn(edge),
                               [next](const WayOn& way) { return way.to == next; });
}

// A stretch of a lane path, in meters along it.
struct LaneStretch {
    float from = 0.0F;
    float to = 0.0F;
};

// A zone's line has a point about every this many meters. A lane path has
// one every meter. A coarser line is quicker to measure from, and it still
// follows the street closely.
constexpr float kZoneLineStep = 5.0F;

// The tight stretches of a lane path, in driving order. `other` is the line
// of the lane the other way. A point where `covered` is true has a zone
// already, so it does not count. Stretches closer than kTightMerge are one.
template <typename Covered>
std::vector<LaneStretch> tightStretches(std::span<const PathPoint> path,
                                        std::span<const Vec2> other, Covered covered) {
    const std::vector<float> stations = pathStations(path);
    std::vector<LaneStretch> stretches;
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (!tightAgainst(path[i].point, other) || covered(path[i].point)) {
            continue;
        }
        if (!stretches.empty() && stations[i] - stretches.back().to < kTightMerge) {
            stretches.back().to = stations[i];
        } else {
            stretches.push_back({.from = stations[i], .to = stations[i]});
        }
    }
    return stretches;
}

// Joins a bend with every stretch whose zone would overlap the bend's zone. A
// long bend can join two of them. What comes out is one stretch, long enough
// that its zone covers all of the bend's. False if there is no such stretch.
bool joinBend(std::vector<LaneStretch>& stretches, const LaneStretch& bend, float pathEnd) {
    constexpr float kGrow = kBendZoneRadius - kTightZoneRadius;
    constexpr float kReach = 2.0F * kTightZoneRadius;
    LaneStretch joined{.from = std::max(bend.from - kGrow, 0.0F),
                       .to = std::min(bend.to + kGrow, pathEnd)};
    const std::size_t absorbed = std::erase_if(stretches, [&joined](const LaneStretch& s) {
        const bool beside = joined.to > s.from - kReach && joined.from < s.to + kReach;
        if (beside) {
            joined.from = std::min(joined.from, s.from);
            joined.to = std::max(joined.to, s.to);
        }
        return beside;
    });
    if (absorbed > 0) {
        stretches.push_back(joined);
    }
    return absorbed > 0;
}

// The zone of a tight stretch. Its line runs halfway between the two lanes.
JunctionZone stretchZone(const LaneStretch& stretch, std::span<const PathPoint> path,
                         std::span<const Vec2> other, int rank) {
    const auto middle = [&](float station) {
        const Vec2 p = pointAlongPath(path, station);
        return scaled(add(p, closestOnLine(p, other)), 0.5F);
    };
    const float length = stretch.to - stretch.from;
    const int pieces = std::max(1, static_cast<int>(std::ceil(length / kZoneLineStep)));
    std::vector<Vec2> line;
    for (int k = 0; k <= pieces; ++k) {
        const float part = static_cast<float>(k) / static_cast<float>(pieces);
        line.push_back(middle(stretch.from + (length * part)));
    }
    return {.center = middle(stretch.from + (length / 2.0F)),
            .radius = kTightZoneRadius,
            .topRank = rank,
            .tight = true,
            .line = std::move(line)};
}

// How far a road turns from the way `in` to the way `out`, in radians: 0
// on a straight, above zero to the left, below zero to the right, and pi
// for a full U-turn. A way of length 0 gives 0, so it never makes a bend.
float turnAngle(Vec2 in, Vec2 out) {
    const float cross = (in.x * out.y) - (in.y * out.x);
    return std::atan2(cross, dot(in, out));
}

// A corner of a street, on a drive along one of its lanes.
struct StreetCorner {
    Vec2 middle;        // halfway between the two lanes
    float turn = 0.0F;  // see turnAngle()
    float along = 0.0F; // meters along the drive
    bool bent = false;  // part of a bend, see markBends()
};

// How long a line is, in meters.
float lineLength(std::span<const Vec2> line) {
    float length = 0.0F;
    for (std::size_t i = 1; i < line.size(); ++i) {
        length += lengthOf(sub(line[i], line[i - 1]));
    }
    return length;
}

// The corners of a lane's line. `other` is the line of the lane the other
// way. A lane starts at 0 meters along.
std::vector<StreetCorner> cornersOf(std::span<const Vec2> line, std::span<const Vec2> other) {
    std::vector<StreetCorner> corners;
    float along = 0.0F;
    for (std::size_t i = 1; i + 1 < line.size(); ++i) {
        const Vec2 in = sub(line[i], line[i - 1]);
        along += lengthOf(in);
        corners.push_back({.middle = scaled(add(line[i], closestOnLine(line[i], other)), 0.5F),
                           .turn = turnAngle(in, sub(line[i + 1], line[i])),
                           .along = along});
    }
    return corners;
}

// Marks the corners that make a bend (see kBendZoneDegrees): the shortest
// runs of corners that turn sharply enough. The turns have a sign, so a turn
// to the left takes back a turn to the right. A street that only wobbles
// makes no bend.
void markBends(std::span<StreetCorner> corners) {
    constexpr float kRadians = std::numbers::pi_v<float> / 180.0F;
    // Is the run from corner `first` to corner `last`, which turns by `turn`
    // in total, a bend?
    const auto sharp = [corners](std::size_t first, std::size_t last, float turn) {
        const float length = corners[last].along - corners[first].along;
        return std::abs(turn) - (kBendEasyTurn * kRadians * length) > kBendZoneDegrees * kRadians;
    };
    for (std::size_t start = 0; start < corners.size(); ++start) {
        float turn = 0.0F;
        for (std::size_t last = start; last < corners.size(); ++last) {
            turn += corners[last].turn;
            if (!sharp(start, last, turn)) {
                continue;
            }
            // Leave out the corners at the start that the bend does not need.
            std::size_t first = start;
            while (first < last && sharp(first + 1, last, turn - corners[first].turn)) {
                turn -= corners[first].turn;
                ++first;
            }
            for (StreetCorner& corner : corners.subspan(first, last + 1 - first)) {
                corner.bent = true;
            }
            break;
        }
    }
}

// True if two bent corners belong to one zone: the circles around them
// would overlap.
bool sameZone(const StreetCorner& before, const StreetCorner& after) {
    return after.along - before.along < 2.0F * kBendZoneRadius;
}

// The bends of a lane, in driving order. Each one holds the middles of its
// corners, from its first one to its last one.
std::vector<std::vector<Vec2>> bendsAlong(std::span<const StreetCorner> corners) {
    std::vector<std::vector<Vec2>> bends;
    std::size_t last = 0; // the last corner of the last bend
    for (std::size_t i = 0; i < corners.size(); ++i) {
        if (!corners[i].bent) {
            continue;
        }
        const bool joins = !bends.empty() && sameZone(corners[last], corners[i]);
        if (!joins) {
            bends.emplace_back();
        }
        // The line keeps the corners between the two, so it follows the street.
        for (std::size_t k = joins ? last + 1 : i; k <= i; ++k) {
            bends.back().push_back(corners[k].middle);
        }
        last = i;
    }
    return bends;
}

// The bend that corner `place` is part of, from its first corner to its last
// one. Empty if that corner is in no bend.
std::vector<Vec2> bendThrough(std::span<StreetCorner> corners, std::size_t place) {
    markBends(corners);
    if (!corners[place].bent) {
        return {};
    }
    std::size_t first = place;
    while (first > 0 && corners[first - 1].bent && sameZone(corners[first - 1], corners[first])) {
        --first;
    }
    std::size_t last = place;
    while (last + 1 < corners.size() && corners[last + 1].bent &&
           sameZone(corners[last], corners[last + 1])) {
        ++last;
    }
    std::vector<Vec2> bend;
    for (const StreetCorner& corner : corners.subspan(first, last + 1 - first)) {
        bend.push_back(corner.middle);
    }
    return bend;
}

// The zone of a bend. One with a single corner is a circle around it.
JunctionZone bendZone(const std::vector<Vec2>& bend, Vec2 center, int rank) {
    return {.center = center,
            .radius = kBendZoneRadius,
            .topRank = rank,
            .bend = true,
            .line = bend.size() > 1 ? bend : std::vector<Vec2>{}};
}

// Which way the turn from a to b to c goes: above zero to the left, below
// zero to the right, zero for a straight line.
float turnOf(Vec2 a, Vec2 b, Vec2 c) {
    const Vec2 ab = sub(b, a);
    const Vec2 ac = sub(c, a);
    return (ab.x * ac.y) - (ab.y * ac.x);
}

// The distance between two segments: zero when they cross, or else the
// shortest distance from an end of one to the other.
float segmentGap(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    // They cross when c and d lie on different sides of the line ab, and a
    // and b on different sides of cd.
    const float c1 = turnOf(a, b, c);
    const float c2 = turnOf(a, b, d);
    const float c3 = turnOf(c, d, a);
    const float c4 = turnOf(c, d, b);
    if (((c1 > 0.0F && c2 < 0.0F) || (c1 < 0.0F && c2 > 0.0F)) &&
        ((c3 > 0.0F && c4 < 0.0F) || (c3 < 0.0F && c4 > 0.0F))) {
        return 0.0F;
    }
    return std::min({pointToSegment(a, c, d), pointToSegment(b, c, d), pointToSegment(c, a, b),
                     pointToSegment(d, a, b)});
}

// The box around a track.
GrowingBox boundsOf(std::span<const Vec2> track) {
    GrowingBox box;
    for (const Vec2 p : track) {
        box.add(p);
    }
    return box;
}

// True if two tracks come closer than `room` meters. It stops at the first
// pair of segments that close, and it skips a pair whose boxes are too far
// apart. So it is much quicker than trackGap() when the tracks cross early
// or lie far apart.
bool tracksConflict(std::span<const Vec2> a, std::span<const Vec2> b, float room) {
    if (a.empty() || b.empty()) {
        return false;
    }
    if (!boundsOf(a).grown(room).overlaps(boundsOf(b))) {
        return false;
    }
    // A track of one point is a segment of no length.
    const std::size_t aSegments = std::max<std::size_t>(a.size() - 1, 1);
    const std::size_t bSegments = std::max<std::size_t>(b.size() - 1, 1);
    for (std::size_t i = 0; i < aSegments; ++i) {
        const Vec2 a0 = a[i];
        const Vec2 a1 = a[std::min(i + 1, a.size() - 1)];
        GrowingBox around;
        around.add(a0);
        around.add(a1);
        around = around.grown(room);
        for (std::size_t j = 0; j < bSegments; ++j) {
            const Vec2 b0 = b[j];
            const Vec2 b1 = b[std::min(j + 1, b.size() - 1)];
            GrowingBox other;
            other.add(b0);
            other.add(b1);
            if (around.overlaps(other) && segmentGap(a0, a1, b0, b1) < room) {
                return true;
            }
        }
    }
    return false;
}

} // namespace

// --- Zones ----------------------------------------------------------------------

JunctionZones::JunctionZones(const CityMap& map, const Routes& routes)
    : zoneOfNode_(map.graph.nodes.size(), kNoZone), edgeRanks_(routes.edges().size(), 0),
      zoneGrid_(GrowingBox{map.city.boundsMin, map.city.boundsMax}, kZoneCellSize) {
    const std::span<const RoadEdge> edges = routes.edges();
    const std::span<const Lane> lanes = routes.lanes();
    const std::vector<Vec2>& nodes = map.graph.nodes;
    const std::size_t nodeCount = nodes.size();

    // 1. The rank of each edge's road. A bad road index keeps rank 0.
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (edges[e].road < map.roads.size()) {
            edgeRanks_[e] = streetStyle(map.roads[edges[e].road]).rank;
        }
    }

    // 2. The junction nodes. An arm is a lane open to AI cars, together with
    // the lane the other way on the same road. So a two-way road is one arm,
    // and a driveway (a service road) is none. Two roads that lead to the
    // same next node are two arms (#286).
    const auto aiLane = [&](std::size_t e) {
        return routes.trim(e).has_value() && e < lanes.size() && lanes[e].aiAllowed &&
               edges[e].from < nodeCount && edges[e].to < nodeCount;
    };
    std::vector<std::vector<std::size_t>> arms(nodeCount);
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (aiLane(e)) {
            // Both lanes of a two-way road give the arm the same name: the
            // lower of their two edge indexes. So the arm counts once below.
            const std::optional<std::size_t> back = routes.reverseOf(e);
            const std::size_t arm = back && aiLane(*back) ? std::min(e, *back) : e;
            arms[edges[e].from].push_back(arm);
            arms[edges[e].to].push_back(arm);
        }
    }
    for (std::size_t n = 0; n < nodeCount; ++n) {
        std::vector<std::size_t>& here = arms[n];
        std::ranges::sort(here);
        const auto repeats = std::ranges::unique(here);
        here.erase(repeats.begin(), repeats.end());
        if (here.size() >= kJunctionArms && isFinite(nodes[n])) {
            zoneOfNode_[n] = zones_.size();
            zones_.push_back(
                {.center = nodes[n], .radius = routes.setback(n) + kZoneMargin, .topRank = 0});
        }
    }

    // 3. A zebra crossing farther out pushes the circle past it, to where
    // its stop line is painted. The crossing's center lies on the road, so
    // its far edge is half a crossing farther from the node.
    const std::vector<ZebraCrossing> zebras =
        layoutCrossings(map, findJunctions(map.graph, map.roads));
    for (const ZebraCrossing& zebra : zebras) {
        if (zebra.node < nodeCount && zoneOfNode_[zebra.node] != kNoZone) {
            JunctionZone& zone = zones_[zoneOfNode_[zebra.node]];
            const float stopLine =
                lengthOf(sub(zebra.center, zone.center)) + (kCrossingLength / 2.0F) + kZoneZebraGap;
            if (std::isfinite(stopLine)) {
                zone.radius = std::max(zone.radius, stopLine);
            }
        }
    }

    // 4. Each zone's top rank: the biggest road whose AI lane ends at its
    // node.
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (aiLane(e) && zoneOfNode_[edges[e].to] != kNoZone) {
            int& top = zones_[zoneOfNode_[edges[e].to]].topRank;
            top = std::max(top, edgeRanks_[e]);
        }
    }

    // 5. The bend zones (see kBendZoneDegrees). First the narrow test: does
    // the lane of edge `e` run on a two-way road whose two lanes lie closer
    // than kConflictGap? Each lane keeps the same offset from the road's
    // middle all along, so the closest point of any straight part gives the
    // gap. A corner of the outer lane lies farther out, along its miter (see
    // offsetLine() in lanes.cpp).
    const auto narrow = [&](std::size_t e) {
        const std::optional<std::size_t> back = routes.reverseOf(e);
        if (!aiLane(e) || !back || !aiLane(*back)) {
            return false; // a one-way road
        }
        float apart = kInfinity;
        for (const Vec2 p : lanes[e].points) {
            apart = std::min(apart, lengthOf(sub(p, closestOnLine(p, lanes[*back].points))));
        }
        return apart < kConflictGap;
    };
    const auto laneCorners = [&](std::size_t e) {
        const std::optional<std::size_t> back = routes.reverseOf(e);
        return cornersOf(lanes[e].points, back ? std::span<const Vec2>(lanes[*back].points)
                                               : std::span<const Vec2>{});
    };

    // 5a. A bend at a node with only two arms, where one edge ends and the
    // next one begins. An OSM way often ends in a bend. The node counts as
    // one more corner, between the last corners of the one lane and the first
    // corners of the next. The zone belongs to the node, like a junction's,
    // so zonesAhead() finds it the same way. No arm is minor there: the top
    // rank is the smaller road's.
    for (std::size_t e = 0; e < edges.size(); ++e) {
        const std::size_t n = edges[e].to;
        if (!aiLane(e) || arms[n].size() != 2 || zoneOfNode_[n] != kNoZone || !narrow(e) ||
            !isFinite(nodes[n])) {
            continue;
        }
        const std::span<const Vec2> in = lanes[e].points;
        for (const std::size_t next : routes.outEdges(n)) {
            if (!aiLane(next) || routes.reverseOf(e) == next) {
                continue; // closed to AI cars, or a U-turn
            }
            // Two cars meet in a bend only where cars can turn both ways. At
            // the corner of a small block, one way can be too tight. A zone
            // there would only make cars wait, and with a still car nearby,
            // they could wait for good (#286).
            const std::optional<std::size_t> nextBack = routes.reverseOf(next);
            const std::optional<std::size_t> back = routes.reverseOf(e);
            if (!nextBack || !back || !canTurn(routes, e, next) ||
                !canTurn(routes, *nextBack, *back)) {
                continue;
            }
            const std::span<const Vec2> out = lanes[next].points;
            if (in.size() < 2 || out.size() < 2) {
                continue; // no line to measure
            }
            std::vector<StreetCorner> corners = laneCorners(e);
            const StreetCorner atNode{
                .middle = nodes[n],
                .turn = turnAngle(sub(in.back(), in[in.size() - 2]), sub(out[1], out[0])),
                .along = lineLength(in)};
            const std::size_t place = corners.size();
            corners.push_back(atNode);
            // On a wide street, cars have room to pass at its corners.
            if (narrow(next)) {
                for (StreetCorner corner : laneCorners(next)) {
                    corner.along += atNode.along;
                    corners.push_back(corner);
                }
            }
            const std::vector<Vec2> bend = bendThrough(corners, place);
            if (bend.empty()) {
                continue;
            }
            zoneOfNode_[n] = zones_.size();
            zones_.push_back(bendZone(bend, nodes[n], std::min(edgeRanks_[e], edgeRanks_[next])));
            break;
        }
    }

    // 5b. The nodes where a turn is tight.
    addTightTurns(map, routes);

    // 5c. The zones inside the lanes: the bends of a narrow lane's line, and
    // the tight stretches. Each pair of lanes on one road is looked at once,
    // from its edge with the lower index. A corner inside a zone from above
    // needs no other zone.
    const std::size_t nodeZones = zones_.size();
    const auto inZone = [&](Vec2 p) {
        return std::ranges::any_of(
            std::span(zones_).first(nodeZones),
            [p](const JunctionZone& zone) { return depthIn(zone, p) < 0.0F; });
    };
    bendsOfEdge_.resize(edges.size());
    for (std::size_t e = 0; e < edges.size(); ++e) {
        const std::optional<std::size_t> back = routes.reverseOf(e);
        if (!back || *back < e || !aiLane(e) || !aiLane(*back)) {
            continue; // the pair was looked at already, or no two AI cars meet here
        }
        std::vector<std::vector<Vec2>> bends;
        if (narrow(e)) {
            std::vector<StreetCorner> corners = laneCorners(e);
            markBends(corners);
            for (StreetCorner& corner : corners) {
                corner.bent = corner.bent && isFinite(corner.middle) && !inZone(corner.middle);
            }
            bends = bendsAlong(corners);
        }
        addLaneZones(routes, e, bends);
    }

    // 5d. The spots where two streets cross on a bridge.
    addBridgeZones(map, routes);

    // 6. File each zone in every grid cell its box touches.
    for (std::size_t z = 0; z < zones_.size(); ++z) {
        const JunctionZone& zone = zones_[z];
        GrowingBox box{zone.center, zone.center};
        for (const Vec2 p : zone.line) {
            box.add(p);
        }
        zoneGrid_.forCells(box.grown(zone.radius),
                           [z](std::vector<std::size_t>& cell) { cell.push_back(z); });
    }
}

void JunctionZones::addTightTurns(const CityMap& map, const Routes& routes) {
    const std::span<const RoadEdge> edges = routes.edges();
    const std::vector<Vec2>& nodes = map.graph.nodes;
    for (std::size_t e = 0; e < edges.size(); ++e) {
        // A car makes no turn that starts at a one-point lane: it drives
        // through that lane on its way from the lane before (see WayOn).
        const std::optional<LaneTrim> trim = routes.trim(e);
        if (!routes.usable(e) || !trim || !(trim->start < trim->end)) {
            continue; // no AI car makes this turn
        }
        for (const WayOn& way : routes.waysOn(e)) {
            // The nodes the turn drives past: the one at the end of this
            // lane, and the one at the end of each one-point lane.
            std::vector<std::size_t> bare{edges[e].to};
            for (const std::size_t lane : way.through) {
                bare.push_back(edges[lane].to);
            }
            // A node with a zone needs no other one.
            std::erase_if(bare, [&](std::size_t n) {
                return n >= nodes.size() || zoneOfNode_[n] != kNoZone || !isFinite(nodes[n]);
            });
            if (bare.empty() || !routes.usable(way.to)) {
                continue;
            }
            const std::vector<Vec2> turn = pointsOf(turnPath(routes, e, way.to, way.through));
            const std::vector<Vec2> back = turnBack(routes, e, way);
            if (std::ranges::none_of(turn, [&back](Vec2 p) { return tightAgainst(p, back); })) {
                continue;
            }
            for (const std::size_t n : bare) {
                // No arm is minor here, as at a bend: the top rank is the
                // smaller road's.
                zoneOfNode_[n] = zones_.size();
                zones_.push_back(
                    {.center = nodes[n],
                     .radius = std::max(kBendZoneRadius, routes.setback(n) + kZoneMargin),
                     .topRank = std::min(edgeRanks_[e], edgeRanks_[way.to]),
                     .tight = true});
            }
        }
    }
}

void JunctionZones::addLaneZones(const Routes& routes, std::size_t e,
                                 std::span<const std::vector<Vec2>> bends) {
    const std::optional<std::size_t> back = routes.reverseOf(e);
    if (!back) {
        return;
    }
    // 1. The tight stretches, where cars drive both ways. A spot inside the
    // zone of one of the lane's end nodes needs no other zone.
    std::vector<LaneStretch> stretches;
    std::vector<PathPoint> path;
    std::vector<Vec2> other;
    if (routes.usable(e) && routes.usable(*back)) {
        path = lanePath(routes, e);
        other = pointsOf(lanePath(routes, *back));
        const std::array ends{zoneOf(routes.edges()[e].from), zoneOf(routes.edges()[e].to)};
        stretches = tightStretches(path, other, [&](Vec2 p) {
            return std::ranges::any_of(ends, [&](std::optional<std::size_t> z) {
                return z && depthIn(zones_[*z], p) < 0.0F;
            });
        });
    }
    // 2. A narrow bend beside a stretch joins it. Any other bend gets its own
    // zone. `at` is where a zone lies along the lane, for the driving order.
    struct LaneZone {
        float at = 0.0F;
        std::size_t zone = 0;
    };
    std::vector<LaneZone> order;
    for (std::size_t b = 0; b < bends.size(); ++b) {
        const std::vector<Vec2>& bend = bends[b];
        // With no stretch, the bends are in driving order as they come.
        auto at = static_cast<float>(b);
        const auto from = stretches.empty() ? std::nullopt : closestOnPath(path, bend.front());
        const auto to = stretches.empty() ? std::nullopt : closestOnPath(path, bend.back());
        if (from && to) {
            if (joinBend(stretches, {.from = from->distance, .to = to->distance},
                         pathLength(path))) {
                continue;
            }
            at = (from->distance + to->distance) / 2.0F;
        }
        order.push_back({.at = at, .zone = zones_.size()});
        zones_.push_back(bendZone(bend, bend[bend.size() / 2], edgeRanks_[e]));
    }
    // 3. The zone of each stretch.
    for (const LaneStretch& stretch : stretches) {
        order.push_back({.at = (stretch.from + stretch.to) / 2.0F, .zone = zones_.size()});
        zones_.push_back(stretchZone(stretch, path, other, edgeRanks_[e]));
    }
    // 4. The lane the other way meets the same zones in the other order.
    std::ranges::stable_sort(order, {}, &LaneZone::at);
    for (const LaneZone& zone : order) {
        bendsOfEdge_[e].push_back(zone.zone);
    }
    bendsOfEdge_[*back].assign(bendsOfEdge_[e].rbegin(), bendsOfEdge_[e].rend());
}

void JunctionZones::addBridgeZones(const CityMap& map, const Routes& routes) {
    const std::span<const RoadEdge> edges = routes.edges();
    const auto shareNode = [edges](std::size_t a, std::size_t b) {
        return edges[a].from == edges[b].from || edges[a].from == edges[b].to ||
               edges[a].to == edges[b].from || edges[a].to == edges[b].to;
    };
    // The lane paths so far, filed in a grid. So each lane is only measured
    // against the lanes near it, not against every lane of the city.
    std::vector<std::vector<PathPoint>> paths(edges.size());
    std::vector<std::vector<Vec2>> lines(edges.size()); // the same, points only
    GridIndex<std::vector<std::size_t>> laneGrid(GrowingBox{map.city.boundsMin, map.city.boundsMax},
                                                 kZoneCellSize);
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (!routes.usable(e)) {
            continue; // no AI car drives here
        }
        paths[e] = lanePath(routes, e);
        lines[e] = pointsOf(paths[e]);
        const std::span<const Vec2> line = lines[e];
        std::vector<std::size_t> near;
        for (std::size_t i = 0; i + 1 < line.size(); ++i) {
            laneGrid.forCells(boundsOf(line.subspan(i, 2)), [&](std::vector<std::size_t>& cell) {
                if (cell.empty() || cell.back() != e) {
                    near.insert(near.end(), cell.begin(), cell.end());
                    cell.push_back(e);
                }
            });
        }
        std::ranges::sort(near);
        const auto repeats = std::ranges::unique(near);
        near.erase(repeats.begin(), repeats.end());
        for (const std::size_t other : near) {
            if (shareNode(e, other) || !tracksConflict(line, lines[other], kCrossingGap)) {
                continue;
            }
            const auto noneCovered = [](Vec2 /*p*/) { return false; };
            for (const LaneStretch& stretch : tightStretches(paths[e], lines[other], noneCovered)) {
                // No car is minor here: the top rank is the smaller road's.
                const std::size_t zone = zones_.size();
                zones_.push_back(stretchZone(stretch, paths[e], lines[other],
                                             std::min(edgeRanks_[e], edgeRanks_[other])));
                for (const std::size_t lane : {e, other}) {
                    fileOnLane(routes, lane, zone);
                    if (const std::optional<std::size_t> back = routes.reverseOf(lane)) {
                        fileOnLane(routes, *back, zone);
                    }
                }
            }
        }
    }
}

void JunctionZones::fileOnLane(const Routes& routes, std::size_t edge, std::size_t zone) {
    if (!routes.usable(edge)) {
        return;
    }
    const std::vector<PathPoint> path = lanePath(routes, edge);
    if (!crossZone(zones_[zone], path, pathStations(path), 0.0F)) {
        return; // the lane passes the zone by
    }
    // In driving order: by where each zone's center lies along the lane.
    std::vector<std::size_t>& onLane = bendsOfEdge_[edge];
    onLane.push_back(zone);
    std::ranges::stable_sort(onLane, {}, [&](std::size_t z) {
        const std::optional<PathProjection> at = closestOnPath(path, zones_[z].center);
        return at ? at->distance : kInfinity;
    });
}

std::optional<std::size_t> JunctionZones::zoneOf(std::size_t node) const {
    if (node >= zoneOfNode_.size() || zoneOfNode_[node] == kNoZone) {
        return std::nullopt;
    }
    return zoneOfNode_[node];
}

int JunctionZones::rankOf(std::size_t edge) const {
    return edge < edgeRanks_.size() ? edgeRanks_[edge] : 0;
}

std::span<const std::size_t> JunctionZones::bendsOf(std::size_t edge) const {
    if (edge >= bendsOfEdge_.size()) {
        return {};
    }
    return bendsOfEdge_[edge];
}

bool JunctionZones::contains(Vec2 p, float margin) const {
    // The point's box, grown by the margin, touches the cells of every
    // zone it could be near. A point outside the city's bounds gets the
    // nearest cells: a zone near the edge reaches a little past them.
    bool inside = false;
    zoneGrid_.forCells(GrowingBox{p, p}.grown(std::max(margin, 0.0F)),
                       [this, &inside, p, margin](const std::vector<std::size_t>& cell) {
                           inside = inside || std::ranges::any_of(cell, [&](std::size_t z) {
                                        return depthIn(zones_[z], p) < margin;
                                    });
                       });
    return inside;
}

std::vector<std::size_t> JunctionZones::zonesAt(Vec2 p, float margin) const {
    // As in contains(). A big zone is filed in several cells, so the
    // same zone can turn up more than once. The sort and unique below keep
    // one of each.
    std::vector<std::size_t> found;
    zoneGrid_.forCells(GrowingBox{p, p}.grown(std::max(margin, 0.0F)),
                       [this, &found, p, margin](const std::vector<std::size_t>& cell) {
                           for (const std::size_t z : cell) {
                               if (depthIn(zones_[z], p) < margin) {
                                   found.push_back(z);
                               }
                           }
                       });
    std::ranges::sort(found);
    const auto repeats = std::ranges::unique(found);
    found.erase(repeats.begin(), repeats.end());
    return found;
}

// --- Where a path meets a zone ------------------------------------------------------

std::optional<ZoneCrossing> crossZone(const JunctionZone& zone, std::span<const PathPoint> path,
                                      std::span<const float> stations, float from) {
    if (path.empty() || stations.size() != path.size() || std::isnan(from)) {
        return std::nullopt;
    }
    std::optional<float> in;
    float before = depthIn(zone, path.front().point);
    if (before < 0.0F) {
        in = stations.front();
    }
    for (std::size_t i = 1; i < path.size(); ++i) {
        const float depth = depthIn(zone, path[i].point);
        if (!in && depth < 0.0F) {
            in = crossingStation(stations[i - 1], stations[i], before, depth);
        } else if (in && depth >= 0.0F) {
            const float out = crossingStation(stations[i - 1], stations[i], before, depth);
            if (out > from) {
                return ZoneCrossing{.in = *in, .out = out};
            }
            in.reset(); // a stretch that ends before `from`: look for the next one
        }
        before = depth;
    }
    if (in) {
        return ZoneCrossing{.in = *in, .out = stations.back()};
    }
    return std::nullopt;
}

std::vector<ZonePass> zonesAhead(const JunctionZones& zones, const Routes& routes,
                                 const TrafficAgent& agent, std::span<const float> stations,
                                 float rear) {
    std::vector<ZonePass> passes;
    const std::span<const RoadEdge> edges = routes.edges();
    if (agent.edge >= edges.size() || stations.size() != agent.path.size()) {
        return passes;
    }
    // The zones of the route in the window, each with the edge that arrives
    // there. The first junction is where the car's lane starts: the car may
    // still be in it. The edge that arrived there is out of the window.
    struct RouteZone {
        std::size_t zone = 0;
        std::optional<std::size_t> arriving;
        bool atStart = false; // the junction where the car's lane starts
        // A bend lies on one lane. So it only counts where the window runs
        // along that lane: from the lane's first point to the next lane's.
        bool bend = false;
        float laneFrom = -kInfinity;
        float laneTo = kInfinity;
    };
    std::vector<RouteZone> route;
    if (const std::optional<std::size_t> zone = zones.zoneOf(edges[agent.edge].from)) {
        route.push_back({.zone = *zone, .atStart = true});
    }
    // Where the lane ahead number k starts in the window, or infinity.
    const auto laneStart = [&](std::size_t k) {
        const bool known =
            k < agent.lanesAhead.size() && agent.lanesAhead[k].firstPoint < stations.size();
        return known ? stations[agent.lanesAhead[k].firstPoint] : kInfinity;
    };
    const auto addLane = [&](std::size_t edge, float from, float to) {
        for (const std::size_t bend : zones.bendsOf(edge)) {
            route.push_back(
                {.zone = bend, .arriving = edge, .bend = true, .laneFrom = from, .laneTo = to});
        }
        if (const std::optional<std::size_t> zone = zones.zoneOf(edges[edge].to)) {
            route.push_back({.zone = *zone, .arriving = edge});
        }
    };
    addLane(agent.edge, -kInfinity, laneStart(0));
    for (std::size_t k = 0; k < agent.lanesAhead.size(); ++k) {
        if (agent.lanesAhead[k].edge < edges.size()) {
            addLane(agent.lanesAhead[k].edge, laneStart(k), laneStart(k + 1));
        }
    }
    // Each zone's stretch must end past this. It is the last zone's entry,
    // not its exit: two zones can overlap, and the next one may start inside
    // the last one.
    float cursor = 0.0F;
    for (const RouteZone& at : route) {
        const std::optional<ZoneCrossing> crossing =
            crossZone(zones.zones()[at.zone], agent.path, stations, std::max(cursor, at.laneFrom));
        if (at.atStart && (!crossing || crossing->in > rear)) {
            // The car is not in the junction where its lane starts. A
            // stretch farther on is a later visit, on a route that comes
            // back there. It comes up again when the route gets there.
            continue;
        }
        if (at.bend && (!crossing || !(crossing->in < at.laneTo))) {
            // A bend of the car's own lane that the window dropped behind
            // it, or a later visit on a route that comes back.
            continue;
        }
        if (!crossing) {
            break; // the window ends before this zone
        }
        if (crossing->out <= rear) {
            cursor = crossing->out; // the car has left this zone
            continue;
        }
        passes.push_back({.zone = at.zone, .crossing = *crossing, .fromEdge = at.arriving});
        cursor = crossing->in;
    }
    return passes;
}

std::size_t groupSize(std::span<const ZonePass> passes) {
    if (passes.empty()) {
        return 0;
    }
    std::size_t size = 1;
    while (size < passes.size() &&
           passes[size].crossing.in - passes[size - 1].crossing.out < kChainRoom) {
        ++size;
    }
    return size;
}

bool groupEnds(std::span<const ZonePass> passes, float pathEnd) {
    const std::size_t size = groupSize(passes);
    return size < passes.size() || size == 0 ||
           pathEnd - passes[size - 1].crossing.out >= kChainRoom;
}

std::vector<Vec2> pathStretch(std::span<const PathPoint> path, std::span<const float> stations,
                              float from, float to) {
    std::vector<Vec2> points;
    if (path.empty() || stations.size() != path.size() || !(from <= to)) {
        return points;
    }
    points.push_back(pointAlongPath(path, from));
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (stations[i] > from && stations[i] < to) {
            points.push_back(path[i].point);
        }
    }
    points.push_back(pointAlongPath(path, to));
    return points;
}

// --- Conflicts ------------------------------------------------------------------

bool aheadOnTrack(std::span<const Vec2> track, std::span<const Vec2> other) {
    if (track.size() < 2 || other.size() < 2) {
        return false;
    }
    // Which way the other track starts: toward its first point that lies at
    // least a meter on. The points of a track can lie very close together
    // near its ends, and a tiny step has no clear direction.
    const Vec2 start = other.front();
    Vec2 toward = other.back();
    for (const Vec2 p : other.subspan(1)) {
        if (lengthOf(sub(p, start)) >= 1.0F) {
            toward = p;
            break;
        }
    }
    const Vec2 step = sub(toward, start);
    const float stepLength = lengthOf(step);
    if (!(stepLength > 0.0F)) {
        return false;
    }
    // The segment of `track` closest to that start.
    float closest = kInfinity;
    Vec2 there;
    for (std::size_t i = 0; i + 1 < track.size(); ++i) {
        const float gap = pointToSegment(start, track[i], track[i + 1]);
        if (gap < closest) {
            closest = gap;
            there = sub(track[i + 1], track[i]);
        }
    }
    const float thereLength = lengthOf(there);
    if (!(closest <= kFollowGap) || !(thereLength > 0.0F)) {
        return false;
    }
    return dot(step, there) >= kFollowCosine * stepLength * thereLength;
}

float trackGap(std::span<const Vec2> a, std::span<const Vec2> b) {
    if (a.empty() || b.empty()) {
        return kInfinity;
    }
    float gap = kInfinity;
    const std::size_t aSegments = std::max<std::size_t>(a.size() - 1, 1);
    const std::size_t bSegments = std::max<std::size_t>(b.size() - 1, 1);
    for (std::size_t i = 0; i < aSegments; ++i) {
        for (std::size_t j = 0; j < bSegments; ++j) {
            gap = std::min(gap, segmentGap(a[i], a[std::min(i + 1, a.size() - 1)], b[j],
                                           b[std::min(j + 1, b.size() - 1)]));
        }
    }
    return gap;
}

// --- The rules ------------------------------------------------------------------

float comfortStop(float speed) {
    const float v = std::max(speed, 0.0F);
    return v * v / (2.0F * kComfortBrake);
}

bool asksAt(float toLine, float speed) {
    return toLine <= comfortStop(speed) + kAskMargin;
}

bool nearZone(float toLine, float speed) {
    const float v = std::max(speed, 0.0F);
    // A NaN distance fails both tests, so the zone would never judge the
    // car. Count it as near instead: that only ever makes a car wait.
    return std::isnan(toLine) ||
           toLine <= std::max(comfortStop(v) + kAskMargin, v * kMainRoadSeconds);
}

bool clearlyFirst(const ZoneCar& car, const ZoneCar& other) {
    return car.secondsToZone + kFirstSeconds <= other.secondsToZone;
}

Vec2 personLater(Vec2 position, Vec2 velocity) {
    if (!isFinite(velocity)) {
        return position;
    }
    return add(position, scaled(velocity, kWayPersonSeconds));
}

std::vector<ZoneVerdict> judgeZone(std::span<const ZoneCar> cars) {
    const std::size_t count = cars.size();
    std::vector<ZoneVerdict> verdicts(count);

    // Conflicts, worked out once for each pair as they are needed: 0 not
    // known yet, 1 no, 2 yes.
    std::vector<std::uint8_t> known(count * count, 0);
    const auto conflict = [&](std::size_t a, std::size_t b) {
        if (cars[a].car == cars[b].car) {
            return false; // one car whose route crosses the zone twice
        }
        if (cars[a].fromEdge && cars[a].fromEdge == cars[b].fromEdge) {
            return false; // they follow each other through
        }
        std::uint8_t& answer = known[(a * count) + b];
        if (answer == 0) {
            const float room = cars[a].detour || cars[b].detour ? kDetourConflictGap : kConflictGap;
            answer = tracksConflict(cars[a].track, cars[b].track, room) ? 2 : 1;
            known[(b * count) + a] = answer;
        }
        return answer == 2;
    };
    const auto pastLine = [&cars](std::size_t k) { return cars[k].toLine <= 0.0F; };
    // A minor car that has waited long enough no longer gives way as one
    // (see "The watchdog" in the header).
    const auto aged = [&cars](std::size_t k) {
        return cars[k].minor && cars[k].waited >= kJunctionWatchdogSteps;
    };
    const auto givesWay = [&](std::size_t k) { return cars[k].minor && !aged(k); };

    // The line (rule 4). A car past its stop line comes first: it is in the
    // way already, so it should get out first. Then the cars that do not
    // give way as minor cars, then the one that began to ask first, then
    // the lower car index.
    std::vector<std::size_t> line;
    for (std::size_t k = 0; k < count; ++k) {
        if (cars[k].asking && !cars[k].committed) {
            line.push_back(k);
        }
    }
    std::ranges::sort(line, [&](std::size_t a, std::size_t b) {
        return std::tuple(!pastLine(a), givesWay(a), cars[a].askedAt, cars[a].car) <
               std::tuple(!pastLine(b), givesWay(b), cars[b].askedAt, cars[b].car);
    });

    // Who may be in the zone for the car judged now (rule 1): every
    // committed car, near or far.
    std::vector<std::size_t> inZone;
    for (std::size_t k = 0; k < count; ++k) {
        if (cars[k].committed) {
            inZone.push_back(k);
        }
    }

    // True if car k has to wait while car `other` goes through the zone. A
    // committed car that is already ahead on car k's way, on the same lane,
    // does not count: car k only follows it.
    // The same holds the other way round (#265). A push can leave car k in
    // the zone, ahead of another car on that car's way. That car only
    // follows car k, and the gap rule keeps it behind. So it does not count
    // either. If car k waited for it, each car would wait for the other one,
    // for good.
    const auto inWay = [&](std::size_t k, std::size_t other) {
        const ZoneCar& car = cars[k];
        const ZoneCar& o = cars[other];
        const bool followed = o.committed && o.inside && aheadOnTrack(car.track, o.track);
        const bool leads = car.inside && aheadOnTrack(o.track, car.track);
        return !followed && !leads && conflict(k, other);
    };

    // True if car k can drive off while car `other` stands where it is, and
    // `other` cannot hit it after that (see "Queues" in the header).
    const auto leavesBehind = [&](std::size_t k, std::size_t other) {
        // Car `other` may stand off its line, and at a slant. So car k needs
        // as much room as beside a car on a detour.
        const std::array<Vec2, 2> body{cars[other].rear, cars[other].front};
        if (tracksConflict(cars[k].ahead, body, kDetourConflictGap)) {
            return false; // too close to drive past it
        }
        // If their ways split and meet again at a later zone, `other` could
        // overtake car k. They come to that zone on different lanes, so
        // neither one follows the other there.
        return std::ranges::none_of(cars[k].later, [&](const ZonePass& p) {
            return std::ranges::any_of(cars[other].later, [&p](const ZonePass& q) {
                return p.zone == q.zone && p.fromEdge != q.fromEdge;
            });
        });
    };

    // True if the committed car `other` stands in a queue that cannot move
    // before car k does (see "Queues" in the header). It walks along the
    // queue, from each car to the one that it waits for. It looks at no more
    // than `count` cars: a longer walk means that the queue is a circle.
    const auto queueWaitsFor = [&](std::size_t other, std::size_t k) {
        std::optional<std::size_t> next = cars[other].waitsFor;
        for (std::size_t looked = 0; next && looked < count; ++looked) {
            const auto ahead = std::ranges::find(cars, *next, &ZoneCar::car);
            if (ahead == cars.end()) {
                return false; // not a car of this zone, so it may move at any moment
            }
            if (ahead->car == cars[k].car) {
                return true;
            }
            // A car that asks needs the rules to let it in, and they do not
            // do that while car k is in its way.
            const auto front = static_cast<std::size_t>(ahead - cars.begin());
            if (ahead->asking && !ahead->committed && inWay(front, k)) {
                return true;
            }
            next = ahead->waitsFor;
        }
        return false;
    };

    for (std::size_t place = 0; place < line.size(); ++place) {
        const std::size_t k = line[place];
        const ZoneCar& car = cars[k];
        // Rule 1. A committed car counts, unless it waits for this car. One
        // that is still far gets there later. The gap rule keeps it behind a
        // car that went in clearly before it.
        const auto blocksK = [&](std::size_t other) {
            const ZoneCar& o = cars[other];
            const bool goesFirst = !o.near && clearlyFirst(car, o);
            if (o.committed && (goesFirst || (queueWaitsFor(other, k) && leavesBehind(k, other)))) {
                return false;
            }
            return inWay(k, other);
        };
        const bool rule1 = std::ranges::none_of(inZone, blocksK);
        const bool rule2 = car.wayClear;
        // Rule 3 for a minor car. An aged minor car skips it (the watchdog).
        // It is still worked out for that car, to tell whether the watchdog
        // really let the car in.
        bool strictRule3 = true;
        if (car.minor) {
            strictRule3 = car.stoodAtLine >= kMinorStopSteps;
            for (std::size_t other = 0; other < count && strictRule3; ++other) {
                const ZoneCar& o = cars[other];
                const bool coming = !o.minor && !o.committed && o.toLine > 0.0F &&
                                    o.toLine <= o.speed * kMainRoadSeconds;
                if (other != k && coming && conflict(k, other)) {
                    strictRule3 = false; // a main-road car is about to come through
                }
            }
        }
        const bool rule3 = !givesWay(k) || strictRule3;
        // A car ahead whose own way is full cannot go yet. It does not hold
        // up the cars behind it.
        const bool rule4 = std::ranges::none_of(std::span(line).first(place), [&](std::size_t o) {
            return cars[o].wayClear && conflict(k, o);
        });
        // An aged car may be ahead of a car that does not give way only
        // because the watchdog moved it up the line. As a minor car, it
        // would wait for that car.
        const bool movedUp =
            aged(k) && std::ranges::any_of(std::span(line).subspan(place + 1), [&](std::size_t o) {
                return !givesWay(o) && pastLine(o) == pastLine(k) && cars[o].wayClear &&
                       conflict(k, o);
            });

        ZoneVerdict& verdict = verdicts[k];
        verdict.mayEnter = rule1 && rule2 && rule3 && rule4;
        // The watchdog let it in only if the rules for a minor car would
        // have held it.
        verdict.byWatchdog = verdict.mayEnter && aged(k) && (!strictRule3 || movedUp);
        // A car that goes, or that stands past its line, is in the zone for
        // every car after it in the line.
        if (verdict.mayEnter || pastLine(k)) {
            inZone.push_back(k);
        }
    }
    return verdicts;
}

// --- One car's pass through a group -----------------------------------------------

void notePass(JunctionPass& pass, const PassView& view, std::uint64_t step) {
    if (view.group.empty()) {
        pass = {};
        return;
    }
    const std::size_t first = view.group.front().zone;
    if (isCommitted(pass) && std::ranges::find(pass.committedTo, first) != pass.committedTo.end()) {
        // Still on its way through the zones it committed to. Its group
        // hardly ever grows now: before a car asks, it sees its group up to
        // the end (kMaxGroupAhead). A zone can still join if the group is
        // longer than that, or if a detour moves the car's path a little.
        // The car commits to that zone too, with no check by the rules. The
        // zone lies less than kChainRoom past one the car is in, so the car
        // has no room to stop before it. From now on, the car counts as
        // committed there, so no other car goes in across its track (rule 1).
        std::vector<std::size_t> zones;
        zones.reserve(view.group.size());
        for (const ZonePass& p : view.group) {
            zones.push_back(p.zone);
        }
        pass.committedTo = std::move(zones);
        pass.zone = first;
        return;
    }
    if (pass.zone != first || isCommitted(pass)) {
        pass = JunctionPass{.zone = first};
    }
    if (!pass.asking && asksAt(view.toLine, view.speed)) {
        pass.asking = true;
        pass.askedAt = step;
    }
    // Once it has stood long enough, it keeps that for the rest of the pass.
    // A minor car that a main-road car stops again need not wait 1 s more.
    if (pass.stoodAtLine < kMinorStopSteps) {
        const bool standsAtLine = view.speed <= kCarStopSpeed && view.toLine <= kAtLineReach;
        pass.stoodAtLine = standsAtLine ? pass.stoodAtLine + 1 : 0;
    }
}

bool takeVerdict(JunctionPass& pass, std::span<const ZonePass> group, bool mayEnter,
                 bool byWatchdog, float toLine, float speed) {
    if (!pass.zone || !pass.asking || isCommitted(pass) || !mayEnter) {
        return false;
    }
    if (toLine > comfortStop(speed) + kCommitMargin) {
        return false; // it may still stop, so the next step judges it again
    }
    for (const ZonePass& p : group) {
        pass.committedTo.push_back(p.zone);
    }
    if (byWatchdog && !pass.timedOut) {
        pass.timedOut = true;
        return true;
    }
    return false;
}

} // namespace haganav::core
