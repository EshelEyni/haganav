#include "core/traffic/routes.hpp"

#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/street_index.hpp"
#include "core/math.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Routes::moveEnds() asks the turns this many times what they still want.
constexpr int kTurnRounds = 2;

// Points closer than this are one point. A segment needs a direction.
// lanes.cpp uses the same rule.
constexpr float kMinSegment = 0.01F;

// kSharpTurnDegrees in radians, the unit std::atan2 works in.
constexpr float kSharpTurn = kSharpTurnDegrees * std::numbers::pi_v<float> / 180.0F;

// A turn's curve is first drawn as a fine line of short pieces, about this
// long. The fine line is what gets measured and sampled.
constexpr float kFinePiece = 0.1F; // meters
constexpr int kMaxFinePieces = 4096;

constexpr float kInfinity = std::numeric_limits<float>::infinity();

// How far outside a road the routes' RoadCover measures. It only needs to
// tell whether a point is more than kMaxTurnOffRoad outside. A point farther
// out than the reach measures as just the reach, so the reach must be more.
constexpr float kCoverReach = 2.0F * kMaxTurnOffRoad; // meters
static_assert(kCoverReach > kMaxTurnOffRoad);

// + when b points to the left of a.
float cross(Vec2 a, Vec2 b) {
    return (a.x * b.y) - (a.y * b.x);
}

// How far a car turns to go from direction a to direction b, in radians:
// 0 is straight on, pi is a U-turn. Left and right count the same.
float turnAngle(Vec2 a, Vec2 b) {
    return std::abs(std::atan2(cross(a, b), dot(a, b)));
}

// The distance along a line from its first point to each of its points.
std::vector<float> stationsOf(std::span<const Vec2> line) {
    std::vector<float> stations;
    stations.reserve(line.size());
    float total = 0.0F;
    for (std::size_t i = 0; i < line.size(); ++i) {
        if (i > 0) {
            total += lengthOf(sub(line[i], line[i - 1]));
        }
        stations.push_back(total);
    }
    return stations;
}

// A place on a line: a point, and the way the line runs there.
struct LinePlace {
    Vec2 point;
    Vec2 direction; // one meter long
};

// The place `station` meters along the line. At a corner point, a station
// could belong to the segment before the corner or the one after it.
// `arriving` picks the one before, which is the way a car comes in.
LinePlace placeAt(std::span<const Vec2> line, std::span<const float> stations, float station,
                  bool arriving) {
    std::size_t segment = 0;
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        if (stations[i + 1] - stations[i] < kMinSegment) {
            continue; // too short to have a direction
        }
        segment = i; // the last real segment so far: a station past the end uses it
        const bool inside = arriving ? station <= stations[i + 1] : station < stations[i + 1];
        if (inside) {
            break;
        }
    }
    const Vec2 a = line[segment];
    const Vec2 b = line[segment + 1];
    const float segmentLength = stations[segment + 1] - stations[segment];
    if (!(segmentLength > 0.0F)) {
        return {.point = a, .direction = {}}; // a line with no length has no direction
    }
    const float t = (station - stations[segment]) / segmentLength;
    // lerp() at t = 1 can miss b by a rounding error. A route joins paths at
    // these points, so a corner point is taken exactly.
    Vec2 point = b;
    if (t <= 0.0F) {
        point = a;
    } else if (t < 1.0F) {
        point = lerp(a, b, t);
    }
    return {.point = point, .direction = unit(sub(b, a))};
}

// The point `station` meters along the line, kept to the line's two ends.
// It finds the segment by binary search, so a long line stays fast.
Vec2 pointAt(std::span<const Vec2> line, std::span<const float> stations, float station) {
    // std::ranges::upper_bound finds the first station past `station`. The
    // segment that holds `station` ends there.
    const auto next = std::ranges::upper_bound(stations, station);
    if (next == stations.begin()) {
        return line.front();
    }
    if (next == stations.end()) {
        return line.back();
    }
    const auto i = static_cast<std::size_t>(std::distance(stations.begin(), next));
    const float t = (station - stations[i - 1]) / (stations[i] - stations[i - 1]);
    return lerp(line[i - 1], line[i], t);
}

// Where an edge's lane path starts and ends, and which way the lane runs
// at each end.
struct LaneEnds {
    LinePlace start;
    LinePlace end;
};

// The place, moved `shift` meters to the left of the way the lane runs there.
LinePlace movedLeft(LinePlace place, float shift) {
    if (shift != 0.0F) {
        place.point = add(place.point, scaled(leftOf(place.direction), shift));
    }
    return place;
}

LaneEnds endsOf(std::span<const Vec2> points, LaneTrim trim) {
    const std::vector<float> stations = stationsOf(points);
    return {.start = movedLeft(placeAt(points, stations, trim.start, false), trim.startShift),
            .end = movedLeft(placeAt(points, stations, trim.end, true), trim.endShift)};
}

// Drops the points beside the two ends of a lane path that the ends have moved
// past. The lane can have a corner right at its end. The end point and the
// point beside it then move to the side of two different directions, so the
// end can land beside that point, or behind it. The path would fold back on
// itself there.
void unfoldEnds(std::vector<Vec2>& line, const LaneEnds& ends) {
    // True if the piece from `from` to `to` points more than 45 degrees away
    // from the lane. A path that only slides over turns far less than that.
    const auto folds = [](Vec2 from, Vec2 to, Vec2 direction) {
        constexpr float kCos45 = 0.707F;
        const Vec2 piece = sub(to, from);
        return dot(piece, direction) <= kCos45 * lengthOf(piece);
    };
    while (line.size() > 2 && folds(line[0], line[1], ends.start.direction)) {
        line.erase(line.begin() + 1);
    }
    while (line.size() > 2 && folds(line[line.size() - 2], line.back(), ends.end.direction)) {
        line.erase(line.end() - 2);
    }
}

std::optional<LaneEnds> laneEnds(const Routes& routes, std::size_t edge) {
    const std::optional<LaneTrim> trim = routes.trim(edge);
    if (!trim) {
        return std::nullopt;
    }
    return endsOf(routes.lanes()[edge].points, *trim);
}

// The part of a lane between its trim's start and end, before any point
// moves to the side.
std::vector<Vec2> trimmedLine(std::span<const Vec2> points, std::span<const float> stations,
                              LaneTrim trim) {
    std::vector<Vec2> line{placeAt(points, stations, trim.start, false).point};
    if (trim.end <= trim.start) {
        return line; // a lane too short for its setbacks: just its middle point
    }
    // The lane's own corner points in between. One right next to a cut, or
    // right on top of the point before it, would make a tiny segment.
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const bool between =
            stations[i] > trim.start + kMinSegment && stations[i] < trim.end - kMinSegment;
        if (between && lengthOf(sub(points[i], line.back())) >= kMinSegment) {
            line.push_back(points[i]);
        }
    }
    line.push_back(placeAt(points, stations, trim.end, true).point);
    return line;
}

// The same line with points added, so no gap is longer than kPathStep.
// Every point of the line stays, so its shape does not change at all.
std::vector<Vec2> densified(std::span<const Vec2> line) {
    std::vector<Vec2> dense;
    if (line.empty()) {
        return dense;
    }
    dense.push_back(line.front());
    for (std::size_t i = 1; i < line.size(); ++i) {
        const Vec2 a = line[i - 1];
        const Vec2 b = line[i];
        const int pieces =
            std::max(1, static_cast<int>(std::ceil(lengthOf(sub(b, a)) / kPathStep)));
        for (int k = 1; k < pieces; ++k) {
            dense.push_back(lerp(a, b, static_cast<float>(k) / static_cast<float>(pieces)));
        }
        dense.push_back(b);
    }
    return dense;
}

// The radius of the circle through three points, in meters.
float radiusThrough(Vec2 a, Vec2 b, Vec2 c) {
    const float ab = lengthOf(sub(b, a));
    const float bc = lengthOf(sub(c, b));
    const float ca = lengthOf(sub(a, c));
    if (ab < kMinSegment || bc < kMinSegment) {
        return kInfinity; // at a path's end: nothing on one side to bend toward
    }
    if (ca < kMinSegment) {
        return 0.0F; // the path folds straight back: the tightest curve there is
    }
    // The circle through a triangle's corners has radius
    // (product of the sides) / (4 * area). The cross product is twice the area.
    const float twiceArea = std::abs(cross(sub(b, a), sub(c, a)));
    if (twiceArea <= 0.0F) {
        return kInfinity; // a straight line: a circle so big it never bends
    }
    return ab * bc * ca / (2.0F * twiceArea);
}

// Gives each point of the line its speed cap. See kLateralAccel in the header.
std::vector<PathPoint> withCaps(std::span<const Vec2> line, float limit) {
    const std::vector<float> stations = stationsOf(line);
    const float length = stations.empty() ? 0.0F : stations.back();
    std::vector<PathPoint> path;
    path.reserve(line.size());
    for (std::size_t i = 0; i < line.size(); ++i) {
        const Vec2 before = pointAt(line, stations, std::max(stations[i] - kCurveReach, 0.0F));
        const Vec2 after = pointAt(line, stations, std::min(stations[i] + kCurveReach, length));
        // sqrt(kLateralAccel * infinity) is infinity, so a straight line
        // keeps the plain limit.
        const float corner = std::sqrt(kLateralAccel * radiusThrough(before, line[i], after));
        path.push_back(
            {.point = line[i], .maxSpeed = std::min(limit, std::max(kMinCornerSpeed, corner))});
    }
    return path;
}

// A cubic Bezier curve at t, from 0 (the first control point) to 1 (the
// last). Each weight says how hard one control point pulls the curve at t.
// The four weights always add up to 1.
Vec2 bezierAt(const std::array<Vec2, 4>& controls, float t) {
    const float u = 1.0F - t;
    const Vec2 first = add(scaled(controls[0], u * u * u), scaled(controls[1], 3.0F * u * u * t));
    const Vec2 second = add(scaled(controls[2], 3.0F * u * t * t), scaled(controls[3], t * t * t));
    return add(first, second);
}

// The four control points of a turn's curve. Each inner control point lies
// along its lane's direction. So the curve leaves the in-lane and meets the
// out-lane with no kink.
std::array<Vec2, 4> turnControls(LinePlace start, LinePlace end) {
    const float handle = kTurnHandle * lengthOf(sub(end.point, start.point));
    return {start.point, add(start.point, scaled(start.direction, handle)),
            sub(end.point, scaled(end.direction, handle)), end.point};
}

// The curve, as points evenly spaced along it, at most kPathStep apart. The
// first and last points are exactly its first and last control points.
std::vector<Vec2> curveLine(const std::array<Vec2, 4>& controls) {
    // Equal steps of t do not give equal steps along the curve. So first
    // draw the curve as a fine line, then walk along that line in equal
    // steps. The curve is never longer than its control polygon, so this
    // many pieces makes each piece at most kFinePiece long.
    const float polygon = lengthOf(sub(controls[1], controls[0])) +
                          lengthOf(sub(controls[2], controls[1])) +
                          lengthOf(sub(controls[3], controls[2]));
    const int finePieces =
        std::clamp(static_cast<int>(std::ceil(polygon / kFinePiece)), 1, kMaxFinePieces);
    std::vector<Vec2> fine;
    fine.reserve(static_cast<std::size_t>(finePieces) + 1);
    for (int k = 0; k <= finePieces; ++k) {
        fine.push_back(bezierAt(controls, static_cast<float>(k) / static_cast<float>(finePieces)));
    }
    const std::vector<float> stations = stationsOf(fine);
    const float length = stations.back();

    const int pieces = std::max(1, static_cast<int>(std::ceil(length / kPathStep)));
    std::vector<Vec2> line{controls[0]};
    line.reserve(static_cast<std::size_t>(pieces) + 1);
    for (int k = 1; k < pieces; ++k) {
        const float station = length * static_cast<float>(k) / static_cast<float>(pieces);
        line.push_back(pointAt(fine, stations, station));
    }
    line.push_back(controls[3]);
    return line;
}

// The curves joined into one line. Each curve starts on the last point of
// the one before, so that point is not added twice.
std::vector<Vec2> chainLine(std::span<const std::array<Vec2, 4>> curves) {
    std::vector<Vec2> line;
    for (const std::array<Vec2, 4>& curve : curves) {
        const std::vector<Vec2> piece = curveLine(curve);
        line.insert(line.end(), line.empty() ? piece.begin() : std::next(piece.begin()),
                    piece.end());
    }
    return line;
}

// The shortest distance from a point to a line of points.
float distanceToLine(Vec2 p, std::span<const Vec2> line) {
    float nearest = line.empty() ? kInfinity : lengthOf(sub(p, line.front()));
    for (std::size_t i = 1; i < line.size(); ++i) {
        nearest = std::min(nearest, distanceToSegment(p, line[i - 1], line[i]));
    }
    return nearest;
}

// True when the curve never strays more than `gap` from the guide line, and
// passes within `gap` of each of the guide's inner points.
bool staysNear(const std::array<Vec2, 4>& curve, std::span<const Vec2> guide, float gap) {
    std::vector<Vec2> samples;
    samples.reserve(static_cast<std::size_t>(kRadiusSamples) + 1);
    for (int k = 0; k <= kRadiusSamples; ++k) {
        samples.push_back(
            bezierAt(curve, static_cast<float>(k) / static_cast<float>(kRadiusSamples)));
    }
    const auto onGuide = [&](Vec2 p) { return distanceToLine(p, guide) <= gap; };
    const auto onCurve = [&](Vec2 p) { return distanceToLine(p, samples) <= gap; };
    return std::ranges::all_of(samples, onGuide) &&
           std::ranges::all_of(guide.subspan(1, guide.size() - 2), onCurve);
}

// The radius of the tightest bend of all the curves, in meters.
float tightestOf(std::span<const std::array<Vec2, 4>> curves) {
    float tightest = kInfinity;
    for (const std::array<Vec2, 4>& curve : curves) {
        tightest = std::min(tightest, tightestRadius(curve));
    }
    return tightest;
}

// True when no point of the curve's line is more than kMaxTurnOffRoad
// outside every drivable road. It checks the same points a car follows.
bool staysOnRoads(const std::array<Vec2, 4>& curve, const RoadCover& cover) {
    return std::ranges::all_of(curveLine(curve),
                               [&](Vec2 p) { return cover.outside(p) <= kMaxTurnOffRoad; });
}

// The curves of a turn, in driving order: from `start`, through the middle
// point of each one-point lane, to `end`. See turnPath().
std::vector<std::array<Vec2, 4>> turnCurves(LinePlace start, std::span<const LinePlace> middles,
                                            LinePlace end, const RoadCover& cover) {
    const std::array<Vec2, 4> one = turnControls(start, end);
    if (middles.empty()) {
        return {one};
    }
    // The guide: the line from the turn's start, through each middle point,
    // to its end.
    std::vector<Vec2> guide{start.point};
    for (const LinePlace& middle : middles) {
        guide.push_back(middle.point);
    }
    guide.push_back(end.point);
    if (staysNear(one, guide, kThroughGap)) {
        return {one};
    }
    // A chain of curves, one from each guide point to the next. At a middle
    // point, the chain runs the way from the point before to the point after
    // (a "Catmull-Rom" direction). The lane's own way could point well off
    // the car's way, and make a hook. When the two points are the same,
    // there is no such way, so the chain runs the lane's own way.
    std::vector<LinePlace> places{start};
    for (std::size_t i = 0; i < middles.size(); ++i) {
        const Vec2 across = sub(guide[i + 2], guide[i]);
        const bool hasWay = lengthOf(across) >= kMinSegment;
        places.push_back(
            {.point = middles[i].point, .direction = hasWay ? unit(across) : middles[i].direction});
    }
    places.push_back(end);
    std::vector<std::array<Vec2, 4>> chain;
    chain.reserve(places.size() - 1);
    for (std::size_t i = 0; i + 1 < places.size(); ++i) {
        chain.push_back(turnControls(places[i], places[i + 1]));
    }
    // A chain too tight for a car would lose the turn. But the one curve may
    // stray a little past kThroughGap and still stay on the asphalt. Then it
    // is the turn (see kWideThroughGap and kMaxTurnOffRoad). The cheap check
    // goes first: staysOnRoads() looks at many more points.
    if (tightestOf(chain) < kMinChainRadius && staysNear(one, guide, kWideThroughGap) &&
        staysOnRoads(one, cover)) {
        return {one};
    }
    return chain;
}

// The same line, with each corner sharper than kSharpTurnDegrees rounded
// off by a turn curve (see kLaneCornerCut). The line's two end points stay
// exactly where they are, so the turns on either side still meet it.
std::vector<Vec2> roundedCorners(std::span<const Vec2> line) {
    if (line.size() < 3) {
        return {line.begin(), line.end()}; // no corner
    }
    std::vector<Vec2> rounded{line.front()};
    for (std::size_t i = 1; i + 1 < line.size(); ++i) {
        const Vec2 before = sub(line[i], line[i - 1]);
        const Vec2 after = sub(line[i + 1], line[i]);
        if (turnAngle(before, after) <= kSharpTurn) {
            rounded.push_back(line[i]);
            continue;
        }
        // Half of each segment at most, so two rounded corners never overlap.
        const float cut =
            std::min({kLaneCornerCut, lengthOf(before) / 2.0F, lengthOf(after) / 2.0F});
        const LinePlace start{.point = sub(line[i], scaled(unit(before), cut)),
                              .direction = unit(before)};
        const LinePlace end{.point = add(line[i], scaled(unit(after), cut)),
                            .direction = unit(after)};
        const std::vector<Vec2> curve = curveLine(turnControls(start, end));
        // When the corner before took the other half of the segment, the
        // curve starts on the last point. That point is not added twice.
        const bool sameStart = lengthOf(sub(curve.front(), rounded.back())) < kMinSegment;
        rounded.insert(rounded.end(), sameStart ? std::next(curve.begin()) : curve.begin(),
                       curve.end());
    }
    rounded.push_back(line.back());
    return rounded;
}

// The line a car follows along a lane, before it moves clear of any solid.
std::vector<Vec2> middleLine(std::span<const Vec2> points, LaneTrim trim) {
    return densified(roundedCorners(trimmedLine(points, stationsOf(points), trim)));
}

// Half the size of the car's box, kSolidClearance bigger on every side.
constexpr Vec2 kRoomyHalfSize{kCarHalfSize.x + kSolidClearance, kCarHalfSize.y + kSolidClearance};

// That box, at `center` and facing along `direction`.
TurnedBox roomyBox(Vec2 center, Vec2 direction) {
    return {.center = center,
            .halfSize = kRoomyHalfSize,
            .heading = std::atan2(direction.y, direction.x)};
}

// The three boxes that must stay clear at one point of a line (see "Keeping
// clear of buildings" in the header), before the point moves.
struct PointBoxes {
    Vec2 onPath;     // the car's center on the path
    Vec2 onChord;    // the car's center on the chord that cuts the bend
    Vec2 along;      // the path's direction there
    Vec2 chordAlong; // the chord's direction
    Vec2 noseAlong;  // the way the path ran kNoseLag before
    Vec2 side;       // the way "left" points there: + moves the point left
};

// Which way the line runs `station` meters along it. A station before its
// start counts as the start, and one past its end as the end.
Vec2 directionAt(std::span<const Vec2> line, std::span<const float> stations, float station) {
    constexpr float kReach = 0.5F; // meters, on each side
    const float at = std::clamp(station, std::min(kReach, stations.back()), stations.back());
    return unit(sub(pointAt(line, stations, at + kReach), pointAt(line, stations, at - kReach)));
}

// The boxes of point i. The chord runs between the points kSolidChordReach
// before and after it, kept to the line's two ends.
PointBoxes boxesAt(std::span<const Vec2> line, std::span<const float> stations, std::size_t i) {
    const float length = stations.back();
    const Vec2 before = pointAt(line, stations, std::max(stations[i] - kSolidChordReach, 0.0F));
    const Vec2 after = pointAt(line, stations, std::min(stations[i] + kSolidChordReach, length));
    // The direction at a point comes from its two neighbors, so a point at a
    // corner faces between its two segments. An end point has only one.
    const Vec2 along = unit(sub(line[std::min(i + 1, line.size() - 1)], line[i == 0 ? 0 : i - 1]));
    return {.onPath = line[i],
            .onChord = scaled(add(before, after), 0.5F),
            .along = along,
            .chordAlong = unit(sub(after, before)),
            .noseAlong = directionAt(line, stations, stations[i] - kNoseLag),
            .side = leftOf(along)};
}

// True if a solid may be near enough to touch one of the boxes. It asks about
// one square that holds all three, whichever way they face. Most points are
// far from every building, so this one question saves the three others.
bool solidNear(const PointBoxes& boxes, const CarSolidTest& touchesSolid) {
    const float reach = lengthOf(kRoomyHalfSize) + lengthOf(sub(boxes.onChord, boxes.onPath));
    return touchesSolid({.center = boxes.onPath, .halfSize = {reach, reach}, .heading = 0.0F});
}

// True if one of `boxes`, moved `shift` meters to the side, touches a solid.
bool blockedAt(const PointBoxes& boxes, float shift, const CarSolidTest& touchesSolid) {
    const Vec2 move = scaled(boxes.side, shift);
    return touchesSolid(roomyBox(add(boxes.onPath, move), boxes.along)) ||
           touchesSolid(roomyBox(add(boxes.onChord, move), boxes.chordAlong)) ||
           touchesSolid(roomyBox(add(boxes.onPath, move), boxes.noseAlong));
}

// The smallest shift to the side that clears the boxes of a point: + to
// the left, - to the right. 0 when they are clear already, or when no shift
// up to kMaxSolidPush clears them. At each size, the shift to the right is
// tried first. Israel drives on the right, so that keeps a car on its own
// side of the road when both work.
float neededShift(const PointBoxes& boxes, const CarSolidTest& touchesSolid,
                  const RoadCover* roads) {
    if (!solidNear(boxes, touchesSolid) || !blockedAt(boxes, 0.0F, touchesSolid)) {
        return 0.0F;
    }
    // How far out the car's center may go: half a car inside the curb. A
    // turn that cuts a corner may be farther out already.
    const float farthestOut =
        roads != nullptr ? std::max(roads->outside(boxes.onPath), -kCarHalfSize.y) : 0.0F;
    const auto clearAt = [&](float shift) {
        return (roads == nullptr ||
                roads->outside(add(boxes.onPath, scaled(boxes.side, shift))) <= farthestOut) &&
               !blockedAt(boxes, shift, touchesSolid);
    };
    const int steps = static_cast<int>(std::lround(kMaxSolidPush / kSolidPushStep));
    for (int k = 1; k <= steps; ++k) {
        const float size = static_cast<float>(k) * kSolidPushStep;
        if (clearAt(-size)) {
            return -size;
        }
        if (clearAt(size)) {
            return size;
        }
    }
    return 0.0F;
}

// The smallest shifts, all of one sign, that hold each needed shift for
// kSolidPushHold on both sides of its point, and change by no more than
// kSolidPushSlope per meter. A needed shift of the other sign counts as 0.
// `ends` holds the shifts that the line's two ends have already. The shifts
// there are at least that.
//
// The hold keeps the shift even all the way round a bend. Round a bend, the
// point at its apex often needs the most. If only that point moved that far,
// the bend would get sharper, and the car would cut it more.
//
// Two sweeps do the slope, one forward and one back. Each carries the
// biggest shift so far along, and lets it fall by the slope over each meter.
std::vector<float> slopedShifts(std::span<const float> needed, std::span<const float> stations,
                                EndShifts ends, float sign) {
    const std::size_t count = needed.size();
    std::vector<float> shifts(count, 0.0F);
    for (std::size_t i = 0; i < count; ++i) {
        float own = std::max(needed[i] * sign, 0.0F);
        if (i == 0) {
            own = std::max(own, ends.start * sign);
        }
        if (i + 1 == count) {
            own = std::max(own, ends.end * sign);
        }
        if (!(own > 0.0F)) {
            continue;
        }
        // Spread this point's shift to every point within the hold. The
        // stations grow along the line, so each walk stops at the first
        // point past the hold.
        for (std::size_t j = i; j < count && stations[j] - stations[i] <= kSolidPushHold; ++j) {
            shifts[j] = std::max(shifts[j], own);
        }
        // Back the other way, from point i down to point 0. The index counts
        // down from j = i + 1, so it stops at 0 without wrapping around.
        for (std::size_t j = i + 1; j > 0 && stations[i] - stations[j - 1] <= kSolidPushHold; --j) {
            shifts[j - 1] = std::max(shifts[j - 1], own);
        }
    }
    for (std::size_t i = 1; i < count; ++i) {
        const float fall = kSolidPushSlope * (stations[i] - stations[i - 1]);
        shifts[i] = std::max(shifts[i], shifts[i - 1] - fall);
    }
    for (std::size_t i = count - 1; i-- > 0;) {
        const float fall = kSolidPushSlope * (stations[i + 1] - stations[i]);
        shifts[i] = std::max(shifts[i], shifts[i + 1] - fall);
    }
    return shifts;
}

// How far each point of a line wants to move to its side (+ is left), and
// which way that side is.
struct LineShifts {
    std::vector<float> stations;
    std::vector<Vec2> sides;
    std::vector<float> shifts;
};

// The shifts that clear the whole line of solids, its ends too. `ends` is
// how far the ends have moved already. The line needs 2 points or more.
LineShifts wantedShifts(std::span<const Vec2> line, const CarSolidTest& touchesSolid,
                        EndShifts ends, const RoadCover* roads) {
    LineShifts wanted{.stations = stationsOf(line), .sides = {}, .shifts = {}};
    wanted.sides.reserve(line.size());
    std::vector<float> needed;
    needed.reserve(line.size());
    // 1. How far each point must move to clear its boxes.
    for (std::size_t i = 0; i < line.size(); ++i) {
        const PointBoxes boxes = boxesAt(line, wanted.stations, i);
        wanted.sides.push_back(boxes.side);
        needed.push_back(neededShift(boxes, touchesSolid, roads));
    }
    // 2. Smooth shifts that slide over and back. Where a shift to the left
    // meets one to the right, as in a narrow gap between two buildings, the
    // point moves by their difference.
    wanted.shifts = slopedShifts(needed, wanted.stations, ends, 1.0F);
    const std::vector<float> right = slopedShifts(needed, wanted.stations, ends, -1.0F);
    for (std::size_t i = 0; i < line.size(); ++i) {
        wanted.shifts[i] -= right[i];
    }
    return wanted;
}

// True when every point is a finite number.
bool allFinite(std::span<const Vec2> points) {
    return std::ranges::all_of(points, [](Vec2 p) { return isFinite(p); });
}

} // namespace

std::vector<Vec2> clearOfSolids(std::span<const Vec2> line, const CarSolidTest& touchesSolid,
                                EndShifts ends, const RoadCover* roads) {
    std::vector<Vec2> moved(line.begin(), line.end());
    if (line.size() < 2 || !touchesSolid) {
        return moved;
    }
    const LineShifts wanted = wantedShifts(line, touchesSolid, ends, roads);
    const float length = wanted.stations.back();
    for (std::size_t i = 0; i < line.size(); ++i) {
        // The ends move by `ends`, and no more. A shift too big to reach that
        // by an end is cut down to what the slope allows there.
        const float fromStart = kSolidPushSlope * wanted.stations[i];
        const float toEnd = kSolidPushSlope * (length - wanted.stations[i]);
        const float low = std::max(ends.start - fromStart, ends.end - toEnd);
        const float high = std::min(ends.start + fromStart, ends.end + toEnd);
        const float shift = std::max(low, std::min(wanted.shifts[i], high));
        if (shift != 0.0F) {
            moved[i] = add(line[i], scaled(wanted.sides[i], shift));
        }
    }
    return moved;
}

float tightestRadius(const std::array<Vec2, 4>& controls) {
    // The curve's velocity and acceleration at t, from the Bezier formula's
    // first and second derivatives. A circle that bends like the curve at t
    // has radius |velocity|^3 / |velocity x acceleration|.
    const Vec2 d0 = sub(controls[1], controls[0]);
    const Vec2 d1 = sub(controls[2], controls[1]);
    const Vec2 d2 = sub(controls[3], controls[2]);
    float tightest = kInfinity;
    Vec2 before{}; // the velocity at the sample before
    for (int k = 0; k <= kRadiusSamples; ++k) {
        const float t = static_cast<float>(k) / static_cast<float>(kRadiusSamples);
        const float u = 1.0F - t;
        const Vec2 velocity =
            scaled(add(add(scaled(d0, u * u), scaled(d1, 2.0F * u * t)), scaled(d2, t * t)), 3.0F);
        const Vec2 accel = scaled(add(scaled(sub(d1, d0), u), scaled(sub(d2, d1), t)), 6.0F);
        // A velocity that turns a quarter turn or more from one sample to the
        // next means the curve stopped and turned back in between. That is a
        // point with no radius at all, even if no sample lands on it. A curve
        // along one straight line that doubles back is like that, and its
        // cross product below is 0 everywhere.
        if (k > 0 && !(dot(before, velocity) > 0.0F)) {
            return 0.0F;
        }
        before = velocity;
        const float speed = lengthOf(velocity);
        const float bend = std::abs(cross(velocity, accel));
        if (bend > 0.0F) {
            tightest = std::min(tightest, speed * speed * speed / bend);
        } else if (!(speed > 0.0F)) {
            return 0.0F; // the curve stops here
        }
    }
    return tightest;
}

Routes::Routes(const CityMap& map, std::vector<Lane> lanes, CarSolidTest touchesSolid)
    : lanes_(std::move(lanes)), edges_(map.graph.edges), cover_(map, kCoverReach),
      touchesSolid_(std::move(touchesSolid)), facts_(edges_.size()),
      outEdges_(map.graph.nodes.size()), setbacks_(map.graph.nodes.size(), 0.0F) {
    const std::size_t nodeCount = map.graph.nodes.size();
    std::vector<std::vector<std::size_t>> inEdges(nodeCount);
    std::vector<float> laneLengths(edges_.size(), 0.0F);
    std::vector<Vec2> firstDirections(edges_.size());
    std::vector<Vec2> lastDirections(edges_.size());

    // 1. Keep each edge whose lane is fit to drive on.
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        const RoadEdge& edge = edges_[e];
        if (edge.from >= nodeCount || edge.to >= nodeCount || e >= lanes_.size()) {
            continue;
        }
        const Lane& lane = lanes_[e];
        // A speed cap must be a finite number, or the driver holds the car
        // still. So a lane with no proper limit cannot be driven.
        const bool limitOk = std::isfinite(lane.speedLimit) && lane.speedLimit > 0.0F;
        if (lane.edge != e || lane.points.size() < 2 || !limitOk || !allFinite(lane.points)) {
            continue;
        }
        const std::vector<float> stations = stationsOf(lane.points);
        const float length = stations.back();
        if (!std::isfinite(length) || length < kMinSegment) {
            continue;
        }
        facts_[e].hasLane = true;
        laneLengths[e] = length;
        firstDirections[e] = placeAt(lane.points, stations, 0.0F, false).direction;
        lastDirections[e] = placeAt(lane.points, stations, length, true).direction;
        outEdges_[edge.from].push_back(e);
        inEdges[edge.to].push_back(e);
    }

    // 2. Find each edge's reverse: the same road, back the other way. On a
    // closed road with two nodes, two edges of the road go from `to` back to
    // `from`. One goes on around the loop, and the other turns back along
    // the same stretch. The one that turns back starts out pointing the
    // most against the way this edge arrives.
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        if (!facts_[e].hasLane) {
            continue;
        }
        float mostAgainst = 0.0F; // a pair whose lanes do not run opposite ways never counts
        for (const std::size_t f : outEdges_[edges_[e].to]) {
            if (f == e || edges_[f].road != edges_[e].road || edges_[f].to != edges_[e].from) {
                continue;
            }
            const float along = dot(lastDirections[e], firstDirections[f]);
            if (along < mostAgainst) {
                mostAgainst = along;
                facts_[e].reverse = f;
            }
        }
    }

    // 3. Each node's setback. An edge and its reverse are one arm, so each
    // pair is counted once: as the edge that leaves the node.
    for (std::size_t node = 0; node < nodeCount; ++node) {
        const std::vector<std::size_t>& out = outEdges_[node];
        const auto pairs = std::ranges::count_if(
            out, [this](std::size_t e) { return facts_[e].reverse.has_value(); });
        const std::size_t arms =
            out.size() + inEdges[node].size() - static_cast<std::size_t>(pairs);
        // A bend sharper than kSharpTurnDegrees gets the junction setback.
        // With the short one, its turn would be too tight to drive.
        bool sharpBend = false;
        if (arms == 2) {
            for (const std::size_t in : inEdges[node]) {
                for (const std::size_t next : out) {
                    if (facts_[in].reverse != next &&
                        turnAngle(lastDirections[in], firstDirections[next]) > kSharpTurn) {
                        sharpBend = true;
                    }
                }
            }
        }
        if (arms >= 3 || sharpBend) {
            float widest = 0.0F;
            const auto widen = [&](std::span<const std::size_t> edgeList) {
                for (const std::size_t e : edgeList) {
                    const std::size_t road = edges_[e].road;
                    if (road < map.roads.size() && std::isfinite(map.roads[road].width)) {
                        widest = std::max(widest, map.roads[road].width);
                    }
                }
            };
            widen(out);
            widen(inEdges[node]);
            setbacks_[node] = std::clamp((widest / 2.0F) + kJunctionSetbackExtra,
                                         kMinJunctionSetback, kMaxJunctionSetback);
        } else if (arms == 2) {
            setbacks_[node] = kTwoArmSetback;
        }
    }

    // 4. Each lane's trim, from the setbacks at its two ends.
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        if (!facts_[e].hasLane) {
            continue;
        }
        const float length = laneLengths[e];
        const float startCut = setbacks_[edges_[e].from];
        const float endCut = setbacks_[edges_[e].to];
        if (length < startCut + endCut + kMinTrimmedLane) {
            facts_[e].trim = {.start = length / 2.0F, .end = length / 2.0F};
        } else {
            facts_[e].trim = {.start = startCut, .end = length - endCut};
        }
    }

    // 5. The ways on from each edge. Moving the lanes' ends away from the
    // solids changes the curves of the turns, so then the ways are found anew.
    findWays();
    if (moveEnds()) {
        findWays();
    }

    // 6. Which edges are usable. Start with every edge open to AI cars.
    // Then take away each edge with no way on into a usable edge. Taking one
    // away can leave an edge that leads into it with no way on, so that edge
    // is checked again. It ends when nothing changes. The order of the
    // checks does not change the answer: an edge is only taken away once
    // every way on from it is gone.
    // leadsInto[e] lists the edges with a way on into edge e.
    std::vector<std::vector<std::size_t>> leadsInto(edges_.size());
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        for (const WayOn& way : facts_[e].waysOn) {
            leadsInto[way.to].push_back(e);
        }
    }
    const auto hasWayOn = [this](std::size_t e) {
        return std::ranges::any_of(facts_[e].waysOn,
                                   [this](const WayOn& way) { return facts_[way.to].usable; });
    };
    std::vector<std::size_t> toCheck;
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        facts_[e].usable = facts_[e].hasLane && lanes_[e].aiAllowed;
        if (facts_[e].usable) {
            toCheck.push_back(e);
        }
    }
    while (!toCheck.empty()) {
        const std::size_t e = toCheck.back();
        toCheck.pop_back();
        if (!facts_[e].usable || hasWayOn(e)) {
            continue;
        }
        facts_[e].usable = false;
        for (const std::size_t before : leadsInto[e]) {
            if (facts_[before].usable) {
                toCheck.push_back(before);
            }
        }
    }
}

void Routes::findWays() {
    // A search walks out from the edge's end. It goes on through each
    // one-point lane it meets, and stops at each lane with a real path. Each
    // place it has reached is an edge, and the one-point lanes it went
    // through to get there.
    std::vector<LaneEnds> ends(edges_.size());
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        if (facts_[e].hasLane) {
            ends[e] = endsOf(lanes_[e].points, facts_[e].trim);
        }
    }
    const auto isOnePoint = [this](std::size_t e) {
        return !(facts_[e].trim.end > facts_[e].trim.start);
    };
    // Adds a way, unless the edge already has a way to the same lane through
    // as few one-point lanes or fewer. A second way to the same lane would
    // make pickWayOn() pick that lane twice as often.
    const auto addWay = [this](std::size_t e, WayOn way) {
        std::vector<WayOn>& ways = facts_[e].waysOn;
        const auto same = std::ranges::find(ways, way.to, &WayOn::to);
        if (same == ways.end()) {
            ways.push_back(std::move(way));
        } else if (way.through.size() < same->through.size()) {
            *same = std::move(way);
        }
    };
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        if (!facts_[e].hasLane) {
            continue;
        }
        facts_[e].waysOn.clear();
        std::vector<WayOn> reached{{.to = e, .through = {}}};
        while (!reached.empty()) {
            const WayOn at = std::move(reached.back());
            reached.pop_back();
            for (const std::size_t next : outEdges_[edges_[at.to].to]) {
                if (facts_[at.to].reverse == next) {
                    continue; // a U-turn
                }
                if (!isOnePoint(next)) {
                    // The same curves turnPath() draws for this way.
                    std::vector<LinePlace> middles;
                    middles.reserve(at.through.size());
                    for (const std::size_t lane : at.through) {
                        middles.push_back(ends[lane].start);
                    }
                    const std::vector<std::array<Vec2, 4>> curves =
                        turnCurves(ends[e].end, middles, ends[next].start, cover_);
                    const float needed = curves.size() > 1 ? kMinChainRadius : kMinTurnRadius;
                    if (tightestOf(curves) >= needed) {
                        addWay(e, {.to = next, .through = at.through});
                    }
                } else if (lanes_[next].aiAllowed && at.through.size() < kMaxThroughLanes) {
                    WayOn further{.to = next, .through = at.through};
                    further.through.push_back(next);
                    reached.push_back(std::move(further));
                }
            }
        }
    }
}

// How far the paths that meet at one end of a lane want that end to move.
// One path may want it farther to the left, and another farther to the right.
struct Routes::EndWants {
    float left = 0.0F;
    float right = 0.0F;

    void add(float shift) {
        left = std::max(left, shift);
        right = std::max(right, -shift);
    }
    // `now` moved by what they want. Where they pull both ways, it moves by
    // the difference.
    [[nodiscard]] float movedFrom(float now) const {
        return std::clamp(now + left - right, -kMaxSolidPush, kMaxSolidPush);
    }
};

bool Routes::moveEnds() {
    if (!touchesSolid_) {
        return false;
    }
    std::vector<EndWants> starts(edges_.size());
    std::vector<EndWants> ends(edges_.size());
    // 1. First each lane gets what its own path wants. This is most of it.
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        if (!hasAiPath(e)) {
            continue;
        }
        const std::vector<float> own =
            wantedShifts(middleLine(lanes_[e].points, facts_[e].trim), touchesSolid_, {}, &cover_)
                .shifts;
        starts[e].add(own.front());
        ends[e].add(own.back());
    }
    bool moved = applyWants(starts, ends);
    // 2. Then the turns between the moved ends. A turn that still comes too
    // close to a solid moves its two ends some more. That changes the other
    // turns there, so they are asked once more. A turn whose ends stayed
    // where they were would only give the same answer again, so it is skipped.
    std::vector<LaneTrim> asked(edges_.size()); // the trims of the last round
    for (int round = 0; round < kTurnRounds; ++round) {
        const auto sameEnds = [&](std::size_t from, std::size_t to) {
            return round > 0 && facts_[from].trim.endShift == asked[from].endShift &&
                   facts_[to].trim.startShift == asked[to].startShift;
        };
        std::ranges::fill(starts, EndWants{});
        std::ranges::fill(ends, EndWants{});
        for (std::size_t e = 0; e < edges_.size(); ++e) {
            if (!hasAiPath(e)) {
                continue;
            }
            for (const WayOn& way : facts_[e].waysOn) {
                if (hasAiPath(way.to) && !sameEnds(e, way.to)) {
                    addTurnWants(e, way, ends[e], starts[way.to]);
                }
            }
        }
        std::ranges::transform(facts_, asked.begin(), &EdgeFacts::trim);
        moved = applyWants(starts, ends) || moved;
    }
    return moved;
}

bool Routes::hasAiPath(std::size_t edge) const {
    const EdgeFacts& facts = facts_[edge];
    return facts.hasLane && lanes_[edge].aiAllowed && facts.trim.start < facts.trim.end;
}

void Routes::addTurnWants(std::size_t from, const WayOn& way, EndWants& end,
                          EndWants& start) const {
    std::vector<LinePlace> middles;
    middles.reserve(way.through.size());
    for (const std::size_t one : way.through) {
        middles.push_back(endsOf(lanes_[one].points, facts_[one].trim).start);
    }
    const LaneTrim& trim = facts_[way.to].trim;
    const LinePlace to = endsOf(lanes_[way.to].points, trim).start;
    std::vector<Vec2> line = chainLine(
        turnCurves(endsOf(lanes_[from].points, facts_[from].trim).end, middles, to, cover_));
    const std::size_t joint = line.size() - 1;
    // The first meters of the next lane belong to the turn, too: the car's
    // nose is still coming round there (see kNoseLag). The lane path keeps
    // the shift of its end for kSolidPushHold.
    const std::vector<Vec2> next = middleLine(lanes_[way.to].points, trim);
    const Vec2 shift = sub(to.point, next.front());
    float past = 0.0F;
    for (std::size_t i = 1; i < next.size() && past < kSolidPushHold; ++i) {
        past += lengthOf(sub(next[i], next[i - 1]));
        line.push_back(add(next[i], shift));
    }
    const std::vector<float> shifts = wantedShifts(line, touchesSolid_, {}, &cover_).shifts;
    end.add(shifts.front());
    start.add(shifts[joint]);
}

bool Routes::applyWants(std::span<const EndWants> starts, std::span<const EndWants> ends) {
    bool moved = false;
    for (std::size_t e = 0; e < edges_.size(); ++e) {
        LaneTrim& trim = facts_[e].trim;
        const LaneTrim before = trim;
        trim.startShift = starts[e].movedFrom(trim.startShift);
        trim.endShift = ends[e].movedFrom(trim.endShift);
        // A lane path slides over by the slope at most. So the two ends of a
        // short lane cannot move very far apart. The one that moves less
        // then moves as far as it takes.
        const float apart = kSolidPushSlope * (trim.end - trim.start);
        float& less =
            std::abs(trim.startShift) < std::abs(trim.endShift) ? trim.startShift : trim.endShift;
        const float more = &less == &trim.startShift ? trim.endShift : trim.startShift;
        less = std::clamp(less, more - apart, more + apart);
        moved = moved || trim.startShift != before.startShift || trim.endShift != before.endShift;
    }
    return moved;
}

std::span<const std::size_t> Routes::outEdges(std::size_t node) const {
    if (node >= outEdges_.size()) {
        return {};
    }
    return outEdges_[node];
}

float Routes::setback(std::size_t node) const {
    return node < setbacks_.size() ? setbacks_[node] : 0.0F;
}

bool Routes::usable(std::size_t edge) const {
    return edge < facts_.size() && facts_[edge].usable;
}

std::span<const WayOn> Routes::waysOn(std::size_t edge) const {
    if (edge >= facts_.size()) {
        return {};
    }
    return facts_[edge].waysOn;
}

std::optional<std::size_t> Routes::reverseOf(std::size_t edge) const {
    if (edge >= facts_.size()) {
        return std::nullopt;
    }
    return facts_[edge].reverse;
}

std::optional<LaneTrim> Routes::trim(std::size_t edge) const {
    if (edge >= facts_.size() || !facts_[edge].hasLane) {
        return std::nullopt;
    }
    return facts_[edge].trim;
}

std::vector<PathPoint> lanePath(const Routes& routes, std::size_t edge) {
    const std::optional<LaneTrim> trim = routes.trim(edge);
    if (!trim) {
        return {};
    }
    const Lane& lane = routes.lanes()[edge];
    std::vector<Vec2> line =
        clearOfSolids(middleLine(lane.points, *trim), routes.solidTest(),
                      {.start = trim->startShift, .end = trim->endShift}, &routes.cover());
    // The turns on either side start and end at laneEnds(). This takes the
    // very same points, to the last bit, so the paths meet with no gap.
    const LaneEnds ends = endsOf(lane.points, *trim);
    line.front() = ends.start.point;
    line.back() = ends.end.point;
    unfoldEnds(line, ends);
    // A line moved out round a bend gets longer, so its points can drift
    // more than kPathStep apart. densified() fills such gaps again.
    return withCaps(densified(line), lane.speedLimit);
}

std::vector<PathPoint> turnPath(const Routes& routes, std::size_t inEdge, std::size_t outEdge,
                                std::span<const std::size_t> through) {
    const std::optional<LaneEnds> in = laneEnds(routes, inEdge);
    const std::optional<LaneEnds> out = laneEnds(routes, outEdge);
    if (!in || !out) {
        return {};
    }
    // Each edge must start where the one before it ends. The lowest speed
    // limit of them all is the turn's limit.
    float limit = std::min(routes.lanes()[inEdge].speedLimit, routes.lanes()[outEdge].speedLimit);
    std::vector<LinePlace> middles;
    middles.reserve(through.size());
    std::size_t last = inEdge;
    for (const std::size_t edge : through) {
        const std::optional<LaneTrim> trim = routes.trim(edge);
        // Each `through` edge must be a one-point lane. A turn over a lane
        // with a real path would skip that path.
        if (!trim || trim->end > trim->start ||
            routes.edges()[last].to != routes.edges()[edge].from) {
            return {};
        }
        middles.push_back(endsOf(routes.lanes()[edge].points, *trim).start);
        limit = std::min(limit, routes.lanes()[edge].speedLimit);
        last = edge;
    }
    if (routes.edges()[last].to != routes.edges()[outEdge].from) {
        return {};
    }
    if (turnAngle(in->end.direction, out->start.direction) > kSharpTurn) {
        limit = std::min(limit, kSharpTurnSpeed);
    }
    const std::vector<Vec2> line =
        chainLine(turnCurves(in->end, middles, out->start, routes.cover()));
    return withCaps(densified(clearOfSolids(line, routes.solidTest(), {}, &routes.cover())), limit);
}

std::optional<WayOn> pickWayOn(const Routes& routes, std::size_t edge, Mulberry32& rng) {
    const std::optional<LaneEnds> in = laneEnds(routes, edge);
    if (!in) {
        return std::nullopt;
    }
    // Each candidate with its weight. A node has only a few arms.
    std::vector<std::pair<const WayOn*, std::size_t>> candidates;
    std::size_t total = 0;
    for (const WayOn& way : routes.waysOn(edge)) {
        if (!routes.usable(way.to)) {
            continue;
        }
        // A usable edge always has a lane, so laneEnds() gives a value here.
        const std::optional<LaneEnds> out = laneEnds(routes, way.to);
        if (!out) {
            continue;
        }
        const bool nearlyStraight = turnAngle(in->end.direction, out->start.direction) < kSharpTurn;
        const std::size_t weight = nearlyStraight ? kStraightWeight : kTurnWeight;
        candidates.emplace_back(&way, weight);
        total += weight;
    }
    if (total == 0) {
        return std::nullopt;
    }

    // Roll a number from 0 to total - 1, then walk the candidates. Each one
    // takes as many numbers as its weight.
    std::size_t roll = rng.below(total);
    for (const auto& [way, weight] : candidates) {
        if (roll < weight) {
            return *way;
        }
        roll -= weight;
    }
    return std::nullopt; // not reached: the rolls add up to `total`
}

} // namespace haganav::core
