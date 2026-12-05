#include "core/people/walk_network.hpp"

#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Points closer than this are one point, in meters.
constexpr float kSamePoint = 0.01F;
// Two directions count as parallel when the sine of the angle between them
// is below this. Parallel lines never cross.
constexpr float kParallelSine = 1e-6F;
// The sidewalk ribbon cuts a corner short where its road turns sharper than
// 120 degrees (makeRibbon in street_details.cpp). The side lines do the same,
// so they stay in the middle of the paving.
constexpr float kMinMiterCosine = 0.5F;

// ---- small geometry ---------------------------------------------------------

// The z part of the 3D cross product of two ground vectors. It is positive
// when b points counter-clockwise from a, and 0 when they are parallel.
float crossProduct(Vec2 a, Vec2 b) {
    return (a.x * b.y) - (a.y * b.x);
}

// How far along the segment a-b (0 to 1) lies the point closest to p.
float closestOnSegment(Vec2 p, Vec2 a, Vec2 b) {
    const Vec2 ab = sub(b, a);
    const float lengthSquared = dot(ab, ab);
    if (!(lengthSquared > 0.0F)) {
        return 0.0F;
    }
    return std::clamp(dot(sub(p, a), ab) / lengthSquared, 0.0F, 1.0F);
}

float distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    return lengthOf(sub(p, lerp(a, b, closestOnSegment(p, a, b))));
}

float polylineLength(std::span<const Vec2> points) {
    float length = 0.0F;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += lengthOf(sub(points[i], points[i - 1]));
    }
    return length;
}

// ---- lines ------------------------------------------------------------------

// A polyline with each point's distance along it (its station).
struct Line {
    std::vector<Vec2> points;
    std::vector<float> stations; // meters from the first point

    [[nodiscard]] float length() const { return stations.empty() ? 0.0F : stations.back(); }
};

// A line through `points`. A point that repeats the one before it is left
// out, because a segment needs a direction.
Line makeLine(std::span<const Vec2> points) {
    Line line;
    for (const Vec2 p : points) {
        if (line.points.empty()) {
            line.stations.push_back(0.0F);
        } else {
            const float step = lengthOf(sub(p, line.points.back()));
            if (step < kSamePoint) {
                continue;
            }
            line.stations.push_back(line.stations.back() + step);
        }
        line.points.push_back(p);
    }
    return line;
}

// The same line, walked from its other end. Station s on the result is
// station length - s on the original, exactly.
Line reversed(const Line& line) {
    Line back;
    back.points.assign(line.points.rbegin(), line.points.rend());
    const float length = line.length();
    for (auto s = line.stations.rbegin(); s != line.stations.rend(); ++s) {
        back.stations.push_back(length - *s);
    }
    return back;
}

// The point at station `s`. A station past an end gives that end.
Vec2 pointAt(const Line& line, float s) {
    if (line.points.size() < 2) {
        return line.points.empty() ? Vec2{} : line.points.front();
    }
    // upper_bound finds the first station past s. The segment starts one before it.
    const auto next = std::ranges::upper_bound(line.stations, s);
    std::size_t i = next == line.stations.begin()
                        ? 0
                        : static_cast<std::size_t>(next - line.stations.begin()) - 1;
    i = std::min(i, line.points.size() - 2);
    const float span = line.stations[i + 1] - line.stations[i];
    return lerp(line.points[i], line.points[i + 1],
                std::clamp((s - line.stations[i]) / span, 0.0F, 1.0F));
}

// The part of a line from station s0 to station s1, which starts at `first`
// and ends at `last`. Those are the points at s0 and s1, or the nodes there.
std::vector<Vec2> slice(const Line& line, float s0, float s1, Vec2 first, Vec2 last) {
    std::vector<Vec2> points{first};
    for (std::size_t i = 0; i < line.points.size(); ++i) {
        if (line.stations[i] > s0 + kSamePoint && line.stations[i] < s1 - kSamePoint) {
            points.push_back(line.points[i]);
        }
    }
    points.push_back(last);
    return points;
}

// The lines `offset` meters to the left and to the right of a center line.
// Each corner is mitered like the sidewalk ribbon: it moves out along the
// middle of its two segments' normals, so the line keeps its distance from
// both segments.
std::pair<std::vector<Vec2>, std::vector<Vec2>> sideLines(const Line& center, float offset) {
    const std::vector<Vec2>& p = center.points;
    const std::size_t n = p.size();
    std::vector<Vec2> left;
    std::vector<Vec2> right;
    for (std::size_t i = 0; i < n; ++i) {
        // The left normals of the segments before and after point i. An end
        // point has only one segment, so it uses that one twice.
        const Vec2 after = i + 1 < n ? leftOf(unit(sub(p[i + 1], p[i]))) : Vec2{};
        const Vec2 before = i > 0 ? leftOf(unit(sub(p[i], p[i - 1]))) : after;
        const Vec2 next = i + 1 < n ? after : before;
        Vec2 middle = unit(add(before, next));
        float reach = offset;
        if (lengthOf(middle) == 0.0F) {
            middle = next; // the road turns right back
        } else {
            reach = offset / std::max(dot(middle, next), kMinMiterCosine);
        }
        left.push_back(add(p[i], scaled(middle, reach)));
        right.push_back(sub(p[i], scaled(middle, reach)));
    }
    return {std::move(left), std::move(right)};
}

// ---- pieces of road ---------------------------------------------------------

// The stretch of one road between two road graph nodes, with sidewalks.
struct Piece {
    std::size_t road = 0;
    std::size_t from = 0; // road graph nodes at its two ends
    std::size_t to = 0;
    Line center; // from `from` to `to`
};

// One piece for each pair of graph nodes that a road with sidewalks links.
// A two-way road has an edge each way, but it is one piece.
std::vector<Piece> findPieces(const CityMap& map) {
    const RoadGraph& graph = map.graph;
    // The key is (lower node, higher node, road), so both directions share
    // it. A std::map keeps its keys sorted, so the pieces come out in the
    // same order on every run. try_emplace keeps the first edge of each key.
    std::map<std::tuple<std::size_t, std::size_t, std::size_t>, std::size_t> edgeOfPiece;
    for (std::size_t e = 0; e < graph.edges.size(); ++e) {
        const RoadEdge& edge = graph.edges[e];
        if (edge.from == edge.to || edge.from >= graph.nodes.size() ||
            edge.to >= graph.nodes.size() || edge.road >= map.roads.size() ||
            !(streetStyle(map.roads[edge.road]).sidewalk > 0.0F)) {
            continue;
        }
        edgeOfPiece.try_emplace(
            {std::min(edge.from, edge.to), std::max(edge.from, edge.to), edge.road}, e);
    }
    std::vector<std::size_t> edges;
    edges.reserve(edgeOfPiece.size());
    for (const auto& [key, e] : edgeOfPiece) {
        edges.push_back(e);
    }
    const std::vector<std::vector<Vec2>> lines = edgeCenterLines(map, edges);
    std::vector<Piece> pieces;
    for (std::size_t k = 0; k < edges.size(); ++k) {
        const RoadEdge& edge = graph.edges[edges[k]];
        Line center = makeLine(lines[k]);
        if (center.points.size() >= 2) {
            pieces.push_back({edge.road, edge.from, edge.to, std::move(center)});
        }
    }
    return pieces;
}

// ---- side lines and corners -------------------------------------------------

// One side line of a piece, before the solids cut it.
struct SideLine {
    Line line; // from the piece's `from` node to its `to` node
    std::size_t road = 0;
    float start = 0.0F; // the part kept, in meters along `line`
    float end = 0.0F;
    // The network node at each end, once a corner sets it.
    std::optional<std::size_t> startNode;
    std::optional<std::size_t> endNode;
};

// One end of a side line.
struct LineEnd {
    std::size_t side = 0; // index into the side lines
    bool atStart = true;  // the line's start, or its end
};

// One arm of a graph node: a piece that leaves it.
struct Arm {
    float angle = 0.0F; // of the road leaving the node, in radians
    std::size_t piece = 0;
    LineEnd left; // the side line on the arm's left, looking out from the node
    LineEnd right;
};

// The nodes and links of a network as it is being built.
struct Parts {
    std::vector<Vec2> nodes;
    std::vector<WalkLink> links;

    std::size_t addNode(Vec2 p) {
        nodes.push_back(p);
        return nodes.size() - 1;
    }
};

// The side line that ends at `end`, walked out from that end.
Line outward(const std::vector<SideLine>& sides, LineEnd end) {
    const Line& line = sides[end.side].line;
    return end.atStart ? line : reversed(line);
}

// Cuts a side line `station` meters in from one end (0 cuts nothing), and
// gives that end its network node.
void setEnd(SideLine& side, bool atStart, float station, std::size_t node) {
    if (atStart) {
        side.start = std::max(side.start, station);
        side.startNode = node;
    } else {
        side.end = std::min(side.end, side.line.length() - station);
        side.endNode = node;
    }
}

struct Crossing {
    Vec2 point;
    float stationA = 0.0F; // meters along a
    float stationB = 0.0F; // meters along b
};

// Where the lines a and b first cross (first along a), within `reach`
// meters of `node`. Parallel segments do not cross.
std::optional<Crossing> findCrossing(const Line& a, const Line& b, Vec2 node, float reach) {
    std::optional<Crossing> best;
    for (std::size_t i = 0; i + 1 < a.points.size(); ++i) {
        const Vec2 p = a.points[i];
        const Vec2 r = sub(a.points[i + 1], p);
        if (distanceToSegment(node, p, a.points[i + 1]) > reach) {
            continue;
        }
        for (std::size_t j = 0; j + 1 < b.points.size(); ++j) {
            const Vec2 q = b.points[j];
            const Vec2 s = sub(b.points[j + 1], q);
            // The segments are p + t r and q + u s, with t and u from 0 to 1.
            const float denominator = crossProduct(r, s);
            if (std::abs(denominator) <= kParallelSine * lengthOf(r) * lengthOf(s)) {
                continue;
            }
            const Vec2 qp = sub(q, p);
            const float t = crossProduct(qp, s) / denominator;
            const float u = crossProduct(qp, r) / denominator;
            if (t < 0.0F || t > 1.0F || u < 0.0F || u > 1.0F) {
                continue;
            }
            const Vec2 point = add(p, scaled(r, t));
            if (lengthOf(sub(point, node)) > reach) {
                continue;
            }
            const Crossing crossing{point, lerp(a.stations[i], a.stations[i + 1], t),
                                    lerp(b.stations[j], b.stations[j + 1], u)};
            // std::tie compares the first values, and only on a tie the next.
            if (!best || std::tie(crossing.stationA, crossing.stationB) <
                             std::tie(best->stationA, best->stationB)) {
                best = crossing;
            }
        }
    }
    return best;
}

// Where the first segments of lines a and b meet, if both went on forever.
// The point lies `alongA` meters from a's first point, along a's first
// segment, and `alongB` meters along b's. A negative value means behind that
// line's end.
struct Meeting {
    float alongA = 0.0F;
    float alongB = 0.0F;
};

// There is no meeting point when the first segments are parallel.
std::optional<Meeting> firstSegmentsMeet(const Line& a, const Line& b) {
    const Vec2 a0 = a.points[0];
    const Vec2 b0 = b.points[0];
    const Vec2 da = unit(sub(a.points[1], a0));
    const Vec2 db = unit(sub(b.points[1], b0));
    // Solve a0 + u da = b0 + v db for u and v.
    const float denominator = crossProduct(da, db);
    if (std::abs(denominator) <= kParallelSine) {
        return std::nullopt;
    }
    const Vec2 w = sub(b0, a0);
    return Meeting{crossProduct(w, db) / denominator, crossProduct(w, da) / denominator};
}

// The way a Corner link goes from the end of line a to the end of line b.
//
// On the outer side of a bend, the two lines leave the node apart. Run back
// past their ends, they meet at the sidewalk's mitered corner, and the link
// goes through that point. The sidewalk ribbon cuts a corner short where its
// road turns sharper than 120 degrees: its corner then moves out only 2 times
// its distance from the center line, along the middle direction (makeRibbon
// in street_details.cpp). The link does the same. Elsewhere it is straight.
std::vector<Vec2> cornerPath(const Line& a, const Line& b, Vec2 node,
                             std::optional<Meeting> meeting) {
    const Vec2 endA = a.points.front();
    const Vec2 endB = b.points.front();
    std::vector<Vec2> path{endA};
    if (meeting && meeting->alongA < 0.0F && meeting->alongB < 0.0F) {
        const Vec2 da = unit(sub(a.points[1], endA));
        const Vec2 db = unit(sub(b.points[1], endB));
        const Vec2 miter = add(endA, scaled(da, meeting->alongA));
        const float farthest = std::max(lengthOf(sub(endA, node)), lengthOf(sub(endB, node)));
        const float cap = farthest / kMinMiterCosine;
        if (lengthOf(sub(miter, node)) <= cap) {
            path.push_back(miter);
        } else {
            // da and db point out along the two arms. Their sum points into
            // the narrow wedge between them, so minus the sum points out
            // around the bend.
            path.push_back(add(node, scaled(unit(scaled(add(da, db), -1.0F)), cap)));
        }
    }
    path.push_back(endB);
    return path;
}

// The shortest distance between two polylines. It is 0 where they cross.
float distanceBetweenPaths(std::span<const Vec2> a, std::span<const Vec2> b) {
    float shortest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < a.size(); ++i) {
        for (std::size_t j = 0; j + 1 < b.size(); ++j) {
            shortest = std::min(shortest, distanceBetweenSegments(a[i], a[i + 1], b[j], b[j + 1]));
        }
    }
    return shortest;
}

// One corner of a graph node: between arm A and the next arm B
// counter-clockwise from it.
struct CornerJoin {
    LineEnd a; // arm A's left side line
    LineEnd b; // arm B's right side line
    Vec2 node;
    std::size_t road = 0;          // arm A's road: a Corner link gets it
    std::span<const Vec2> centerA; // arm A's center line (its piece's)
    std::span<const Vec2> centerB; // arm B's center line
    float roadHalfWidth = 0.0F;    // half the narrower of the two roads
};

// Joins the side line at end `a` to the one at end `b` (see
// buildWalkNetwork). A new Corner link goes into `corners`, and new nodes
// into `parts`.
void joinCorner(std::vector<SideLine>& sides, const CornerJoin& join, Parts& parts,
                std::vector<WalkLink>& corners) {
    const LineEnd a = join.a;
    const LineEnd b = join.b;
    const Line lineA = outward(sides, a);
    const Line lineB = outward(sides, b);
    if (lineA.points.size() < 2 || lineB.points.size() < 2) {
        return; // a line with no length has no direction to join
    }
    // Both lines are cut where they cross. That point becomes one shared node.
    const auto cutAtCrossing = [&](const Crossing& crossing) {
        const std::size_t shared = parts.addNode(crossing.point);
        setEnd(sides[a.side], a.atStart, crossing.stationA, shared);
        setEnd(sides[b.side], b.atStart, crossing.stationB, shared);
    };
    if (const std::optional<Crossing> crossing =
            findCrossing(lineA, lineB, join.node, kCornerReach)) {
        cutAtCrossing(*crossing);
        return;
    }
    const Vec2 endA = lineA.points.front();
    const Vec2 endB = lineB.points.front();
    if (lengthOf(sub(endA, endB)) <= kSamePoint) {
        // The lines meet end to end, as where a straight road is split in two.
        const std::size_t shared = parts.addNode(lerp(endA, endB, 0.5F));
        setEnd(sides[a.side], a.atStart, 0.0F, shared);
        setEnd(sides[b.side], b.atStart, 0.0F, shared);
        return;
    }
    const std::optional<Meeting> meeting = firstSegmentsMeet(lineA, lineB);
    std::vector<Vec2> path = cornerPath(lineA, lineB, join.node, meeting);
    // A Corner link must keep off the two roads. So it stays at least half
    // the narrower road's width from both center lines. This rules out a
    // straight link across a sharp fork, which would run through the middle
    // of the junction. It also rules out a link over a short arm, where two
    // graph nodes stand a few meters apart. (The wider road's half width
    // would be too strict: where a narrow road meets a wide one, the narrow
    // road's own line already ends closer to the node than that.)
    const float clearance = std::min(distanceBetweenPaths(path, join.centerA),
                                     distanceBetweenPaths(path, join.centerB));
    if (clearance >= join.roadHalfWidth) {
        const std::size_t from = parts.addNode(endA);
        const std::size_t to = parts.addNode(endB);
        setEnd(sides[a.side], a.atStart, 0.0F, from);
        setEnd(sides[b.side], b.atStart, 0.0F, to);
        const float length = polylineLength(path);
        corners.push_back({from, to, WalkLinkKind::Corner, std::move(path), length, join.road});
        return;
    }
    // A sharp fork: the lines meet ahead of both ends, but farther out than
    // kCornerReach. Near the node, each line runs over the other arm's road.
    // So both are cut where they really cross, however far out that is.
    if (meeting && meeting->alongA > 0.0F && meeting->alongB > 0.0F) {
        if (const std::optional<Crossing> crossing =
                findCrossing(lineA, lineB, join.node, std::numeric_limits<float>::infinity())) {
            cutAtCrossing(*crossing);
        }
    }
    // Otherwise both ends stay open, like at a dead end.
}

// The arms of every graph node, each node's sorted counter-clockwise by angle.
std::vector<std::vector<Arm>> findArms(const RoadGraph& graph, std::span<const Piece> pieces) {
    std::vector<std::vector<Arm>> arms(graph.nodes.size());
    for (std::size_t p = 0; p < pieces.size(); ++p) {
        const std::vector<Vec2>& c = pieces[p].center.points;
        const std::size_t left = 2 * p; // left of the way from `from` to `to`
        const std::size_t right = left + 1;
        const Vec2 out = sub(c[1], c[0]);
        const Vec2 back = sub(c[c.size() - 2], c.back());
        // Looking out from the `to` end, left and right swap.
        arms[pieces[p].from].push_back(
            {std::atan2(out.y, out.x), p, LineEnd{left, true}, LineEnd{right, true}});
        arms[pieces[p].to].push_back(
            {std::atan2(back.y, back.x), p, LineEnd{right, false}, LineEnd{left, false}});
    }
    for (std::vector<Arm>& nodeArms : arms) {
        std::ranges::sort(nodeArms, [](const Arm& x, const Arm& y) {
            return std::tie(x.angle, x.piece) < std::tie(y.angle, y.piece);
        });
    }
    return arms;
}

// The side lines of every piece, cut and joined at the corners, as links.
// The Corner links come last.
Parts buildLines(const CityMap& map, std::span<const Piece> pieces) {
    // Side line 2p is on the left of piece p (going from `from` to `to`).
    // Side line 2p + 1 is on its right. findArms counts on this order.
    std::vector<SideLine> sides;
    sides.reserve(2 * pieces.size());
    for (const Piece& piece : pieces) {
        const Road& road = map.roads[piece.road];
        const float offset = (road.width / 2.0F) + (streetStyle(road).sidewalk / 2.0F);
        const auto [left, right] = sideLines(piece.center, offset);
        const auto addSide = [&](std::span<const Vec2> points) {
            SideLine& side = sides.emplace_back();
            side.line = makeLine(points);
            side.road = piece.road;
            side.end = side.line.length();
        };
        addSide(left);
        addSide(right);
    }

    Parts parts;
    std::vector<WalkLink> corners;
    const std::vector<std::vector<Arm>> arms = findArms(map.graph, pieces);
    for (std::size_t node = 0; node < arms.size(); ++node) {
        const std::vector<Arm>& nodeArms = arms[node];
        if (nodeArms.size() < 2) {
            continue; // no arm, or a dead end: it stays open
        }
        for (std::size_t i = 0; i < nodeArms.size(); ++i) {
            // Arm b is the next one counter-clockwise from arm a. The corner
            // between them is on a's left and on b's right.
            const Arm& a = nodeArms[i];
            const Arm& b = nodeArms[(i + 1) % nodeArms.size()];
            const std::size_t roadA = pieces[a.piece].road;
            const std::size_t roadB = pieces[b.piece].road;
            const float halfWidth = std::min(map.roads[roadA].width, map.roads[roadB].width) / 2.0F;
            const CornerJoin join{a.left,
                                  b.right,
                                  map.graph.nodes[node],
                                  roadA,
                                  pieces[a.piece].center.points,
                                  pieces[b.piece].center.points,
                                  halfWidth};
            joinCorner(sides, join, parts, corners);
        }
    }

    for (SideLine& side : sides) {
        if (side.line.points.size() < 2 || side.end - side.start < kSamePoint) {
            continue; // cut away at both ends
        }
        const std::size_t from =
            side.startNode ? *side.startNode : parts.addNode(pointAt(side.line, side.start));
        const std::size_t to =
            side.endNode ? *side.endNode : parts.addNode(pointAt(side.line, side.end));
        std::vector<Vec2> points =
            slice(side.line, side.start, side.end, parts.nodes[from], parts.nodes[to]);
        const float length = polylineLength(points);
        parts.links.push_back(
            {from, to, WalkLinkKind::Sidewalk, std::move(points), length, side.road});
    }
    std::ranges::move(corners, std::back_inserter(parts.links));
    return parts;
}

// ---- zebra crossings --------------------------------------------------------

// A Sidewalk link that a crossing end may join, with the box around it,
// grown by kCrossingReach. An end outside the box is too far from the link.
struct Candidate {
    std::size_t link = 0;
    GrowingBox reach;
};

// The point of a link nearest to a crossing end.
struct LineHit {
    std::size_t link = 0;
    float station = 0.0F; // meters along the link
    float distance = 0.0F;
};

// The point nearest to `p` on the candidate links, if one is within
// kCrossingReach. On a tie, the candidate listed first wins.
std::optional<LineHit> nearestLine(const Parts& parts, std::span<const Candidate> candidates,
                                   Vec2 p) {
    std::optional<LineHit> best;
    for (const Candidate& candidate : candidates) {
        if (!candidate.reach.contains(p)) {
            continue; // a quick test that skips most links
        }
        const std::size_t i = candidate.link;
        const Line line = makeLine(parts.links[i].points);
        for (std::size_t k = 0; k + 1 < line.points.size(); ++k) {
            const Vec2 a = line.points[k];
            const Vec2 b = line.points[k + 1];
            const float t = closestOnSegment(p, a, b);
            const float distance = lengthOf(sub(p, lerp(a, b, t)));
            if (distance <= kCrossingReach && (!best || distance < best->distance)) {
                best = LineHit{i, lerp(line.stations[k], line.stations[k + 1], t), distance};
            }
        }
    }
    return best;
}

// Where crossings join one Sidewalk link: each station, with its node.
using Cuts = std::vector<std::pair<float, std::size_t>>;

// The node where a crossing joins a link at `hit`. At an end of the link,
// that is the end's own node. Elsewhere it is a new node, which a cut within
// kSamePoint shares.
std::size_t joinNode(Parts& parts, std::vector<Cuts>& cuts, const LineHit& hit) {
    const WalkLink& link = parts.links[hit.link];
    const Line line = makeLine(link.points);
    if (hit.station <= kSamePoint) {
        return link.from;
    }
    if (hit.station >= line.length() - kSamePoint) {
        return link.to;
    }
    for (const auto& [station, node] : cuts[hit.link]) {
        if (std::abs(station - hit.station) <= kSamePoint) {
            return node;
        }
    }
    const std::size_t node = parts.addNode(pointAt(line, hit.station));
    cuts[hit.link].emplace_back(hit.station, node);
    return node;
}

// Adds a Crossing link for each zebra that has a Sidewalk line of its road
// near both ends (see buildWalkNetwork), and splits those lines where the
// crossings join them. The Crossing links come last.
void addCrossings(const CityMap& map, std::span<const ZebraCrossing> zebras, Parts& parts) {
    // The Sidewalk links of each road, so a crossing only looks at its own road.
    std::vector<std::vector<Candidate>> sidewalksOf(map.roads.size());
    for (std::size_t i = 0; i < parts.links.size(); ++i) {
        const WalkLink& link = parts.links[i];
        if (link.kind == WalkLinkKind::Sidewalk && link.road < sidewalksOf.size()) {
            sidewalksOf[link.road].push_back({i, boxOf(link.points).grown(kCrossingReach)});
        }
    }
    std::vector<Cuts> cuts(parts.links.size());
    std::vector<WalkLink> crossings;
    for (const ZebraCrossing& zebra : zebras) {
        if (zebra.road >= map.roads.size()) {
            continue;
        }
        // The middle of the paving, on each side of the road.
        const float reach = zebra.halfLength + (streetStyle(map.roads[zebra.road]).sidewalk / 2.0F);
        const Vec2 toSide = scaled(zebra.across, reach);
        const std::span<const Candidate> candidates = sidewalksOf[zebra.road];
        const std::optional<LineHit> first =
            nearestLine(parts, candidates, add(zebra.center, toSide));
        const std::optional<LineHit> second =
            nearestLine(parts, candidates, sub(zebra.center, toSide));
        if (!first || !second) {
            continue; // an end is too far from a sidewalk line
        }
        const std::size_t from = joinNode(parts, cuts, *first);
        const std::size_t to = joinNode(parts, cuts, *second);
        if (from == to) {
            continue;
        }
        std::vector<Vec2> points{parts.nodes[from], parts.nodes[to]};
        const float length = polylineLength(points);
        crossings.push_back(
            {from, to, WalkLinkKind::Crossing, std::move(points), length, zebra.road});
    }

    // Each link with cuts becomes a chain of pieces, from cut to cut.
    std::vector<WalkLink> links;
    for (std::size_t i = 0; i < parts.links.size(); ++i) {
        WalkLink& link = parts.links[i];
        if (cuts[i].empty()) {
            links.push_back(std::move(link));
            continue;
        }
        const Line line = makeLine(link.points);
        std::ranges::sort(cuts[i]);
        cuts[i].emplace_back(line.length(), link.to); // the last piece ends at the link's end
        float start = 0.0F;
        std::size_t from = link.from;
        for (const auto& [station, node] : cuts[i]) {
            std::vector<Vec2> points =
                slice(line, start, station, parts.nodes[from], parts.nodes[node]);
            const float length = polylineLength(points);
            links.push_back({from, node, link.kind, std::move(points), length, link.road});
            start = station;
            from = node;
        }
    }
    std::ranges::move(crossings, std::back_inserter(links));
    parts.links = std::move(links);
}

// ---- solids -----------------------------------------------------------------

// The most samples one segment gets: a segment of 1000 km. A real city has
// no segment near that long.
constexpr float kMaxSegmentSamples = 1.0e6F;

// The stations where the solid check tests a line: every point of the line,
// and points at most kWalkSampleStep apart between them.
std::vector<float> sampleStations(const Line& line) {
    std::vector<float> samples;
    for (std::size_t i = 0; i + 1 < line.points.size(); ++i) {
        const float a = line.stations[i];
        const float b = line.stations[i + 1];
        // Casting a float that is too big for an int (or NaN) to int is
        // undefined behavior. Only a broken map has a segment that long, so
        // the count is kept in range first. "Not above 0" also catches NaN.
        const float steps = std::ceil((b - a) / kWalkSampleStep);
        const int count = steps > 0.0F ? static_cast<int>(std::min(steps, kMaxSegmentSamples)) : 0;
        for (int k = 0; k < count; ++k) {
            samples.push_back(a + (static_cast<float>(k) * kWalkSampleStep));
        }
    }
    samples.push_back(line.length());
    return samples;
}

// The solid test is the slow part of the build, so it takes a shortcut.
// A circle kSkipReach meters bigger than a person's circle, around one
// sample, holds the person's circle at every sample up to kSkipReach meters
// further along the line. (Along the line is never shorter than straight.)
// So when the big circle is clear, those samples are clear too, and they need
// no test of their own. The answers are the same as testing every sample, up
// to float rounding (micrometers).
constexpr float kSkipReach = 3.0F;

// What the solid test of one line remembers from sample to sample.
struct SkipState {
    float clearUntil = -1.0F;     // samples up to this station are clear
    float noBigTestUntil = -1.0F; // no big circle test up to this station
};

// True if a person standing at station `s` of `line` touches no solid. Pass
// the samples of a line in order of station, with one SkipState for the line.
bool isClear(const Line& line, const CollisionMap& solids, float s, SkipState& state) {
    if (s <= state.clearUntil) {
        return true; // inside the last clear big circle
    }
    const Vec2 p = pointAt(line, s);
    if (s > state.noBigTestUntil) {
        if (!solids.overlaps(p, kWalkClearance + kSkipReach)) {
            state.clearUntil = s + kSkipReach;
            return true;
        }
        // A solid is near. Test each sample on its own for a while.
        state.noBigTestUntil = s + kSkipReach;
    }
    return !solids.overlaps(p, kWalkClearance);
}

// Copies the network to `out`, cut where a person would touch a solid.
// Only nodes that a kept link uses are copied.
void cutAtSolids(const Parts& raw, const CollisionMap& solids, Parts& out) {
    // The new index of each raw node, once a kept link uses it.
    std::vector<std::optional<std::size_t>> kept(raw.nodes.size());
    const auto keep = [&](std::size_t node) {
        if (!kept[node]) {
            kept[node] = out.addNode(raw.nodes[node]);
        }
        return *kept[node];
    };
    for (const WalkLink& link : raw.links) {
        const Line line = makeLine(link.points);
        if (line.points.size() < 2) {
            continue;
        }
        const std::vector<float> samples = sampleStations(line);
        const std::size_t last = samples.size() - 1;
        // Adds the part from sample `firstClear` to sample `lastClear`. Every
        // sample from one to the other is clear of solids.
        const auto addPart = [&](std::size_t firstClear, std::size_t lastClear) {
            const bool cutStart = firstClear > 0;
            const bool cutEnd = lastClear < last;
            const float s0 = samples[firstClear];
            const float s1 = samples[lastClear];
            if (!cutStart && !cutEnd) {
                // The whole link is clear. It stays as it is, however short.
                out.links.push_back(link);
                out.links.back().from = keep(link.from);
                out.links.back().to = keep(link.to);
                return;
            }
            if (link.kind == WalkLinkKind::Crossing) {
                return; // half a crossing would end in the road, so it is dropped
            }
            if (s1 - s0 < kMinWalkPiece) {
                return; // a stub
            }
            const std::size_t from = cutStart ? out.addNode(pointAt(line, s0)) : keep(link.from);
            const std::size_t to = cutEnd ? out.addNode(pointAt(line, s1)) : keep(link.to);
            std::vector<Vec2> points = slice(line, s0, s1, out.nodes[from], out.nodes[to]);
            const float length = polylineLength(points);
            out.links.push_back({from, to, link.kind, std::move(points), length, link.road});
        };
        SkipState skip;
        std::optional<std::size_t> runStart; // the first clear sample of this run
        for (std::size_t i = 0; i <= last; ++i) {
            const bool clear = isClear(line, solids, samples[i], skip);
            if (clear && !runStart) {
                runStart = i;
            }
            if (runStart && (!clear || i == last)) {
                addPart(*runStart, clear ? i : i - 1);
                runStart.reset();
            }
        }
    }
}

} // namespace

// ---- WalkNetwork ------------------------------------------------------------

WalkNetwork::WalkNetwork(std::vector<Vec2> nodes, std::vector<WalkLink> links)
    : nodes_(std::move(nodes)), links_(std::move(links)), linksAt_(nodes_.size()) {
    GrowingBox bounds;
    for (std::size_t i = 0; i < links_.size(); ++i) {
        const WalkLink& link = links_[i];
        if (link.from < linksAt_.size()) {
            linksAt_[link.from].push_back(i);
        }
        if (link.to < linksAt_.size() && link.to != link.from) {
            linksAt_[link.to].push_back(i);
        }
        bounds.add(boxOf(link.points));
    }
    if (bounds.isEmpty()) {
        return; // no points: keep the one-cell grid
    }
    grid_ = GridIndex<GridCell>(bounds, kWalkGridCell);
    for (std::size_t i = 0; i < links_.size(); ++i) {
        const std::vector<Vec2>& points = links_[i].points;
        float station = 0.0F;
        for (std::size_t k = 0; k + 1 < points.size(); ++k) {
            GrowingBox box;
            box.add(points[k]);
            box.add(points[k + 1]);
            grid_.forCells(box, [&](GridCell& cell) { cell.push_back({i, k, station}); });
            station += lengthOf(sub(points[k + 1], points[k]));
        }
    }
}

std::span<const std::size_t> WalkNetwork::linksAt(std::size_t node) const {
    if (node >= linksAt_.size()) {
        return {};
    }
    return linksAt_[node];
}

std::optional<NetworkPoint> WalkNetwork::nearest(Vec2 position, float maxDistance) const {
    // `!(maxDistance >= 0)` is also true for NaN: every compare with NaN is false.
    if (!isFinite(position) || !(maxDistance >= 0.0F)) {
        return std::nullopt;
    }
    GrowingBox around;
    around.add(position);
    std::optional<NetworkPoint> best;
    grid_.forCells(around.grown(maxDistance), [&](const GridCell& cell) {
        for (const GridEntry& entry : cell) {
            const std::vector<Vec2>& points = links_[entry.link].points;
            const Vec2 a = points[entry.segment];
            const Vec2 b = points[entry.segment + 1];
            const float t = closestOnSegment(position, a, b);
            const Vec2 point = lerp(a, b, t);
            const float distance = lengthOf(sub(position, point));
            if (distance > maxDistance) {
                continue;
            }
            const float station = entry.station + (t * lengthOf(sub(b, a)));
            // A segment can sit in several cells. Ties go to the lower link
            // and station, so the visit order does not matter.
            if (!best || std::tie(distance, entry.link, station) <
                             std::tie(best->distance, best->link, best->station)) {
                best = NetworkPoint{entry.link, station, point, distance};
            }
        }
    });
    return best;
}

WalkNetwork buildWalkNetwork(const CityMap& map, const CollisionMap& solids) {
    const std::vector<Piece> pieces = findPieces(map);
    Parts lines = buildLines(map, pieces);
    addCrossings(map, layoutCrossings(map, findJunctions(map.graph, map.roads)), lines);
    Parts clear;
    cutAtSolids(lines, solids, clear);
    return {std::move(clear.nodes), std::move(clear.links)};
}

} // namespace haganav::core
