#include "core/map/street_details.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/stop_word.hpp"
#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Colors from docs/art-direction.md.
constexpr Rgba kCurbWhite{0xbd, 0xb9, 0xb0, 255};
constexpr Rgba kCurbRed{0x8e, 0x3a, 0x33, 255};
constexpr Rgba kCurbBlue{0x3a, 0x58, 0x78, 255};
constexpr Rgba kRoadPaint{0xd6, 0xd2, 0xc8, 255}; // each piece gets its own alpha

// Worn paint shows from 55% to 90% of its color.
constexpr float kPaintMinAlpha = 0.55F;
constexpr float kPaintMaxAlpha = 0.90F;

// Sidewalk widths, on each side of the road.
constexpr float kMainSidewalk = 3.2F;        // tertiary, secondary, primary
constexpr float kResidentialSidewalk = 2.4F; // residential, unclassified
constexpr float kLinkSidewalk = 1.5F;        // slip roads between big roads

// Narrow roads are one lane, so they get no center line.
constexpr float kCenterLineMinWidth = 6.0F;

// Junction markings, in meters.
constexpr float kCrossingSetback = 0.8F; // from the corner of the widest sidewalk
constexpr float kStripeEdgeGap = 0.3F;   // between the outer zebra stripes and the curb
constexpr float kStopLineGap = 1.0F;     // between the crossing and the stop line
constexpr float kStopTextGap = 1.5F;     // between the stop line and the word
constexpr float kStopTextMaxWidth = 2.6F;
constexpr float kStopTextMinWidth = 1.2F;
constexpr float kLaneEdgeGap = 0.4F;         // on each side of the word, inside its lane
constexpr float kCenterLineClearance = 1.0F; // past the crossing, before dashes start again

// How far a walk along a street looks for the next junction. One arm's
// markings need about 20 m, and the arm gets half the way to the next junction.
constexpr float kMarkingReach = 50.0F;
// Each step of a walk crosses one graph edge. A walk around a loop with no
// junction on it stops after this many steps.
constexpr int kMaxWalkSteps = 200;

// Points closer than this are one point. A segment needs a direction.
constexpr float kMinSegment = 0.01F;
// Where a road turns sharper than 120 degrees, its ribbon corner would shoot
// far out. So it is cut short there, and a disc fills the corner instead.
constexpr float kMinMiterCosine = 0.5F;

// ---- center lines -----------------------------------------------------------

// A road's center line, with each point's distance along it (its station).
struct Polyline {
    std::vector<Vec2> points;
    std::vector<float> stations; // meters from the first point

    [[nodiscard]] float length() const { return stations.empty() ? 0.0F : stations.back(); }
    [[nodiscard]] bool usable() const { return points.size() >= 2; }
};

Polyline makePolyline(std::span<const Vec2> input) {
    Polyline line;
    for (const Vec2 p : input) {
        if (line.points.empty()) {
            line.stations.push_back(0.0F);
        } else {
            const float step = lengthOf(sub(p, line.points.back()));
            if (step < kMinSegment) {
                continue; // a repeated point: its segment would have no direction
            }
            line.stations.push_back(line.stations.back() + step);
        }
        line.points.push_back(p);
    }
    return line;
}

// The segment that holds station `s`, and how far along it (0 to 1).
// The line must be usable().
std::pair<std::size_t, float> locate(const Polyline& line, float s) {
    // upper_bound finds the first station past s. The segment starts one before it.
    const auto next = std::ranges::upper_bound(line.stations, s);
    std::size_t i = next == line.stations.begin()
                        ? 0
                        : static_cast<std::size_t>(next - line.stations.begin()) - 1;
    i = std::min(i, line.points.size() - 2);
    const float span = line.stations[i + 1] - line.stations[i];
    return {i, std::clamp((s - line.stations[i]) / span, 0.0F, 1.0F)};
}

Vec2 pointAt(const Polyline& line, float s) {
    const auto [i, t] = locate(line, s);
    return lerp(line.points[i], line.points[i + 1], t);
}

Vec2 directionAt(const Polyline& line, float s) {
    const std::size_t i = locate(line, s).first;
    return unit(sub(line.points[i + 1], line.points[i]));
}

// ---- ribbons ----------------------------------------------------------------

// The two edges of a band `half` meters to each side of a center line. Each
// corner is mitered: it moves out along the middle direction of its two
// segments, so the band keeps its width on both of them.
struct Ribbon {
    std::vector<Vec2> left;
    std::vector<Vec2> right;
    std::vector<Vec2> sharpCorners; // corners cut short; they need a disc
};

Ribbon makeRibbon(const Polyline& line, float half) {
    Ribbon ribbon;
    const std::vector<Vec2>& points = line.points;
    const std::size_t n = points.size();
    for (std::size_t i = 0; i < n; ++i) {
        // The left normals of the segments before and after point i. An end
        // point has only one segment, so it uses that one twice.
        const Vec2 after = i + 1 < n ? leftOf(unit(sub(points[i + 1], points[i]))) : Vec2{};
        const Vec2 before = i > 0 ? leftOf(unit(sub(points[i], points[i - 1]))) : after;
        const Vec2 next = i + 1 < n ? after : before;
        Vec2 middle = unit(add(before, next));
        float reach = half;
        if (lengthOf(middle) == 0.0F) {
            middle = next; // the road turns right back
            ribbon.sharpCorners.push_back(points[i]);
        } else {
            // The cosine of the angle between `middle` and a segment normal.
            // The corner must move half / cosine to keep the band's width.
            const float cosine = dot(middle, next);
            if (cosine < kMinMiterCosine) {
                reach = half / kMinMiterCosine;
                ribbon.sharpCorners.push_back(points[i]);
            } else {
                reach = half / cosine;
            }
        }
        ribbon.left.push_back(add(points[i], scaled(middle, reach)));
        ribbon.right.push_back(sub(points[i], scaled(middle, reach)));
    }
    return ribbon;
}

// Four corners, counter-clockwise.
using Quad = std::array<Vec2, 4>;

// Calls visit(quad) for the part of a ribbon from station s0 to station s1:
// one quad for each segment it touches. A template takes any callable, such
// as a lambda, and the compiler can inline the call.
template <typename Visit>
void forEachSliceQuad(const Polyline& line, const Ribbon& ribbon, float s0, float s1,
                      const Visit& visit) {
    if (!line.usable() || s1 <= s0) {
        return;
    }
    for (std::size_t i = locate(line, s0).first;
         i + 1 < line.points.size() && line.stations[i] < s1; ++i) {
        const float a = line.stations[i];
        const float b = line.stations[i + 1];
        const float t0 = (std::max(s0, a) - a) / (b - a);
        const float t1 = (std::min(s1, b) - a) / (b - a);
        if (t1 <= t0) {
            continue;
        }
        // Right, then left: r0 -> r1 -> l1 -> l0 turns left all the way.
        visit(Quad{lerp(ribbon.right[i], ribbon.right[i + 1], t0),
                   lerp(ribbon.right[i], ribbon.right[i + 1], t1),
                   lerp(ribbon.left[i], ribbon.left[i + 1], t1),
                   lerp(ribbon.left[i], ribbon.left[i + 1], t0)});
    }
}

// A counter-clockwise quad as two triangles that face up.
void addQuad(MeshData& mesh, const Quad& q, float height, Rgba color) {
    mesh.addGroundTriangle(q[0], q[1], q[2], height, color);
    mesh.addGroundTriangle(q[0], q[2], q[3], height, color);
}

void addRibbonSlice(MeshData& mesh, const Polyline& line, const Ribbon& ribbon, float s0, float s1,
                    float height, Rgba color) {
    forEachSliceQuad(line, ribbon, s0, s1,
                     [&](const Quad& quad) { addQuad(mesh, quad, height, color); });
}

// ---- the street network -----------------------------------------------------

bool isStreet(const Road& road) {
    return road.drivable && road.kind != "service";
}

// The street arms of every road graph node, sorted by neighbor.
using StreetArms = std::vector<std::vector<JunctionArm>>;

StreetArms findStreetArms(const RoadGraph& graph, std::span<const Road> roads) {
    // The arms of each node, keyed by neighbor. A std::map keeps one entry per
    // neighbor, however many edges lead there, and keeps them sorted.
    std::vector<std::map<std::size_t, JunctionArm>> byNeighbor(graph.nodes.size());
    for (const RoadEdge& edge : graph.edges) {
        if (edge.from >= graph.nodes.size() || edge.to >= graph.nodes.size() ||
            edge.road >= roads.size() || edge.from == edge.to || !isStreet(roads[edge.road])) {
            continue;
        }
        // An edge is an arm at both of its ends, even on a one-way road.
        // try_emplace adds an arm only if that neighbor has none yet.
        JunctionArm& out = byNeighbor[edge.from]
                               .try_emplace(edge.to, JunctionArm{edge.to, edge.road, false})
                               .first->second;
        JunctionArm& in = byNeighbor[edge.to]
                              .try_emplace(edge.from, JunctionArm{edge.from, edge.road, false})
                              .first->second;
        // Two roads may link the same two nodes. The lower road index wins,
        // so the answer never depends on the order of the edges.
        out.road = std::min(out.road, edge.road);
        in.road = std::min(in.road, edge.road);
        in.inbound = true; // this edge drives from the neighbor toward edge.to
    }
    StreetArms arms(graph.nodes.size());
    for (std::size_t node = 0; node < byNeighbor.size(); ++node) {
        for (const auto& [neighbor, arm] : byNeighbor[node]) {
            arms[node].push_back(arm);
        }
    }
    return arms;
}

// Which node (or junction) sits on a point, by the point's key. A std::map
// finds a key in about log2(n) steps: about 12 for Rosh HaAyin's nodes.
using PointLookup = std::map<PointKey, std::size_t>;

std::optional<std::size_t> lookUp(const PointLookup& lookup, Vec2 p) {
    const auto found = lookup.find(keyOf(p));
    return found == lookup.end() ? std::nullopt : std::optional<std::size_t>{found->second};
}

// What a walk along the streets needs to know. It is built in place by its
// constructor and never copied or moved, so its big lookups are built once.
struct StreetNetwork {
    StreetNetwork(const CityMap& map, std::span<const Junction> junctionList)
        : arms(findStreetArms(map.graph, map.roads)) {
        for (std::size_t i = 0; i < map.graph.nodes.size(); ++i) {
            nodes.emplace(keyOf(map.graph.nodes[i]), i);
        }
        for (std::size_t i = 0; i < junctionList.size(); ++i) {
            junctions.emplace(keyOf(junctionList[i].position), i);
        }
    }

    StreetNetwork(const StreetNetwork&) = delete;
    StreetNetwork& operator=(const StreetNetwork&) = delete;
    StreetNetwork(StreetNetwork&&) = delete;
    StreetNetwork& operator=(StreetNetwork&&) = delete;
    ~StreetNetwork() = default;

    StreetArms arms;       // the street arms of each node
    PointLookup nodes;     // node index by position
    PointLookup junctions; // junction index by position
};

// The points of a road from node `from` to node `to`, both included: the
// stretch that one graph edge covers. No other graph node lies between them.
// A closed way (a loop or a ring) repeats its first point at its end, the
// seam. Its stretch may run either way from `from`, and across the seam.
// Where two stretches link the same nodes, the shorter one wins. The result
// is empty when the road does not link the two nodes.
std::vector<Vec2> edgePoints(std::span<const Vec2> road, Vec2 from, Vec2 to,
                             const PointLookup& nodes) {
    const PointKey a = keyOf(from);
    const PointKey b = keyOf(to);
    const bool closed = road.size() > 2 && keyOf(road.front()) == keyOf(road.back());
    // The distinct points. On a closed way the last point is the first one again.
    const std::size_t count = closed ? road.size() - 1 : road.size();
    // The index after (or before) `i`, going round on a closed way.
    const auto step = [&](std::size_t i, bool forward) -> std::optional<std::size_t> {
        if (forward) {
            if (i + 1 < count) {
                return i + 1;
            }
            return closed ? std::optional<std::size_t>{0} : std::nullopt;
        }
        if (i > 0) {
            return i - 1;
        }
        return closed ? std::optional<std::size_t>{count - 1} : std::nullopt;
    };
    std::vector<Vec2> best;
    float bestLength = 0.0F;
    for (std::size_t start = 0; start < count; ++start) {
        if (keyOf(road[start]) != a) {
            continue;
        }
        for (const bool forward : {true, false}) {
            std::vector<Vec2> points{road[start]};
            float length = 0.0F;
            std::optional<std::size_t> i = step(start, forward);
            // Each point is visited at most once, so a ring cannot loop forever.
            for (std::size_t visited = 0; i && *i != start && visited < count; ++visited) {
                length += lengthOf(sub(road[*i], points.back()));
                points.push_back(road[*i]);
                const PointKey key = keyOf(road[*i]);
                if (key == b) {
                    if (best.empty() || length < bestLength) {
                        best = std::move(points);
                        bestLength = length;
                    }
                    break;
                }
                if (nodes.contains(key)) {
                    break; // another node comes first: this is some other edge
                }
                i = step(*i, forward);
            }
        }
    }
    return best;
}

// Why a walk along a street stopped.
enum class WalkEnd : std::uint8_t {
    Junction, // it reached a junction
    DeadEnd,  // the street ends
    Reach,    // it went as far as it was asked to
};

// A stretch of a walk along one road.
struct WalkedRoad {
    float start = 0.0F;   // meters along the walk where this road starts
    std::size_t road = 0; // index into CityMap::roads
};

struct StreetWalk {
    Polyline line; // the center line walked, from the start node
    WalkEnd end = WalkEnd::Reach;
    std::size_t junction = 0;      // the junction reached, when end is Junction
    std::vector<WalkedRoad> roads; // the roads walked, in order. The first starts at 0.
};

// Walks out from node `start` along `arm`. Where a street just passes
// through a node (2 arms), the walk goes on. That is where a road is split
// into two OSM ways, or where a ring road closes. The walk stops at a
// junction, at a dead end, or once it has gone `reach` meters.
StreetWalk walkStreet(const CityMap& map, const StreetNetwork& network, std::size_t start,
                      JunctionArm arm, float reach) {
    StreetWalk walk;
    std::vector<Vec2> points{map.graph.nodes[start]};
    float walked = 0.0F;
    std::size_t from = start;
    for (int step = 0; step < kMaxWalkSteps; ++step) {
        const Vec2 here = map.graph.nodes[arm.neighbor];
        const std::vector<Vec2> edge =
            edgePoints(map.roads[arm.road].points, map.graph.nodes[from], here, network.nodes);
        if (edge.empty()) {
            walk.end = WalkEnd::DeadEnd; // the road does not link the nodes: bad data
            break;
        }
        if (walk.roads.empty() || walk.roads.back().road != arm.road) {
            walk.roads.push_back({walked, arm.road});
        }
        for (std::size_t i = 1; i < edge.size(); ++i) {
            walked += lengthOf(sub(edge[i], edge[i - 1]));
            points.push_back(edge[i]);
        }
        if (const std::optional<std::size_t> junction = lookUp(network.junctions, here)) {
            walk.end = WalkEnd::Junction;
            walk.junction = *junction;
            break;
        }
        const std::vector<JunctionArm>& next = network.arms[arm.neighbor];
        if (next.size() != 2) {
            walk.end = WalkEnd::DeadEnd;
            break;
        }
        if (walked >= reach) {
            break;
        }
        // Go on along the arm that does not lead back.
        if (next[0].neighbor != from && next[1].neighbor != from) {
            walk.end = WalkEnd::DeadEnd; // the arms do not match the edge: bad data
            break;
        }
        const JunctionArm onward = next[0].neighbor == from ? next[1] : next[0];
        from = arm.neighbor;
        arm = onward;
    }
    walk.line = makePolyline(points);
    return walk;
}

// A junction on or near a road.
struct JunctionOnRoad {
    float station = 0.0F; // meters along the road; below 0 or past the end for one past an end
    std::size_t junction = 0;
};

// The junctions that a road passes through or ends at, and the first one
// past each of its ends, up to `reach` meters away. Past an end, the street
// is followed with walkStreet. So where a road was split into two ways near
// a junction, the junction still counts for the far way.
std::vector<JunctionOnRoad> junctionsNear(const Polyline& line, const CityMap& map,
                                          const StreetNetwork& network, float reach) {
    std::vector<JunctionOnRoad> found;
    for (std::size_t i = 0; i < line.points.size(); ++i) {
        if (const std::optional<std::size_t> junction = lookUp(network.junctions, line.points[i])) {
            found.push_back({line.stations[i], *junction});
        }
    }
    const std::size_t n = line.points.size();
    for (const bool atStart : {true, false}) {
        const Vec2 end = atStart ? line.points.front() : line.points.back();
        const std::optional<std::size_t> node = lookUp(network.nodes, end);
        if (!node || lookUp(network.junctions, end).has_value() ||
            network.arms[*node].size() != 2) {
            continue; // not a node where the street goes on
        }
        // The next node along this road, from the end inward. The arm toward
        // it leads back along the road. The other arm leads on, past the end.
        std::optional<std::size_t> back;
        for (std::size_t k = 1; k < n && !back; ++k) {
            back = lookUp(network.nodes, line.points[atStart ? k : n - 1 - k]);
        }
        const std::vector<JunctionArm>& arms = network.arms[*node];
        if (!back || (arms[0].neighbor != *back && arms[1].neighbor != *back)) {
            continue;
        }
        const JunctionArm onward = arms[0].neighbor == *back ? arms[1] : arms[0];
        const StreetWalk walk = walkStreet(map, network, *node, onward, reach);
        if (walk.end == WalkEnd::Junction) {
            const float past = walk.line.length();
            found.push_back({atStart ? -past : line.length() + past, walk.junction});
        }
    }
    return found;
}

// ---- road kinds -------------------------------------------------------------

int rankOf(std::string_view baseKind) {
    if (baseKind == "motorway") {
        return 7;
    }
    if (baseKind == "trunk") {
        return 6;
    }
    if (baseKind == "primary") {
        return 5;
    }
    if (baseKind == "secondary") {
        return 4;
    }
    if (baseKind == "tertiary") {
        return 3;
    }
    if (baseKind == "residential" || baseKind == "unclassified" || baseKind == "road") {
        return 2;
    }
    return baseKind == "living_street" ? 1 : 0;
}

// ---- paint ------------------------------------------------------------------

// A random opacity for worn paint, from the generator.
std::uint8_t wornAlpha(Mulberry32& rng) {
    const float alpha = rng.range(kPaintMinAlpha, kPaintMaxAlpha);
    return static_cast<std::uint8_t>(std::lround(alpha * 255.0F));
}

// A seed for one road or junction, so its paint looks the same every run.
std::uint32_t paintSeed(std::size_t index, std::uint32_t salt) {
    return (static_cast<std::uint32_t>(index) * 0x9E3779B9U) ^ salt;
}

constexpr std::uint32_t kCenterLineSalt = 0x5EED0001U;
constexpr std::uint32_t kJunctionSalt = 0x5EED0002U;

// A rectangle on the ground, counter-clockwise. It covers a0 to a1 along the
// unit direction `along`, and c0 to c1 across it (positive is to the left).
Quad rectangle(Vec2 origin, Vec2 along, float a0, float a1, float c0, float c1) {
    const Vec2 across = leftOf(along);
    const auto at = [&](float a, float c) {
        return add(origin, add(scaled(along, a), scaled(across, c)));
    };
    return {at(a0, c0), at(a1, c0), at(a1, c1), at(a0, c1)};
}

// A quad as the outline of a piece of paint.
std::vector<Vec2> outlineOf(const Quad& quad) {
    return {quad.begin(), quad.end()};
}

// How far from a junction's center its zebra crossings start: just past the
// corner of its widest road and sidewalk.
float crossingStart(const Junction& junction, std::span<const Road> roads) {
    float reach = 0.0F;
    for (const JunctionArm& arm : junction.arms) {
        const Road& road = roads[arm.road];
        reach = std::max(reach, (road.width / 2.0F) + streetStyle(road).sidewalk);
    }
    return reach + kCrossingSetback;
}

// The dashes of one road's center line. They stop short of each junction,
// where the crossings are.
void layoutCenterLine(const Polyline& line, std::span<const JunctionOnRoad> junctionsOnRoad,
                      std::span<const float> clearances, Mulberry32& rng,
                      std::vector<PaintPiece>& pieces) {
    constexpr float kPeriod = kCenterDashLength + kCenterDashGap;
    const Ribbon ribbon = makeRibbon(line, kCenterLineWidth / 2.0F);
    // A whole number counts the dashes. Adding a float step again and again
    // would let rounding errors pile up.
    for (int dash = 0;; ++dash) {
        const float start = (kCenterDashGap / 2.0F) + (static_cast<float>(dash) * kPeriod);
        const float end = start + kCenterDashLength;
        if (end > line.length()) {
            break;
        }
        const bool nearJunction =
            std::ranges::any_of(junctionsOnRoad, [&](const JunctionOnRoad& j) {
                const float clear = clearances[j.junction];
                return end > j.station - clear && start < j.station + clear;
            });
        if (nearJunction) {
            continue;
        }
        // A dash that crosses a bend is one piece per segment.
        const std::uint8_t alpha = wornAlpha(rng);
        forEachSliceQuad(line, ribbon, start, end, [&](const Quad& quad) {
            pieces.push_back({PaintKind::CenterDash, {quad.begin(), quad.end()}, alpha});
        });
    }
}

// The street from a junction out along one of its arms, and how far along it
// the junction's markings may reach.
struct ArmPath {
    Polyline line; // starts at the junction
    float limit = 0.0F;
    std::vector<WalkedRoad> roads; // the roads along `line`
};

ArmPath armPath(const CityMap& map, const StreetNetwork& network, const Junction& junction,
                const JunctionArm& arm) {
    StreetWalk walk = walkStreet(map, network, junction.node, arm, kMarkingReach);
    const float length = walk.line.length();
    // The next junction shares the street with this one, so each gets half.
    // A walk that stopped at kMarkingReach may have one just past it, so it
    // also takes only half. A dead end has no one to share with.
    const float limit = walk.end == WalkEnd::DeadEnd ? length : length / 2.0F;
    return {std::move(walk.line), limit, std::move(walk.roads)};
}

// The road under station `s` of an arm's path: the last one that starts
// at or before it.
std::size_t roadAt(const ArmPath& path, std::size_t firstRoad, float s) {
    std::size_t road = firstRoad;
    for (const WalkedRoad& walked : path.roads) {
        if (walked.start <= s) {
            road = walked.road;
        }
    }
    return road;
}

// One junction marking (a crossing, a stop line or a word): its paint, and
// the ground it covers.
struct Marking {
    std::vector<PaintPiece> pieces;
    Quad area{};
};

// The markings of one junction arm that fit on it, nearest the junction
// first: the crossing, then the stop line and עצור. Each one needs the one
// before it.
struct ArmMarkings {
    std::vector<Marking> markings;
    ZebraCrossing zebra; // where the crossing is, if there is one
};

// Lays out the markings of one junction arm. `start` is how far from the
// junction the crossing starts.
ArmMarkings layoutArm(const ArmPath& path, const Junction& junction, const JunctionArm& arm,
                      const Road& road, bool stop, float start, Mulberry32& rng) {
    ArmMarkings result;
    std::vector<Marking>& markings = result.markings;
    const float end = start + kCrossingLength;
    if (!path.line.usable() || end > path.limit) {
        return result;
    }
    const float half = road.width / 2.0F;

    // Zebra crossing: stripes along the road, spread evenly across it.
    const float middle = (start + end) / 2.0F;
    const Vec2 center = pointAt(path.line, middle);
    const Vec2 along = directionAt(path.line, middle); // away from the junction
    result.zebra = {junction.node, roadAt(path, arm.road, middle), center, leftOf(along), half};
    const float usable = road.width - (2.0F * kStripeEdgeGap);
    const int stripes =
        static_cast<int>(std::floor((usable + kZebraGap) / (kZebraStripeWidth + kZebraGap)));
    const float spread =
        (static_cast<float>(stripes) * (kZebraStripeWidth + kZebraGap)) - kZebraGap;
    Marking& crossing = markings.emplace_back();
    crossing.area =
        rectangle(center, along, -kCrossingLength / 2.0F, kCrossingLength / 2.0F, -half, half);
    for (int i = 0; i < stripes; ++i) {
        const float c0 =
            (-spread / 2.0F) + (static_cast<float>(i) * (kZebraStripeWidth + kZebraGap));
        crossing.pieces.push_back(
            {PaintKind::ZebraStripe,
             outlineOf(rectangle(center, along, -kCrossingLength / 2.0F, kCrossingLength / 2.0F, c0,
                                 c0 + kZebraStripeWidth)),
             wornAlpha(rng)});
    }
    if (!stop) {
        return result;
    }

    // Stop line, across the lane that drives toward the junction. With
    // right-hand traffic that lane is on the left of `along`, which points
    // away from the junction. A one-way road toward the junction is all one lane.
    const float laneLeft = half - kStripeEdgeGap;
    const float laneRight = road.oneway ? kStripeEdgeGap - half : 0.0F;
    const float stopStart = end + kStopLineGap;
    const float stopEnd = stopStart + kStopLineWidth;
    if (stopEnd > path.limit) {
        return result;
    }
    const float stopMiddle = (stopStart + stopEnd) / 2.0F;
    Marking& stopMarking = markings.emplace_back();
    stopMarking.area =
        rectangle(pointAt(path.line, stopMiddle), directionAt(path.line, stopMiddle),
                  -kStopLineWidth / 2.0F, kStopLineWidth / 2.0F, laneRight, laneLeft);
    stopMarking.pieces.push_back(
        {PaintKind::StopLine, outlineOf(stopMarking.area), wornAlpha(rng)});

    // עצור in the same lane, facing the driver: the tops of the letters point
    // to the junction. The reader's right is the lane's outer side, the left
    // of `along`. The letters are built around (0, 0) first, so their box is
    // known before they are moved onto the road.
    const float laneWidth = road.oneway ? road.width : half;
    const float width = std::min(laneWidth - (2.0F * kLaneEdgeGap), kStopTextMaxWidth);
    if (width < kStopTextMinWidth) {
        return result;
    }
    std::vector<std::vector<Vec2>> letters = stopWordOutlines(width, kStopTextLength);
    Vec2 low{0.0F, 0.0F}; // the box around the letters, in the word's own frame
    Vec2 high{0.0F, 0.0F};
    for (const std::vector<Vec2>& letter : letters) {
        for (const Vec2 p : letter) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        }
    }
    // The tops of the letters are nearest the junction. Ayin's tail reaches
    // down, away from it.
    const float textMiddle = stopEnd + kStopTextGap + high.y;
    if (textMiddle - low.y > path.limit) {
        return result;
    }
    const Vec2 forward = scaled(directionAt(path.line, textMiddle), -1.0F); // toward the junction
    const Vec2 right = leftOf(scaled(forward, -1.0F));                      // the reader's right
    const Vec2 origin =
        add(pointAt(path.line, textMiddle), scaled(right, road.oneway ? 0.0F : half / 2.0F));
    Marking& word = markings.emplace_back();
    // The left of `forward` is the reader's left, so the box runs from -high.x to -low.x.
    word.area = rectangle(origin, forward, low.y, high.y, -high.x, -low.x);
    const std::uint8_t alpha = wornAlpha(rng);
    for (std::vector<Vec2>& letter : letters) {
        // (right, forward) is a turn of the (x, y) frame, with no mirror, so
        // the letters stay counter-clockwise.
        for (Vec2& p : letter) {
            p = add(origin, add(scaled(right, p.x), scaled(forward, p.y)));
        }
        word.pieces.push_back({PaintKind::StopText, std::move(letter), alpha});
    }
    return result;
}

// True when two counter-clockwise quads overlap. Two convex shapes miss each
// other exactly when some edge of one of them has the other shape wholly on
// its outer side (the "separating axis" test). Shapes that only touch do not
// overlap.
bool overlaps(const Quad& a, const Quad& b) {
    for (const Quad* shape : {&a, &b}) {
        const Quad& other = shape == &a ? b : a;
        for (std::size_t i = 0; i < shape->size(); ++i) {
            const Vec2 from = (*shape)[i];
            const Vec2 outward = leftOf(sub(from, (*shape)[(i + 1) % shape->size()]));
            const bool allOutside = std::ranges::all_of(
                other, [&](Vec2 p) { return dot(sub(p, from), outward) >= 0.0F; });
            if (allOutside) {
                return false;
            }
        }
    }
    return true;
}

// The junction markings placed so far. A grid of square cells finds the ones
// near a new marking fast: it only checks the markings in the cells that the
// new one touches.
class MarkingSpace {
public:
    // True when the area overlaps no marking placed so far.
    [[nodiscard]] bool isClear(const Quad& area) const {
        bool clear = true;
        forEachCell(area, [&](const PointKey& cell) {
            const auto found = cells_.find(cell);
            if (found != cells_.end()) {
                clear = clear && std::ranges::none_of(found->second, [&](std::size_t i) {
                            return overlaps(area, placed_[i]);
                        });
            }
        });
        return clear;
    }

    void place(const Quad& area) {
        forEachCell(area, [&](const PointKey& cell) { cells_[cell].push_back(placed_.size()); });
        placed_.push_back(area);
    }

private:
    static constexpr float kCellSize = 16.0F; // meters; a marking is smaller than a cell

    // Calls visit(cell) for each cell that the area's bounding box touches.
    template <typename Visit>
    static void forEachCell(const Quad& area, const Visit& visit) {
        Vec2 low = area[0];
        Vec2 high = area[0];
        for (const Vec2 p : area) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        }
        const auto cellOf = [](float meters) {
            return static_cast<std::int64_t>(std::floor(meters / kCellSize));
        };
        for (std::int64_t x = cellOf(low.x); x <= cellOf(high.x); ++x) {
            for (std::int64_t y = cellOf(low.y); y <= cellOf(high.y); ++y) {
                visit(PointKey{x, y});
            }
        }
    }

    std::vector<Quad> placed_;
    std::map<PointKey, std::vector<std::size_t>> cells_; // indices into placed_
};

// The junction markings that are painted: their paint pieces in the order
// they are painted, and the zebra crossings among them.
struct JunctionMarkings {
    std::vector<PaintPiece> pieces;
    std::vector<ZebraCrossing> zebras;
};

// The one place that decides which junction markings are painted. Both
// layoutRoadPaint() and layoutCrossings() call it, so the walk network
// crosses a street exactly where the paint shows a zebra.
JunctionMarkings layoutJunctionMarkings(const CityMap& map, std::span<const Junction> junctions,
                                        const StreetNetwork& network) {
    std::vector<ArmMarkings> arms; // the markings of every junction arm
    for (const Junction& junction : junctions) {
        const float start = crossingStart(junction, map.roads);
        int topRank = 0;
        for (const JunctionArm& arm : junction.arms) {
            topRank = std::max(topRank, streetStyle(map.roads[arm.road]).rank);
        }
        Mulberry32 rng(paintSeed(junction.node, kJunctionSalt));
        for (const JunctionArm& arm : junction.arms) {
            const Road& road = map.roads[arm.road];
            const StreetStyle style = streetStyle(road);
            if (style.sidewalk <= 0.0F) {
                continue; // no sidewalk, so no one crosses here on foot
            }
            // Only a driver on a minor road toward the junction must stop.
            const bool stop = style.rank < topRank && arm.inbound;
            arms.push_back(layoutArm(armPath(map, network, junction, arm), junction, arm, road,
                                     stop, start, rng));
        }
    }

    // Where junctions lie close together, as on a divided road, the markings
    // of one could land on another's. A marking that would overlap one placed
    // earlier is left out, with the rest of its arm. Every crossing is placed
    // before any stop line, and every stop line before any word, so a
    // crossing always wins.
    constexpr std::size_t kMarkingsPerArm = 3; // crossing, stop line, word
    JunctionMarkings result;
    MarkingSpace space;
    for (std::size_t step = 0; step < kMarkingsPerArm; ++step) {
        for (ArmMarkings& arm : arms) {
            std::vector<Marking>& markings = arm.markings;
            if (step >= markings.size()) {
                continue;
            }
            if (!space.isClear(markings[step].area)) {
                markings.resize(step); // drops this marking and the ones after it
                continue;
            }
            space.place(markings[step].area);
            std::ranges::move(markings[step].pieces, std::back_inserter(result.pieces));
            if (step == 0) {
                result.zebras.push_back(arm.zebra); // the crossing is painted
            }
        }
    }
    return result;
}

std::vector<PaintPiece> layoutPaint(const CityMap& map, std::span<const Junction> junctions,
                                    const StreetNetwork& network) {
    std::vector<float> clearances; // how far each junction's center lines stay away
    for (const Junction& junction : junctions) {
        clearances.push_back(crossingStart(junction, map.roads) + kCrossingLength +
                             kCenterLineClearance);
    }
    std::vector<PaintPiece> pieces;

    for (std::size_t r = 0; r < map.roads.size(); ++r) {
        const Polyline line = makePolyline(map.roads[r].points);
        if (!streetStyle(map.roads[r]).centerLine || !line.usable()) {
            continue;
        }
        Mulberry32 rng(paintSeed(r, kCenterLineSalt));
        layoutCenterLine(line, junctionsNear(line, map, network, kMarkingReach), clearances, rng,
                         pieces);
    }

    // The junction markings go on top of the center lines.
    std::ranges::move(layoutJunctionMarkings(map, junctions, network).pieces,
                      std::back_inserter(pieces));
    return pieces;
}

// ---- sidewalks and curbs ----------------------------------------------------

// A ribbon along a whole road, with round ends and corners. A road end at a
// junction stays square: the crossing road covers it, and a round end could
// poke out past a narrower crossing road.
void addRoadRibbon(MeshData& mesh, const Polyline& line, const Ribbon& ribbon, float half,
                   float height, Rgba color, const PointLookup& junctions) {
    addRibbonSlice(mesh, line, ribbon, 0.0F, line.length(), height, color);
    for (const Vec2 corner : ribbon.sharpCorners) {
        addDisc(mesh, corner, half, height, color);
    }
    for (const Vec2 end : {line.points.front(), line.points.back()}) {
        if (!lookUp(junctions, end)) {
            addDisc(mesh, end, half, height, color);
        }
    }
}

// The painted stones of one curb span: every other kCurbStripeLength. They
// are counted from the road's start, so the pattern runs on across spans.
void addCurbStripes(MeshData& mesh, const Polyline& line, const Ribbon& ribbon,
                    const CurbSpan& span, Rgba color) {
    const auto first = static_cast<int>(std::floor(span.start / kCurbStripeLength));
    for (int stone = first; static_cast<float>(stone) * kCurbStripeLength < span.end; ++stone) {
        if (stone % 2 == 0) {
            continue; // a white stone: the white curb under the stripes shows
        }
        const float s0 = std::max(span.start, static_cast<float>(stone) * kCurbStripeLength);
        const float s1 = std::min(span.end, static_cast<float>(stone + 1) * kCurbStripeLength);
        addRibbonSlice(mesh, line, ribbon, s0, s1, kCurbLayerHeight, color);
    }
}

// The painted spans of one road's curbs. Away from junctions they get the
// `elsewhere` paint.
std::vector<CurbSpan> paintedCurbSpans(const Polyline& line, CurbPaint elsewhere,
                                       const CityMap& map, const StreetNetwork& network) {
    std::vector<float> stations;
    for (const JunctionOnRoad& near : junctionsNear(line, map, network, kRedCurbReach)) {
        stations.push_back(near.station);
    }
    return curbSpans(line.length(), stations, elsewhere);
}

std::vector<MaterialMesh> buildSidewalksAndCurbs(const CityMap& map, const StreetNetwork& network) {
    MeshBatcher batcher;
    // Step 0 is drawn before step 1, so every curb lies on top of every sidewalk.
    MeshData& sidewalks = batcher.meshFor(0, Material::SidewalkPavers);
    MeshData& curbs = batcher.meshFor(1, Material::Plain);
    // The colored stripes go after all the white curbs, in the same mesh. The
    // GPU draws a mesh's triangles in order, so the stripes cover the white.
    MeshData stripes;
    for (const Road& road : map.roads) {
        const StreetStyle style = streetStyle(road);
        const Polyline line = makePolyline(road.points);
        if (style.curb == CurbPaint::None || !line.usable()) {
            continue;
        }
        const float half = road.width / 2.0F;
        const float sidewalkHalf = half + style.sidewalk;
        addRoadRibbon(sidewalks, line, makeRibbon(line, sidewalkHalf), sidewalkHalf,
                      kSidewalkLayerHeight, kNoTint, network.junctions);

        const float curbHalf = half + kCurbWidth;
        const Ribbon curb = makeRibbon(line, curbHalf);
        addRoadRibbon(curbs, line, curb, curbHalf, kCurbLayerHeight, kCurbWhite, network.junctions);
        for (const CurbSpan& span : paintedCurbSpans(line, style.curb, map, network)) {
            if (span.paint == CurbPaint::RedWhite) {
                addCurbStripes(stripes, line, curb, span, kCurbRed);
            } else if (span.paint == CurbPaint::BlueWhite) {
                addCurbStripes(stripes, line, curb, span, kCurbBlue);
            }
        }
    }
    curbs.positions.insert(curbs.positions.end(), stripes.positions.begin(),
                           stripes.positions.end());
    curbs.uvs.insert(curbs.uvs.end(), stripes.uvs.begin(), stripes.uvs.end());
    curbs.colors.insert(curbs.colors.end(), stripes.colors.begin(), stripes.colors.end());
    return batcher.takeMeshes();
}

} // namespace

std::vector<Junction> findJunctions(const RoadGraph& graph, std::span<const Road> roads) {
    const StreetArms arms = findStreetArms(graph, roads);
    std::vector<Junction> junctions;
    for (std::size_t node = 0; node < arms.size(); ++node) {
        if (arms[node].size() >= 3) {
            junctions.push_back({node, graph.nodes[node], arms[node]});
        }
    }
    return junctions;
}

StreetStyle streetStyle(const Road& road) {
    if (!road.drivable) {
        return {};
    }
    const std::string_view kind = road.kind;
    constexpr std::string_view kLinkSuffix = "_link";
    const bool link = kind.ends_with(kLinkSuffix);
    const std::string_view base = link ? kind.substr(0, kind.size() - kLinkSuffix.size()) : kind;
    StreetStyle style;
    style.rank = rankOf(base);
    const bool twoLanes = road.width >= kCenterLineMinWidth;
    if (base == "primary" || base == "secondary" || base == "tertiary") {
        style.sidewalk = link ? kLinkSidewalk : kMainSidewalk;
        style.curb = link ? CurbPaint::White : CurbPaint::BlueWhite;
        style.centerLine = !link && twoLanes;
    } else if (base == "residential" || base == "unclassified" || base == "road") {
        style.sidewalk = kResidentialSidewalk;
        style.curb = CurbPaint::White;
    } else if (base == "motorway" || base == "trunk") {
        style.centerLine = !link && twoLanes; // a lane line, but no sidewalks
    }
    return style; // living_street, service, ...: nothing
}

std::vector<CurbSpan> curbSpans(float length, std::span<const float> junctionStations,
                                CurbPaint elsewhere) {
    if (length <= 0.0F) {
        return {};
    }
    // The red zones, sorted by where they start.
    std::vector<std::pair<float, float>> zones;
    for (const float station : junctionStations) {
        zones.emplace_back(std::max(0.0F, station - kRedCurbReach),
                           std::min(length, station + kRedCurbReach));
    }
    std::ranges::sort(zones);
    std::vector<CurbSpan> spans;
    float done = 0.0F; // the spans so far cover 0 to `done`
    for (const auto& [start, end] : zones) {
        if (end <= done || start >= end) {
            continue; // already covered, or a junction too far off the road
        }
        if (start <= done && !spans.empty()) {
            spans.back().end = end; // it overlaps the red span before it: grow that one
        } else {
            if (start > done) {
                spans.push_back({done, start, elsewhere});
            }
            spans.push_back({start, end, CurbPaint::RedWhite});
        }
        done = end;
    }
    if (done < length) {
        spans.push_back({done, length, elsewhere});
    }
    return spans;
}

std::vector<std::vector<CurbSpan>> roadCurbSpans(const CityMap& map,
                                                 std::span<const Junction> junctions) {
    const StreetNetwork network(map, junctions);
    std::vector<std::vector<CurbSpan>> spans(map.roads.size());
    for (std::size_t r = 0; r < map.roads.size(); ++r) {
        const StreetStyle style = streetStyle(map.roads[r]);
        const Polyline line = makePolyline(map.roads[r].points);
        if (style.curb != CurbPaint::None && line.usable()) {
            spans[r] = paintedCurbSpans(line, style.curb, map, network);
        }
    }
    return spans;
}

std::vector<std::vector<Vec2>> edgeCenterLines(const CityMap& map,
                                               std::span<const std::size_t> edges) {
    const RoadGraph& graph = map.graph;
    PointLookup nodes;
    for (std::size_t i = 0; i < graph.nodes.size(); ++i) {
        nodes.emplace(keyOf(graph.nodes[i]), i);
    }
    std::vector<std::vector<Vec2>> lines;
    lines.reserve(edges.size());
    for (const std::size_t e : edges) {
        std::vector<Vec2>& line = lines.emplace_back();
        if (e >= graph.edges.size()) {
            continue;
        }
        const RoadEdge& edge = graph.edges[e];
        if (edge.road < map.roads.size() && edge.from < graph.nodes.size() &&
            edge.to < graph.nodes.size()) {
            line = edgePoints(map.roads[edge.road].points, graph.nodes[edge.from],
                              graph.nodes[edge.to], nodes);
        }
    }
    return lines;
}

std::vector<PaintPiece> layoutRoadPaint(const CityMap& map, std::span<const Junction> junctions) {
    const StreetNetwork network(map, junctions);
    return layoutPaint(map, junctions, network);
}

std::vector<ZebraCrossing> layoutCrossings(const CityMap& map,
                                           std::span<const Junction> junctions) {
    const StreetNetwork network(map, junctions);
    return layoutJunctionMarkings(map, junctions, network).zebras;
}

StreetMeshes buildStreetMeshes(const CityMap& map) {
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    const StreetNetwork network(map, junctions);
    StreetMeshes meshes;
    meshes.underRoads = buildSidewalksAndCurbs(map, network);

    // A road end at a junction stays square, like the sidewalks and curbs.
    std::vector<Vec2> squareEnds;
    squareEnds.reserve(junctions.size());
    for (const Junction& junction : junctions) {
        squareEnds.push_back(junction.position);
    }
    meshes.roads = buildRoadMeshes(map.roads, squareEnds);

    MeshData paint;
    for (const PaintPiece& piece : layoutPaint(map, junctions, network)) {
        const Rgba color{kRoadPaint.r, kRoadPaint.g, kRoadPaint.b, piece.alpha};
        const std::vector<std::uint32_t> indices = triangulate(piece.outline);
        for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
            paint.addGroundTriangle(piece.outline[indices[i]], piece.outline[indices[i + 1]],
                                    piece.outline[indices[i + 2]], kPaintLayerHeight, color);
        }
    }
    if (!paint.positions.empty()) {
        meshes.overRoads.push_back({Material::Plain, std::move(paint)});
    }
    return meshes;
}

} // namespace haganav::core
