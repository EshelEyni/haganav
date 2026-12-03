#include "core/map/street_details.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/stop_word.hpp"
#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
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
constexpr Rgba kNoTint{255, 255, 255, 255};       // keeps the texture's own colors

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

// Points closer than this are one point. A segment needs a direction.
constexpr float kMinSegment = 0.01F;
// Where a road turns sharper than 120 degrees, its ribbon corner would shoot
// far out. So it is cut short there, and a disc fills the corner instead.
constexpr float kMinMiterCosine = 0.5F;

// ---- small vector helpers ---------------------------------------------------

Vec2 add(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.y + b.y};
}

Vec2 sub(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}

Vec2 scaled(Vec2 v, float s) {
    return {v.x * s, v.y * s};
}

float dot(Vec2 a, Vec2 b) {
    return (a.x * b.x) + (a.y * b.y);
}

float lengthOf(Vec2 v) {
    return std::hypot(v.x, v.y);
}

// The vector made one meter long, or zero if it has no length.
Vec2 unit(Vec2 v) {
    const float length = lengthOf(v);
    return length > 0.0F ? scaled(v, 1.0F / length) : Vec2{};
}

// The direction turned a quarter turn counter-clockwise: to the left.
Vec2 leftOf(Vec2 v) {
    return {-v.y, v.x};
}

// ---- center lines -------------------------------------------------------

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

// ---- ribbons --------------------------------------------------------------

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

// A flat octagon, to round off a ribbon's end or a sharp corner.
void addDisc(MeshData& mesh, Vec2 center, float radius, float height, Rgba color) {
    constexpr int kSides = 8;
    constexpr float kStep = 2.0F * std::numbers::pi_v<float> / kSides;
    for (int i = 0; i < kSides; ++i) {
        const float a0 = static_cast<float>(i) * kStep;
        const float a1 = static_cast<float>(i + 1) * kStep;
        mesh.addGroundTriangle(center, add(center, {radius * std::cos(a0), radius * std::sin(a0)}),
                               add(center, {radius * std::cos(a1), radius * std::sin(a1)}), height,
                               color);
    }
}

// ---- junction lookups -------------------------------------------------------

// Map files round every coordinate to 0.1 m, and a graph node sits exactly on
// a road point. So a point in whole decimeters names a node.
using PointKey = std::pair<std::int64_t, std::int64_t>;

PointKey keyOf(Vec2 p) {
    return {std::llround(p.x * 10.0F), std::llround(p.y * 10.0F)};
}

// Which junction sits on a point, by the point's key.
using JunctionLookup = std::map<PointKey, std::size_t>;

JunctionLookup makeLookup(std::span<const Junction> junctions) {
    JunctionLookup lookup;
    for (std::size_t i = 0; i < junctions.size(); ++i) {
        lookup.emplace(keyOf(junctions[i].position), i);
    }
    return lookup;
}

std::optional<std::size_t> junctionAt(const JunctionLookup& lookup, Vec2 p) {
    const auto found = lookup.find(keyOf(p));
    return found == lookup.end() ? std::nullopt : std::optional<std::size_t>{found->second};
}

// A junction that a road passes through or ends at.
struct JunctionOnRoad {
    float station = 0.0F; // meters along the road
    std::size_t junction = 0;
};

std::vector<JunctionOnRoad> junctionsAlong(const Polyline& line, const JunctionLookup& lookup) {
    std::vector<JunctionOnRoad> found;
    for (std::size_t i = 0; i < line.points.size(); ++i) {
        if (const auto junction = junctionAt(lookup, line.points[i])) {
            found.push_back({line.stations[i], *junction});
        }
    }
    return found;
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

// ---- road kinds -------------------------------------------------------------

bool isStreet(const Road& road) {
    return road.drivable && road.kind != "service";
}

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
    const float alpha = kPaintMinAlpha + ((kPaintMaxAlpha - kPaintMinAlpha) * rng.nextFloat());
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
std::vector<Vec2> rectangle(Vec2 origin, Vec2 along, float a0, float a1, float c0, float c1) {
    const Vec2 across = leftOf(along);
    const auto at = [&](float a, float c) {
        return add(origin, add(scaled(along, a), scaled(across, c)));
    };
    return {at(a0, c0), at(a1, c0), at(a1, c1), at(a0, c1)};
}

// The dashes of one road's center line. They stop short of each junction,
// where the crossings are.
void layoutCenterLine(const Polyline& line, std::span<const JunctionOnRoad> junctionsOnRoad,
                      std::span<const float> clearances, Mulberry32& rng,
                      std::vector<PaintPiece>& pieces) {
    constexpr float kPeriod = kCenterDashLength + kCenterDashGap;
    const Ribbon ribbon = makeRibbon(line, kCenterLineWidth / 2.0F);
    for (float start = kCenterDashGap / 2.0F; start + kCenterDashLength <= line.length();
         start += kPeriod) {
        const float end = start + kCenterDashLength;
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

// The road from a junction out along one of its arms, to the end of that
// road, and how far along it the junction's markings may reach.
struct ArmPath {
    Polyline line; // starts at the junction
    float limit = 0.0F;
};

std::optional<ArmPath> armPath(const Junction& junction, const JunctionArm& arm, const CityMap& map,
                               const JunctionLookup& lookup) {
    const Polyline road = makePolyline(map.roads[arm.road].points);
    const PointKey here = keyOf(junction.position);
    const PointKey there = keyOf(map.graph.nodes[arm.neighbor]);
    // Find the junction's point and the neighbor's point on the road. A road
    // that loops may pass a node twice, so take the closest pair.
    std::optional<std::pair<std::size_t, std::size_t>> best;
    for (std::size_t i = 0; i < road.points.size(); ++i) {
        if (keyOf(road.points[i]) != here) {
            continue;
        }
        for (std::size_t k = 0; k < road.points.size(); ++k) {
            const auto gap = [](std::size_t a, std::size_t b) { return a > b ? a - b : b - a; };
            if (k != i && keyOf(road.points[k]) == there &&
                (!best || gap(i, k) < gap(best->first, best->second))) {
                best = std::pair{i, k};
            }
        }
    }
    if (!best) {
        return std::nullopt; // the road does not link the two nodes: bad data
    }
    // Walk from the junction toward the neighbor, on to the road's end.
    const auto [from, toward] = *best;
    std::vector<Vec2> points;
    if (toward > from) {
        points.assign(road.points.begin() + static_cast<std::ptrdiff_t>(from), road.points.end());
    } else {
        points.assign(road.points.rend() - static_cast<std::ptrdiff_t>(from) - 1,
                      road.points.rend());
    }
    ArmPath path{makePolyline(points), 0.0F};
    path.limit = path.line.length();
    // The next junction on the way shares the road between the two of them.
    for (std::size_t i = 1; i < path.line.points.size(); ++i) {
        if (junctionAt(lookup, path.line.points[i])) {
            path.limit = path.line.stations[i] / 2.0F;
            break;
        }
    }
    return path;
}

// The crossing, stop line and עצור on one arm of a junction.
void layoutArm(const ArmPath& path, const Road& road, bool minor, bool inbound, float start,
               Mulberry32& rng, std::vector<PaintPiece>& pieces) {
    const float end = start + kCrossingLength;
    if (end > path.limit) {
        return;
    }
    const float half = road.width / 2.0F;

    // Zebra crossing: stripes along the road, spread evenly across it.
    const float middle = (start + end) / 2.0F;
    const Vec2 center = pointAt(path.line, middle);
    const Vec2 along = directionAt(path.line, middle);
    const float usable = road.width - (2.0F * kStripeEdgeGap);
    const int stripes =
        static_cast<int>(std::floor((usable + kZebraGap) / (kZebraStripeWidth + kZebraGap)));
    const float spread =
        (static_cast<float>(stripes) * (kZebraStripeWidth + kZebraGap)) - kZebraGap;
    for (int i = 0; i < stripes; ++i) {
        const float c0 =
            (-spread / 2.0F) + (static_cast<float>(i) * (kZebraStripeWidth + kZebraGap));
        pieces.push_back({PaintKind::ZebraStripe,
                          rectangle(center, along, -kCrossingLength / 2.0F, kCrossingLength / 2.0F,
                                    c0, c0 + kZebraStripeWidth),
                          wornAlpha(rng)});
    }
    if (!minor || !inbound) {
        return;
    }

    // Stop line, across the lane that drives toward the junction. With
    // right-hand traffic that lane is on the left of `along`, which points
    // away from the junction. A one-way road toward the junction is all one lane.
    const float laneLeft = half - kStripeEdgeGap;
    const float laneRight = road.oneway ? kStripeEdgeGap - half : 0.0F;
    const float stopStart = end + kStopLineGap;
    const float stopEnd = stopStart + kStopLineWidth;
    if (stopEnd > path.limit) {
        return;
    }
    const float stopMiddle = (stopStart + stopEnd) / 2.0F;
    pieces.push_back({PaintKind::StopLine,
                      rectangle(pointAt(path.line, stopMiddle), directionAt(path.line, stopMiddle),
                                -kStopLineWidth / 2.0F, kStopLineWidth / 2.0F, laneRight, laneLeft),
                      wornAlpha(rng)});

    // עצור in the same lane, facing the driver: the letters' tops point to
    // the junction. Their right side is the lane's outer side, the left of `along`.
    const float laneWidth = road.oneway ? road.width : half;
    const float width = std::min(laneWidth - (2.0F * kLaneEdgeGap), kStopTextMaxWidth);
    const float textStart = stopEnd + kStopTextGap;
    const float textEnd = textStart + kStopTextLength;
    if (width < kStopTextMinWidth || textEnd > path.limit) {
        return;
    }
    const float textMiddle = (textStart + textEnd) / 2.0F;
    const Vec2 forward = scaled(directionAt(path.line, textMiddle), -1.0F); // toward the junction
    const Vec2 right = leftOf(scaled(forward, -1.0F));                      // the reader's right
    const Vec2 origin =
        add(pointAt(path.line, textMiddle), scaled(right, road.oneway ? 0.0F : half / 2.0F));
    const std::uint8_t alpha = wornAlpha(rng);
    for (std::vector<Vec2>& letter : stopWordOutlines(width, kStopTextLength)) {
        // (right, forward) is a turn of the (x, y) frame, with no mirror, so
        // the letters stay counter-clockwise.
        for (Vec2& p : letter) {
            p = add(origin, add(scaled(right, p.x), scaled(forward, p.y)));
        }
        pieces.push_back({PaintKind::StopText, std::move(letter), alpha});
    }
}

void appendMesh(MeshData& to, const MeshData& from) {
    to.positions.insert(to.positions.end(), from.positions.begin(), from.positions.end());
    to.uvs.insert(to.uvs.end(), from.uvs.begin(), from.uvs.end());
    to.colors.insert(to.colors.end(), from.colors.begin(), from.colors.end());
}

// A ribbon along a whole road, with round ends and corners. A road end at a
// junction stays square: the crossing road covers it, and a round end could
// poke out past a narrower crossing road.
void addRoadRibbon(MeshData& mesh, const Polyline& line, float half, float height, Rgba color,
                   const JunctionLookup& lookup) {
    const Ribbon ribbon = makeRibbon(line, half);
    addRibbonSlice(mesh, line, ribbon, 0.0F, line.length(), height, color);
    for (const Vec2 corner : ribbon.sharpCorners) {
        addDisc(mesh, corner, half, height, color);
    }
    for (const Vec2 end : {line.points.front(), line.points.back()}) {
        if (!junctionAt(lookup, end)) {
            addDisc(mesh, end, half, height, color);
        }
    }
}

// The painted stones of one curb span: every other kCurbStripeLength. The
// count runs from the road's start, so the stripes line up across spans.
void addCurbStripes(MeshData& mesh, const Polyline& line, const Ribbon& ribbon,
                    const CurbSpan& span, Rgba color) {
    const auto first = static_cast<int>(std::floor(span.start / kCurbStripeLength));
    for (int stone = first; static_cast<float>(stone) * kCurbStripeLength < span.end; ++stone) {
        if (stone % 2 == 0) {
            continue; // the white stones are the curb under the stripes
        }
        const float s0 = std::max(span.start, static_cast<float>(stone) * kCurbStripeLength);
        const float s1 = std::min(span.end, static_cast<float>(stone + 1) * kCurbStripeLength);
        addRibbonSlice(mesh, line, ribbon, s0, s1, kCurbLayerHeight, color);
    }
}

} // namespace

std::vector<Junction> findJunctions(const RoadGraph& graph, std::span<const Road> roads) {
    // The arms of each node, keyed by neighbor. A std::map keeps one entry per
    // neighbor, however many edges lead there, and keeps them sorted.
    std::vector<std::map<std::size_t, JunctionArm>> arms(graph.nodes.size());
    for (const RoadEdge& edge : graph.edges) {
        if (edge.from >= graph.nodes.size() || edge.to >= graph.nodes.size() ||
            edge.road >= roads.size() || edge.from == edge.to || !isStreet(roads[edge.road])) {
            continue;
        }
        // try_emplace adds the arm only if that neighbor has none yet.
        JunctionArm& out = arms[edge.from].try_emplace(edge.to, JunctionArm{edge.to, edge.road, false}).first->second;
        JunctionArm& in = arms[edge.to].try_emplace(edge.from, JunctionArm{edge.from, edge.road, false}).first->second;
        // Two roads may link the same nodes. The lower road index wins, so the
        // answer does not depend on the order of the edges.
        out.road = std::min(out.road, edge.road);
        in.road = std::min(in.road, edge.road);
        in.inbound = true; // this edge drives toward edge.to
    }
    std::vector<Junction> junctions;
    for (std::size_t node = 0; node < arms.size(); ++node) {
        if (arms[node].size() < 3) {
            continue;
        }
        Junction& junction = junctions.emplace_back();
        junction.node = node;
        junction.position = graph.nodes[node];
        for (const auto& [neighbor, arm] : arms[node]) {
            junction.arms.push_back(arm);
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
    const bool wide = road.width >= kCenterLineMinWidth;
    if (base == "primary" || base == "secondary" || base == "tertiary") {
        style.sidewalk = link ? kLinkSidewalk : kMainSidewalk;
        style.curb = link ? CurbPaint::White : CurbPaint::BlueWhite;
        style.centerLine = !link && wide;
    } else if (base == "residential" || base == "unclassified" || base == "road") {
        style.sidewalk = kResidentialSidewalk;
        style.curb = CurbPaint::White;
    } else if (base == "motorway" || base == "trunk") {
        style.centerLine = !link && wide; // a lane line, but no sidewalks
    }
    return style;
}

std::vector<CurbSpan> curbSpans(float length, std::span<const float> junctionStations,
                                CurbPaint elsewhere) {
    if (length <= 0.0F) {
        return {};
    }
    std::vector<std::pair<float, float>> zones;
    for (const float station : junctionStations) {
        zones.emplace_back(std::max(0.0F, station - kRedCurbReach),
                           std::min(length, station + kRedCurbReach));
    }
    std::ranges::sort(zones);
    std::vector<CurbSpan> spans;
    float done = 0.0F; // the spans cover 0 to `done`
    for (auto [start, end] : zones) {
        if (end <= done) {
            continue; // inside a zone already covered, or past the road's end
        }
        start = std::max(start, done);
        if (start > done) {
            spans.push_back({done, start, elsewhere});
        } else if (!spans.empty()) {
            spans.back().end = end; // overlaps the red span before it
            done = end;
            continue;
        }
        spans.push_back({start, end, CurbPaint::RedWhite});
        done = end;
    }
    if (done < length) {
        spans.push_back({done, length, elsewhere});
    }
    return spans;
}

std::vector<PaintPiece> layoutRoadPaint(const CityMap& map, std::span<const Junction> junctions) {
    const JunctionLookup lookup = makeLookup(junctions);
    std::vector<float> starts;     // where each junction's crossings start
    std::vector<float> clearances; // how far its center lines stay away
    for (const Junction& junction : junctions) {
        starts.push_back(crossingStart(junction, map.roads));
        clearances.push_back(starts.back() + kCrossingLength + kCenterLineClearance);
    }
    std::vector<PaintPiece> pieces;

    for (std::size_t r = 0; r < map.roads.size(); ++r) {
        if (!streetStyle(map.roads[r]).centerLine) {
            continue;
        }
        const Polyline line = makePolyline(map.roads[r].points);
        if (!line.usable()) {
            continue;
        }
        Mulberry32 rng(paintSeed(r, kCenterLineSalt));
        layoutCenterLine(line, junctionsAlong(line, lookup), clearances, rng, pieces);
    }

    for (std::size_t j = 0; j < junctions.size(); ++j) {
        const Junction& junction = junctions[j];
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
            if (const std::optional<ArmPath> path = armPath(junction, arm, map, lookup)) {
                layoutArm(*path, road, style.rank < topRank, arm.inbound, starts[j], rng, pieces);
            }
        }
    }
    return pieces;
}

StreetDetailMeshes buildStreetDetailMeshes(const CityMap& map) {
    const std::vector<Junction> junctions = findJunctions(map.graph, map.roads);
    const JunctionLookup lookup = makeLookup(junctions);

    MeshBatcher batcher;
    // Step 0 before step 1: every sidewalk lies under every curb.
    MeshData& sidewalks = batcher.meshFor(0, Material::SidewalkPavers);
    MeshData& curbs = batcher.meshFor(1, Material::Plain);
    MeshData stripes; // goes after the white curbs, in the same mesh, so it covers them
    for (const Road& road : map.roads) {
        const StreetStyle style = streetStyle(road);
        const Polyline line = makePolyline(road.points);
        if ((style.sidewalk <= 0.0F && style.curb == CurbPaint::None) || !line.usable()) {
            continue;
        }
        const float half = road.width / 2.0F;
        if (style.sidewalk > 0.0F) {
            addRoadRibbon(sidewalks, line, half + style.sidewalk, kSidewalkLayerHeight, kNoTint,
                          lookup);
        }
        if (style.curb == CurbPaint::None) {
            continue;
        }
        addRoadRibbon(curbs, line, half + kCurbWidth, kCurbLayerHeight, kCurbWhite, lookup);
        std::vector<float> stations;
        for (const JunctionOnRoad& j : junctionsAlong(line, lookup)) {
            stations.push_back(j.station);
        }
        const Ribbon ribbon = makeRibbon(line, half + kCurbWidth);
        for (const CurbSpan& span : curbSpans(line.length(), stations, style.curb)) {
            if (span.paint == CurbPaint::RedWhite) {
                addCurbStripes(stripes, line, ribbon, span, kCurbRed);
            } else if (span.paint == CurbPaint::BlueWhite) {
                addCurbStripes(stripes, line, ribbon, span, kCurbBlue);
            }
        }
    }
    appendMesh(curbs, stripes);

    MeshData paint;
    for (const PaintPiece& piece : layoutRoadPaint(map, junctions)) {
        const Rgba color{kRoadPaint.r, kRoadPaint.g, kRoadPaint.b, piece.alpha};
        const std::vector<std::uint32_t> indices = triangulate(piece.outline);
        for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
            paint.addGroundTriangle(piece.outline[indices[i]], piece.outline[indices[i + 1]],
                                    piece.outline[indices[i + 2]], kPaintLayerHeight, color);
        }
    }

    StreetDetailMeshes meshes;
    meshes.underRoads = batcher.takeMeshes();
    if (!paint.positions.empty()) {
        meshes.overRoads.push_back({Material::Plain, std::move(paint)});
    }
    return meshes;
}

} // namespace haganav::core
