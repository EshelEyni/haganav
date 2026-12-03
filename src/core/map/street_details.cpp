#include "core/map/street_details.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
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
constexpr Rgba kNoTint{255, 255, 255, 255}; // keeps the texture's own colors

// Sidewalk widths, on each side of the road.
constexpr float kMainSidewalk = 3.2F;        // tertiary, secondary, primary
constexpr float kResidentialSidewalk = 2.4F; // residential, unclassified
constexpr float kLinkSidewalk = 1.5F;        // slip roads between big roads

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

// ---- center lines and ribbons -----------------------------------------------

// A road's center line, with each point's distance along it (its station).
struct Polyline {
    std::vector<Vec2> points;
    std::vector<float> stations; // meters from the first point

    [[nodiscard]] float length() const { return stations.empty() ? 0.0F : stations.back(); }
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
            const float cosine = (middle.x * next.x) + (middle.y * next.y);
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

// Adds the part of a ribbon from station s0 to station s1, as one quad for
// each segment it touches.
void addRibbonSlice(MeshData& mesh, const Polyline& line, const Ribbon& ribbon, float s0, float s1,
                    float height, Rgba color) {
    for (std::size_t i = 0; i + 1 < line.points.size(); ++i) {
        const float a = line.stations[i];
        const float b = line.stations[i + 1];
        if (b <= s0) {
            continue; // this segment ends before the slice starts
        }
        if (a >= s1) {
            break; // and from here on, every segment starts after it ends
        }
        const float t0 = (std::max(s0, a) - a) / (b - a);
        const float t1 = (std::min(s1, b) - a) / (b - a);
        const Vec2 l0 = lerp(ribbon.left[i], ribbon.left[i + 1], t0);
        const Vec2 l1 = lerp(ribbon.left[i], ribbon.left[i + 1], t1);
        const Vec2 r0 = lerp(ribbon.right[i], ribbon.right[i + 1], t0);
        const Vec2 r1 = lerp(ribbon.right[i], ribbon.right[i + 1], t1);
        // r0 -> r1 -> l1 turns left (counter-clockwise), so it faces up.
        mesh.addGroundTriangle(r0, r1, l1, height, color);
        mesh.addGroundTriangle(r0, l1, l0, height, color);
    }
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

// ---- junctions on roads -----------------------------------------------------

// Map files round every coordinate to 0.1 m, and a graph node sits exactly on
// a road point. So a point in whole decimeters names a node.
using PointKey = std::pair<std::int64_t, std::int64_t>;

PointKey keyOf(Vec2 p) {
    return {std::llround(p.x * 10.0F), std::llround(p.y * 10.0F)};
}

// The points where junctions are. A std::map finds a key in about log2(n)
// steps: about 11 for Rosh HaAyin's 1,600 junctions.
using JunctionPoints = std::map<PointKey, std::size_t>;

JunctionPoints makeJunctionPoints(std::span<const Junction> junctions) {
    JunctionPoints points;
    for (std::size_t i = 0; i < junctions.size(); ++i) {
        points.emplace(keyOf(junctions[i].position), i);
    }
    return points;
}

bool isJunctionAt(const JunctionPoints& junctions, Vec2 p) {
    return junctions.contains(keyOf(p));
}

// The stations of the junctions that a road passes through or ends at.
std::vector<float> junctionStations(const Polyline& line, const JunctionPoints& junctions) {
    std::vector<float> stations;
    for (std::size_t i = 0; i < line.points.size(); ++i) {
        if (isJunctionAt(junctions, line.points[i])) {
            stations.push_back(line.stations[i]);
        }
    }
    return stations;
}

bool isStreet(const Road& road) {
    return road.drivable && road.kind != "service";
}

// A ribbon along a whole road, with round ends and corners. A road end at a
// junction stays square: the crossing road covers it, and a round end could
// poke out past a narrower crossing road.
void addRoadRibbon(MeshData& mesh, const Polyline& line, const Ribbon& ribbon, float half,
                   float height, Rgba color, const JunctionPoints& junctions) {
    addRibbonSlice(mesh, line, ribbon, 0.0F, line.length(), height, color);
    for (const Vec2 corner : ribbon.sharpCorners) {
        addDisc(mesh, corner, half, height, color);
    }
    for (const Vec2 end : {line.points.front(), line.points.back()}) {
        if (!isJunctionAt(junctions, end)) {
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
        // An edge is an arm at both of its ends, even on a one-way road.
        for (const auto& [node, neighbor] :
             {std::pair{edge.from, edge.to}, std::pair{edge.to, edge.from}}) {
            // try_emplace adds an arm only if that neighbor has none yet.
            JunctionArm& arm =
                arms[node].try_emplace(neighbor, JunctionArm{neighbor, edge.road}).first->second;
            // Two roads may link the same two nodes. The lower road index
            // wins, so the answer never depends on the order of the edges.
            arm.road = std::min(arm.road, edge.road);
        }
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
    if (base == "primary" || base == "secondary" || base == "tertiary") {
        if (link) {
            return {kLinkSidewalk, CurbPaint::White};
        }
        return {kMainSidewalk, CurbPaint::BlueWhite};
    }
    if (base == "residential" || base == "unclassified" || base == "road") {
        return {kResidentialSidewalk, CurbPaint::White};
    }
    return {}; // motorway, trunk, living_street, service, ...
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
            continue; // already covered, or a junction off the road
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

std::vector<MaterialMesh> buildSidewalkAndCurbMeshes(const CityMap& map) {
    const JunctionPoints junctions = makeJunctionPoints(findJunctions(map.graph, map.roads));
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
        if (style.curb == CurbPaint::None || line.points.size() < 2) {
            continue;
        }
        const float half = road.width / 2.0F;
        const float sidewalkHalf = half + style.sidewalk;
        addRoadRibbon(sidewalks, line, makeRibbon(line, sidewalkHalf), sidewalkHalf,
                      kSidewalkLayerHeight, kNoTint, junctions);

        const float curbHalf = half + kCurbWidth;
        const Ribbon curb = makeRibbon(line, curbHalf);
        addRoadRibbon(curbs, line, curb, curbHalf, kCurbLayerHeight, kCurbWhite, junctions);
        const std::vector<float> stations = junctionStations(line, junctions);
        for (const CurbSpan& span : curbSpans(line.length(), stations, style.curb)) {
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

} // namespace haganav::core
