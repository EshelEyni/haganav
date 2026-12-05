#include "core/traffic/lanes.hpp"

#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Points closer than this are one point. A segment needs a direction.
// parked_cars.cpp uses the same rule.
constexpr float kMinSegment = 0.01F;

// Two segment normals that add up to less than this point opposite ways:
// the road turns fully back on itself, and the corner has no miter.
constexpr float kFoldBack = 1e-4F;

// A stretch of one road: its points from index `from` to index `to`.
// When `from` comes after `to`, the stretch runs against the point order.
struct Stretch {
    std::size_t from = 0;
    std::size_t to = 0;

    [[nodiscard]] bool forward() const { return from < to; }
    [[nodiscard]] std::size_t low() const { return std::min(from, to); }
    [[nodiscard]] std::size_t high() const { return std::max(from, to); }

    // "= default" asks the compiler to write the comparison: it compares
    // every member in order.
    friend bool operator==(const Stretch&, const Stretch&) = default;
};

// What every edge on one road shares.
struct RoadFacts {
    std::vector<float> stations; // meters along the road, at each point
    std::vector<PointKey> nodes; // the graph nodes on this road, sorted
    std::vector<Stretch> taken;  // the stretches that earlier edges took
    bool leftParked = false;     // a parked car stands left of the point order
    bool rightParked = false;    // a parked car stands right of the point order
};

std::vector<float> stationsOf(std::span<const Vec2> points) {
    std::vector<float> stations;
    stations.reserve(points.size());
    float total = 0.0F;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (i > 0) {
            total += lengthOf(sub(points[i], points[i - 1]));
        }
        stations.push_back(total);
    }
    return stations;
}

// Finds the stretch of `road` that an edge covers. Graph nodes are exact
// copies of road points (see tools/mapgen/graph.py), so their keys match.
//
// A road can pass one node twice: a closed road starts and ends at the same
// node. Then more than one stretch fits. They are ranked, best first:
//   1. No other graph node of this road lies inside it. The map pipeline
//      cuts a road at each of its nodes, so an edge never passes one.
//   2. Its length is within kEdgeLengthTolerance of the edge's length.
//   3. No earlier edge took it. Each stretch carries one edge each way.
//   4. Its length is the closest.
// A tie goes to the first stretch found. So the answer never depends on luck.
std::optional<Stretch> findStretch(const Road& road, RoadFacts& facts, const RoadEdge& edge,
                                   PointKey fromKey, PointKey toKey) {
    std::vector<std::size_t> starts;
    std::vector<std::size_t> ends;
    for (std::size_t i = 0; i < road.points.size(); ++i) {
        const PointKey key = keyOf(road.points[i]);
        if (key == fromKey) {
            starts.push_back(i);
        }
        if (key == toKey) {
            ends.push_back(i);
        }
    }

    std::optional<Stretch> best;
    // A std::tuple compares its members in order, like words in a dictionary.
    // false sorts before true, so a smaller rank is a better stretch.
    std::tuple<bool, bool, bool, float> bestRank;
    for (const std::size_t from : starts) {
        for (const std::size_t to : ends) {
            // A one-way edge always follows the point order (docs/map-format.md).
            if (from == to || (road.oneway && from > to)) {
                continue;
            }
            const Stretch stretch{from, to};
            bool passesNode = false;
            for (std::size_t k = stretch.low() + 1; k < stretch.high() && !passesNode; ++k) {
                passesNode = std::ranges::binary_search(facts.nodes, keyOf(road.points[k]));
            }
            const float miss = std::abs(facts.stations[stretch.high()] -
                                        facts.stations[stretch.low()] - edge.length);
            // any_of with a lambda, not ranges::find. Under clang (which
            // clang-tidy uses), MSVC's library sends find on this 16-byte
            // struct to a fast path that only knows 1, 2, 4 and 8-byte values.
            // That path fails to compile with "unexpected size".
            const bool taken = std::ranges::any_of(
                facts.taken, [&](const Stretch& other) { return other == stretch; });
            const std::tuple rank{passesNode, miss > kEdgeLengthTolerance, taken, miss};
            if (!best || rank < bestRank) {
                best = stretch;
                bestRank = rank;
            }
        }
    }
    if (best) {
        facts.taken.push_back(*best);
    }
    return best;
}

// The points with each repeated point dropped.
std::vector<Vec2> withoutRepeats(std::span<const Vec2> points) {
    std::vector<Vec2> line;
    line.reserve(points.size());
    for (const Vec2 p : points) {
        if (line.empty() || lengthOf(sub(p, line.back())) >= kMinSegment) {
            line.push_back(p);
        }
    }
    return line;
}

// Moves a line `offset` meters sideways: + is left of its direction.
//
// An end point moves straight out from its one segment. A corner point moves
// along the corner's miter, the line that halves the corner. Moved that far,
// it is `offset` from the lines of both its segments, so the two moved
// segments meet. A sharp corner needs a long miter. It is capped at
// kMaxMiterRatio times the offset.
std::vector<Vec2> offsetLine(std::span<const Vec2> line, float offset) {
    if (line.size() < 2) {
        // A stretch with no length has no direction to move sideways in.
        return line.empty() ? std::vector<Vec2>{} : std::vector<Vec2>{line[0], line[0]};
    }
    const float cap = kMaxMiterRatio * std::abs(offset);
    std::vector<Vec2> out;
    out.reserve(line.size());
    for (std::size_t i = 0; i < line.size(); ++i) {
        if (i == 0 || i + 1 == line.size()) {
            const Vec2 along = i == 0 ? sub(line[1], line[0]) : sub(line[i], line[i - 1]);
            out.push_back(add(line[i], scaled(leftOf(unit(along)), offset)));
            continue;
        }
        const Vec2 normalIn = leftOf(unit(sub(line[i], line[i - 1])));
        const Vec2 normalOut = leftOf(unit(sub(line[i + 1], line[i])));
        const Vec2 sum = add(normalIn, normalOut);
        const float sumLength = lengthOf(sum);
        // The two normals add up to the miter's direction. A full U-turn has
        // none, so it is treated like the sharpest left turn: its miter
        // points back along the road.
        const Vec2 miter = sumLength < kFoldBack ? leftOf(normalIn) : scaled(sum, 1.0F / sumLength);
        // Half of sumLength is the cosine of half the turn. A point
        // offset / cos(half turn) along the miter is `offset` from both lines.
        const float cosHalfTurn = sumLength / 2.0F;
        const float reach = std::abs(offset) < cap * cosHalfTurn ? offset / cosHalfTurn
                                                                 : std::copysign(cap, offset);
        out.push_back(add(line[i], scaled(miter, reach)));
    }
    return out;
}

// How far a lane sits from its road's center line, in meters, + to the left
// of the point order. `forward` is true if the lane follows the point order.
float laneOffset(const Road& road, const RoadFacts& facts, bool forward, float carWidth) {
    const float half = road.width / 2.0F;
    const float parkedWidth = carWidth + kParkedCarCurbGap;
    // The open part of the road runs from `right` to `left`.
    const float right = facts.rightParked ? parkedWidth - half : -half;
    const float left = facts.leftParked ? half - parkedWidth : half;
    const float middle = (right + left) / 2.0F;
    // A road too narrow for its parked cars has no open part. Its lanes meet
    // in the middle of the gap.
    if (road.oneway || right >= left) {
        return middle;
    }
    // Israel drives on the right. Seen in the point order, a forward lane
    // keeps to the right half. A backward lane drives the other way, so the
    // left half is its right.
    return forward ? (right + middle) / 2.0F : (middle + left) / 2.0F;
}

} // namespace

float laneSpeedLimit(std::string_view kind) {
    if (kind == "primary" || kind == "secondary") {
        return kSpeedLimitMainRoad;
    }
    if (kind == "tertiary") {
        return kSpeedLimitTertiary;
    }
    if (kind.ends_with("_link")) {
        return kSpeedLimitLink;
    }
    if (kind == "service") {
        return kSpeedLimitService;
    }
    if (kind == "living_street") {
        return kSpeedLimitLivingStreet;
    }
    return kSpeedLimitStreet;
}

bool aiMayDrive(std::string_view kind) {
    return kind != "service" && kind != "living_street" && kind != "track";
}

std::vector<Lane> buildLanes(const CityMap& map, std::span<const ParkedCar> parked,
                             Vec2 carHalfSize) {
    const std::vector<Vec2>& nodes = map.graph.nodes;
    const std::vector<RoadEdge>& edges = map.graph.edges;
    // The map loader checks every index. A map made in code might not.
    const auto validEdge = [&](const RoadEdge& edge) {
        return edge.road < map.roads.size() && edge.from < nodes.size() && edge.to < nodes.size();
    };
    // A car with no proper width takes no room.
    const float carWidth =
        std::isfinite(carHalfSize.y) && carHalfSize.y > 0.0F ? 2.0F * carHalfSize.y : 0.0F;

    std::vector<RoadFacts> facts(map.roads.size());
    for (const RoadEdge& edge : edges) {
        if (validEdge(edge)) {
            facts[edge.road].nodes.push_back(keyOf(nodes[edge.from]));
            facts[edge.road].nodes.push_back(keyOf(nodes[edge.to]));
        }
    }
    for (std::size_t r = 0; r < facts.size(); ++r) {
        RoadFacts& road = facts[r];
        if (road.nodes.empty()) {
            continue; // no edge uses this road
        }
        // Sorted and with no repeats, so binary_search can look a node up fast.
        std::ranges::sort(road.nodes);
        const auto repeats = std::ranges::unique(road.nodes);
        road.nodes.erase(repeats.begin(), repeats.end());
        road.stations = stationsOf(map.roads[r].points);
    }
    for (const ParkedCar& car : parked) {
        if (car.road >= facts.size()) {
            continue;
        }
        // A side of 0 means no road placed the car (the test scene's cars).
        if (car.side > 0.0F) {
            facts[car.road].leftParked = true;
        } else if (car.side < 0.0F) {
            facts[car.road].rightParked = true;
        }
    }

    std::vector<Lane> lanes;
    lanes.reserve(edges.size());
    for (std::size_t e = 0; e < edges.size(); ++e) {
        const RoadEdge& edge = edges[e];
        Lane lane;
        lane.edge = e;
        if (!validEdge(edge)) {
            // Still one lane per edge, so lanes[i] always belongs to edges[i].
            lanes.push_back(std::move(lane));
            continue;
        }
        const Road& road = map.roads[edge.road];
        RoadFacts& roadFacts = facts[edge.road];
        lane.speedLimit = laneSpeedLimit(road.kind);
        lane.aiAllowed = road.drivable && aiMayDrive(road.kind);

        const Vec2 fromPoint = nodes[edge.from];
        const Vec2 toPoint = nodes[edge.to];
        std::vector<Vec2> line;
        bool forward = true;
        if (const std::optional<Stretch> stretch =
                findStretch(road, roadFacts, edge, keyOf(fromPoint), keyOf(toPoint))) {
            forward = stretch->forward();
            // A span is a view of part of the vector. It copies nothing.
            line =
                withoutRepeats(std::span(road.points)
                                   .subspan(stretch->low(), stretch->high() - stretch->low() + 1));
        } else {
            // The nodes are not on the road: broken data. A straight line
            // between them, already in driving order, still gives a path.
            line = withoutRepeats(std::array{fromPoint, toPoint});
        }
        lane.points = offsetLine(line, laneOffset(road, roadFacts, forward, carWidth));
        if (!forward) {
            std::ranges::reverse(lane.points); // now from the `from` node to the `to` node
        }
        lanes.push_back(std::move(lane));
    }
    return lanes;
}

} // namespace haganav::core
