#include "core/police/street_net.hpp"

#include "core/map/mesh_helpers.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();
constexpr float kNetCellSize = 32.0F; // meters

// Points of a way closer than this are one point.
constexpr float kMinStep = 0.01F; // meters

// The point `station` meters along a line.
Vec2 pointAt(std::span<const Vec2> points, std::span<const float> stations, float station) {
    // The first point past `station` ends the segment we want. The search
    // leaves out both end points, so there is always a segment.
    const auto after = std::upper_bound(stations.begin() + 1, stations.end() - 1, station);
    const auto i = static_cast<std::size_t>(after - stations.begin());
    const float length = stations[i] - stations[i - 1];
    if (!(length > 0.0F)) {
        return points[i];
    }
    const float share = std::clamp((station - stations[i - 1]) / length, 0.0F, 1.0F);
    return lerp(points[i - 1], points[i], share);
}

void addPoint(std::vector<Vec2>& line, Vec2 p) {
    if (line.empty() || lengthOf(sub(p, line.back())) >= kMinStep) {
        line.push_back(p);
    }
}

float lineLength(std::span<const Vec2> line) {
    float length = 0.0F;
    for (std::size_t i = 1; i < line.size(); ++i) {
        length += lengthOf(sub(line[i], line[i - 1]));
    }
    return length;
}

// The first `length` meters of a line.
std::vector<Vec2> firstPart(std::span<const Vec2> line, float length) {
    std::vector<Vec2> part{line.front()};
    float left = length;
    for (std::size_t i = 1; i < line.size(); ++i) {
        const float step = lengthOf(sub(line[i], line[i - 1]));
        if (step >= left) {
            addPoint(part, lerp(line[i - 1], line[i], left / step));
            break;
        }
        part.push_back(line[i]);
        left -= step;
    }
    return part;
}

// The line with each corner replaced by two points, one on each of its sides.
// They lie a quarter of the side away from the corner, or kMaxCornerCut on a
// long side. The two ends stay. This is Chaikin's corner cutting. Each round
// makes the turns half as sharp.
std::vector<Vec2> rounded(std::span<const Vec2> line) {
    if (line.size() < 3) {
        return {line.begin(), line.end()};
    }
    std::vector<Vec2> out{line.front()};
    out.reserve(2 * line.size());
    for (std::size_t i = 1; i + 1 < line.size(); ++i) {
        for (const Vec2 neighbor : {line[i - 1], line[i + 1]}) {
            const Vec2 side = sub(neighbor, line[i]);
            const float cut = std::min(lengthOf(side) / 4.0F, kMaxCornerCut);
            out.push_back(add(line[i], scaled(unit(side), cut)));
        }
    }
    out.push_back(line.back());
    return out;
}

} // namespace

StreetNet::StreetNet(const CityMap& map, const Routes& routes)
    : streets_(routes.edges().size()), leaving_(map.graph.nodes.size()),
      arriving_(map.graph.nodes.size()), grid_(GrowingBox{Vec2{}, Vec2{}}, kNetCellSize) {
    GrowingBox area;
    for (std::size_t e = 0; e < streets_.size(); ++e) {
        const RoadEdge& edge = routes.edges()[e];
        // Routes gives a trim only to an edge with a proper lane.
        if (!routes.trim(e) || !map.roads[edge.road].drivable) {
            continue;
        }
        Street& street = streets_[e];
        street.from = edge.from;
        street.to = edge.to;
        street.points = routes.lanes()[e].points;
        // A one-way street never has a twin. The check matters for a one-way
        // loop with two nodes: there, reverseOf() can name the other half of
        // the loop. Then the goal counted on both halves, and a way could end
        // on the wrong side of the loop.
        if (!map.roads[edge.road].oneway) {
            street.twin = routes.reverseOf(e);
        }
        float station = 0.0F;
        for (std::size_t i = 0; i < street.points.size(); ++i) {
            if (i > 0) {
                station += lengthOf(sub(street.points[i], street.points[i - 1]));
                segments_.push_back({.edge = e, .index = i - 1});
            }
            street.stations.push_back(station);
        }
        area.add(boxOf(street.points));

        leaving_[street.from].push_back({.edge = e});
        arriving_[street.to].push_back({.edge = e});
        if (!street.twin) {
            leaving_[street.to].push_back({.edge = e, .wrongWay = true});
            arriving_[street.from].push_back({.edge = e, .wrongWay = true});
        }
    }
    if (segments_.empty()) {
        return; // a map with no streets keeps its one empty cell
    }

    grid_ = GridIndex<std::vector<std::size_t>>(area, kNetCellSize);
    for (std::size_t s = 0; s < segments_.size(); ++s) {
        const std::vector<Vec2>& points = streets_[segments_[s].edge].points;
        const GrowingBox box = boxOf(std::span(points).subspan(segments_[s].index, 2));
        grid_.forCells(box, [s](std::vector<std::size_t>& cell) { cell.push_back(s); });
    }
}

std::optional<StreetSpot> StreetNet::closest(Vec2 p, float reach,
                                             std::optional<float> heading) const {
    if (!isFinite(p) || !std::isfinite(reach) || (heading && !std::isfinite(*heading))) {
        return std::nullopt;
    }
    const Vec2 facing = heading ? Vec2{std::cos(*heading), std::sin(*heading)} : Vec2{};

    std::optional<StreetSpot> best;
    float bestCost = kInfinity;
    const auto look = [&](const std::vector<std::size_t>& cell) {
        for (const std::size_t s : cell) {
            const Segment& segment = segments_[s];
            const Street& street = streets_[segment.edge];
            const Vec2 a = street.points[segment.index];
            const Vec2 along = sub(street.points[segment.index + 1], a);
            const float length = lengthOf(along);
            if (!(length > 0.0F)) {
                continue;
            }
            const Vec2 direction = scaled(along, 1.0F / length);
            const float meters = std::clamp(dot(sub(p, a), direction), 0.0F, length);
            const Vec2 point = add(a, scaled(direction, meters));
            const float distance = lengthOf(sub(p, point));
            // The cosine of the angle between the car and the lane: 1 along
            // it, 0 across it, -1 against it.
            const float cosine = heading ? dot(facing, direction) : 1.0F;
            // A one-way street has one lane line for both directions. So a car
            // that drives it the wrong way is on the right line too.
            const float fit = street.twin ? cosine : std::abs(cosine);
            const float cost = distance + ((1.0F - fit) * kHeadingCost);
            if (distance <= reach && cost < bestCost) {
                bestCost = cost;
                best = StreetSpot{.edge = segment.edge,
                                  .station = street.stations[segment.index] + meters,
                                  .point = point,
                                  .direction = direction,
                                  .distance = distance,
                                  .facesBack = cosine < 0.0F};
            }
        }
    };
    grid_.forCells(GrowingBox{p, p}.grown(reach), look);
    return best;
}

StreetField StreetNet::fieldTo(const StreetSpot& goal, float limit) const {
    StreetField field{.goal = goal, .toGoal = std::vector<float>(leaving_.size(), kInfinity)};
    if (!knows(goal)) {
        return field;
    }

    // Dijkstra's search. The queue always gives the open node with the lowest
    // cost. std::priority_queue puts the largest item on top, so std::greater
    // turns the order around.
    using Open = std::pair<float, std::size_t>; // cost, node
    std::priority_queue<Open, std::vector<Open>, std::greater<>> open;
    const auto offer = [&](std::size_t node, float cost) {
        // A NaN limit fails this test too, so then nothing is reached.
        if (cost <= limit && cost < field.toGoal[node]) {
            field.toGoal[node] = cost;
            open.emplace(cost, node);
        }
    };

    // Cars reach the goal from both ends of its street. With only one of the
    // two, cars circled the block for good.
    const Leg along{.edge = goal.edge};
    offer(streets_[goal.edge].from, costFrom(along, 0.0F, field));
    offer(streets_[goal.edge].to, costFrom(opposite(along), 0.0F, field));

    while (!open.empty()) {
        const auto [cost, node] = open.top();
        open.pop();
        if (cost > field.toGoal[node]) {
            continue; // a cheaper way to this node was found in the meantime
        }
        for (const Leg leg : arriving_[node]) {
            const Street& street = streets_[leg.edge];
            const float meters = street.length() * (leg.wrongWay ? kWrongWayCost : 1.0F);
            offer(leg.wrongWay ? street.to : street.from, cost + meters);
        }
    }
    return field;
}

std::vector<Vec2> StreetNet::wayAlong(const StreetField& field, const StreetSpot& from,
                                      float length) const {
    if (field.toGoal.size() != leaving_.size() || !knows(field.goal) || !knows(from) ||
        !(length > 0.0F)) {
        return {};
    }

    // Set off along the lane, or the other way. One of the two needs a turn.
    Leg leg{.edge = from.edge};
    float start = std::clamp(from.station, 0.0F, streets_[from.edge].length());
    const Leg back = opposite(leg);
    const float backStart = mirrored(leg, start);
    const float costAlong =
        costFrom(leg, start, field) + (from.facesBack ? kTurnAtStartCost : 0.0F);
    const float costBack =
        costFrom(back, backStart, field) + (from.facesBack ? 0.0F : kTurnAtStartCost);
    if (!std::isfinite(std::min(costAlong, costBack))) {
        return {};
    }
    if (costBack < costAlong) {
        leg = back;
        start = backStart;
    }

    std::vector<Vec2> line{from.point};
    for (int count = 1;; ++count) {
        const float whole = streets_[leg.edge].length();
        const float cut = std::min(kNodeCut, kMaxNodeCutShare * whole);
        const std::optional<float> goal = goalOn(leg, field.goal);
        const bool arrives = goal && *goal >= start;
        const float end = arrives ? *goal : whole - cut;
        if (count > 1) {
            start = std::min(cut, end); // the goal can lie right behind the node
        }
        // A car that starts just before a node is already past `end`.
        if (start <= end) {
            addStretch(line, leg, start, end);
        }
        if (arrives || count == kMaxWayStreets || lineLength(line) >= length) {
            break;
        }
        const std::optional<Leg> next = nextLeg(leg, field);
        if (!next) {
            break;
        }
        leg = *next;
        start = 0.0F;
    }
    return rounded(rounded(firstPart(line, length)));
}

bool StreetNet::knows(const StreetSpot& spot) const {
    return spot.edge < streets_.size() && !streets_[spot.edge].points.empty() &&
           std::isfinite(spot.station) && isFinite(spot.point);
}

std::size_t StreetNet::endOf(Leg leg) const {
    return leg.wrongWay ? streets_[leg.edge].from : streets_[leg.edge].to;
}

StreetNet::Leg StreetNet::opposite(Leg leg) const {
    if (const std::optional<std::size_t> twin = streets_[leg.edge].twin) {
        return {.edge = *twin};
    }
    return {.edge = leg.edge, .wrongWay = !leg.wrongWay};
}

float StreetNet::mirrored(Leg leg, float driven) const {
    // In a bend, the outer lane is longer than the inner one. So this takes
    // the same share of the length, not the same number of meters.
    const float whole = streets_[leg.edge].length();
    return (1.0F - (driven / whole)) * streets_[opposite(leg).edge].length();
}

std::optional<float> StreetNet::goalOn(Leg leg, const StreetSpot& goal) const {
    const Leg along{.edge = goal.edge};
    const float station = std::clamp(goal.station, 0.0F, streets_[goal.edge].length());
    if (leg.edge == goal.edge && !leg.wrongWay) {
        return station;
    }
    const Leg back = opposite(along);
    if (leg.edge == back.edge && leg.wrongWay == back.wrongWay) {
        return mirrored(along, station);
    }
    return std::nullopt;
}

float StreetNet::costFrom(Leg leg, float driven, const StreetField& field) const {
    const float rate = leg.wrongWay ? kWrongWayCost : 1.0F;
    const std::optional<float> goal = goalOn(leg, field.goal);
    if (goal && *goal >= driven) {
        return (*goal - driven) * rate;
    }
    return ((streets_[leg.edge].length() - driven) * rate) + field.toGoal[endOf(leg)];
}

std::optional<StreetNet::Leg> StreetNet::nextLeg(Leg before, const StreetField& field) const {
    const Leg back = opposite(before);
    std::optional<Leg> best;
    float bestCost = kInfinity;
    for (const Leg leg : leaving_[endOf(before)]) {
        const bool turnsBack = leg.edge == back.edge && leg.wrongWay == back.wrongWay;
        const float cost = costFrom(leg, 0.0F, field) + (turnsBack ? kTurnAtNodeCost : 0.0F);
        if (cost < bestCost) {
            bestCost = cost;
            best = leg;
        }
    }
    return best;
}

void StreetNet::addStretch(std::vector<Vec2>& line, Leg leg, float start, float end) const {
    const Street& street = streets_[leg.edge];
    const float whole = street.length();
    const std::size_t count = street.points.size();
    addPoint(line, pointAt(street.points, street.stations, leg.wrongWay ? whole - start : start));
    for (std::size_t k = 0; k < count; ++k) {
        const std::size_t i = leg.wrongWay ? count - 1 - k : k;
        const float driven = leg.wrongWay ? whole - street.stations[i] : street.stations[i];
        if (driven > start && driven < end) {
            addPoint(line, street.points[i]);
        }
    }
    addPoint(line, pointAt(street.points, street.stations, leg.wrongWay ? whole - end : end));
}

} // namespace haganav::core
