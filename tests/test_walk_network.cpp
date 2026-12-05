#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/street_details.hpp"
#include "core/people/walk_network.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// A residential road: 6.5 m wide, with a 2.4 m sidewalk on each side. The
// middle of the paving is 6.5 / 2 + 2.4 / 2 = 4.45 m from the center line.
constexpr float kWidth = 6.5F;
constexpr float kOffset = 4.45F;
constexpr float kTolerance = 0.01F; // 1 cm

Road makeRoad(std::vector<Vec2> points, std::string kind = "residential", float width = kWidth) {
    Road road;
    road.kind = std::move(kind);
    road.drivable = true;
    road.width = width;
    road.points = std::move(points);
    return road;
}

// A two-way link: one edge each way, along road `road`.
void addTwoWay(CityMap& map, std::size_t a, std::size_t b, std::size_t road) {
    const Vec2 pa = map.graph.nodes[a];
    const Vec2 pb = map.graph.nodes[b];
    const float length = std::hypot(pb.x - pa.x, pb.y - pa.y);
    map.graph.edges.push_back({a, b, length, road});
    map.graph.edges.push_back({b, a, length, road});
}

// A city with nothing solid in it, far beyond the test roads.
CollisionMap openGround() {
    return CollisionMap({-500.0F, -500.0F}, {500.0F, 500.0F});
}

bool near(Vec2 a, Vec2 b, float tolerance = kTolerance) {
    return std::hypot(a.x - b.x, a.y - b.y) <= tolerance;
}

// The node at `p`, if there is one within 1 cm.
std::optional<std::size_t> nodeAt(const WalkNetwork& network, Vec2 p) {
    const auto nodes = network.nodes();
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        if (near(nodes[i], p)) {
            return i;
        }
    }
    return std::nullopt;
}

std::size_t countLinks(const WalkNetwork& network, WalkLinkKind kind) {
    return static_cast<std::size_t>(std::ranges::count_if(
        network.links(), [&](const WalkLink& link) { return link.kind == kind; }));
}

float totalLength(const WalkNetwork& network) {
    float total = 0.0F;
    for (const WalkLink& link : network.links()) {
        total += link.length;
    }
    return total;
}

// The length of all the links of one kind.
float lengthOfKind(const WalkNetwork& network, WalkLinkKind kind) {
    float total = 0.0F;
    for (const WalkLink& link : network.links()) {
        if (link.kind == kind) {
            total += link.length;
        }
    }
    return total;
}

float totalLength(const std::vector<const WalkLink*>& links) {
    float total = 0.0F;
    for (const WalkLink* link : links) {
        total += link->length;
    }
    return total;
}

// The shortest distance from p to any segment of a link.
float distanceToLink(const WalkLink& link, Vec2 p) {
    float shortest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < link.points.size(); ++i) {
        const Vec2 a = link.points[i];
        const Vec2 b = link.points[i + 1];
        const float abx = b.x - a.x;
        const float aby = b.y - a.y;
        const float lengthSquared = (abx * abx) + (aby * aby);
        const float t =
            lengthSquared > 0.0F
                ? std::clamp((((p.x - a.x) * abx) + ((p.y - a.y) * aby)) / lengthSquared, 0.0F,
                             1.0F)
                : 0.0F;
        shortest = std::min(shortest, std::hypot(a.x + (abx * t) - p.x, a.y + (aby * t) - p.y));
    }
    return shortest;
}

// A point `distance` meters from the origin, at `degrees` counter-clockwise from east.
Vec2 polar(float degrees, float distance) {
    const float radians = degrees * std::numbers::pi_v<float> / 180.0F;
    return {distance * std::cos(radians), distance * std::sin(radians)};
}

// Checks that no link comes closer to `node` than half the road's width:
// nothing runs over the road at the junction.
void checkOffTheRoadAt(const WalkNetwork& network, Vec2 node) {
    for (const WalkLink& link : network.links()) {
        CAPTURE(link.points.front().x);
        CAPTURE(link.points.front().y);
        CAPTURE(link.points.back().x);
        CAPTURE(link.points.back().y);
        CHECK(distanceToLink(link, node) >= (kWidth / 2.0F) - 0.001F);
    }
}

// Checks what every network must hold: each link has at least 2 points, it
// starts at its `from` node and ends at its `to` node, and its length is the
// length of its points.
void checkWellFormed(const WalkNetwork& network) {
    const auto nodes = network.nodes();
    for (const WalkLink& link : network.links()) {
        REQUIRE(link.points.size() >= 2);
        REQUIRE(link.from < nodes.size());
        REQUIRE(link.to < nodes.size());
        CHECK(near(link.points.front(), nodes[link.from], 0.001F));
        CHECK(near(link.points.back(), nodes[link.to], 0.001F));
        float length = 0.0F;
        for (std::size_t i = 1; i < link.points.size(); ++i) {
            length += std::hypot(link.points[i].x - link.points[i - 1].x,
                                 link.points[i].y - link.points[i - 1].y);
        }
        CHECK(link.length == doctest::Approx(length));
    }
}

// A plus junction at (0, 0): one road runs west-east through it (road 0),
// another south-north (road 1). Each arm is 50 m long.
// Nodes: 0 the junction, 1 east, 2 north, 3 west, 4 south.
CityMap plusJunction() {
    CityMap map;
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}, {50.0F, 0.0F}}));
    map.roads.push_back(makeRoad({{0.0F, -50.0F}, {0.0F, 0.0F}, {0.0F, 50.0F}}));
    map.graph.nodes = {{0.0F, 0.0F}, {50.0F, 0.0F}, {0.0F, 50.0F}, {-50.0F, 0.0F}, {0.0F, -50.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 0, 3, 0);
    addTwoWay(map, 0, 2, 1);
    addTwoWay(map, 0, 4, 1);
    return map;
}

// A T junction at (0, 0): a main road runs west-east through it (road 0),
// and a side street leaves it to the south (road 1).
// Nodes: 0 the junction, 1 east, 2 west, 3 south.
CityMap tJunction() {
    CityMap map;
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}, {50.0F, 0.0F}}));
    map.roads.push_back(makeRoad({{0.0F, 0.0F}, {0.0F, -50.0F}}));
    map.graph.nodes = {{0.0F, 0.0F}, {50.0F, 0.0F}, {-50.0F, 0.0F}, {0.0F, -50.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 0, 2, 0);
    addTwoWay(map, 0, 3, 1);
    return map;
}

// A straight road from (-50, 0) to (50, 0), split into two ways at (0, 0).
// Nodes: 0 west end, 1 the split, 2 east end.
CityMap splitRoad() {
    CityMap map;
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}}));
    map.roads.push_back(makeRoad({{0.0F, 0.0F}, {50.0F, 0.0F}}));
    map.graph.nodes = {{-50.0F, 0.0F}, {0.0F, 0.0F}, {50.0F, 0.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 1);
    return map;
}

// One straight road from (-50, 0) to (50, 0), with a graph node at each end.
CityMap straightRoad() {
    CityMap map;
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {50.0F, 0.0F}}));
    map.graph.nodes = {{-50.0F, 0.0F}, {50.0F, 0.0F}};
    addTwoWay(map, 0, 1, 0);
    return map;
}

// A box-shaped building footprint, counter-clockwise.
std::vector<Vec2> boxRing(Vec2 min, Vec2 max) {
    return {min, {max.x, min.y}, max, {min.x, max.y}};
}

// How many separate groups the network's nodes form. Two nodes are in the
// same group when links join them. Crossing links count only if
// `withCrossings` is true.
std::size_t countGroups(const WalkNetwork& network, bool withCrossings) {
    std::vector<bool> reached(network.nodes().size(), false);
    std::size_t groups = 0;
    for (std::size_t start = 0; start < reached.size(); ++start) {
        if (reached[start]) {
            continue;
        }
        // A new group: a breadth-first search finds all of it. The queue
        // holds the nodes found so far, and `next` walks through it.
        ++groups;
        reached[start] = true;
        std::vector<std::size_t> queue{start};
        for (std::size_t next = 0; next < queue.size(); ++next) {
            for (const std::size_t l : network.linksAt(queue[next])) {
                const WalkLink& link = network.links()[l];
                if (link.kind == WalkLinkKind::Crossing && !withCrossings) {
                    continue;
                }
                for (const std::size_t node : {link.from, link.to}) {
                    if (!reached[node]) {
                        reached[node] = true;
                        queue.push_back(node);
                    }
                }
            }
        }
    }
    return groups;
}

// The zebra crossings that the road paint shows on a map.
std::vector<ZebraCrossing> zebrasOf(const CityMap& map) {
    return layoutCrossings(map, findJunctions(map.graph, map.roads));
}

// The links whose points all lie on the line y = `y`.
std::vector<const WalkLink*> linksAlong(const WalkNetwork& network, float y) {
    std::vector<const WalkLink*> found;
    for (const WalkLink& link : network.links()) {
        if (std::ranges::all_of(link.points,
                                [&](Vec2 p) { return std::abs(p.y - y) <= kTolerance; })) {
            found.push_back(&link);
        }
    }
    return found;
}

} // namespace

TEST_CASE("a plus junction gives 4 corners where the side lines meet") {
    const WalkNetwork network = buildWalkNetwork(plusJunction(), openGround());
    checkWellFormed(network);

    // Each arm has a line on each side: 8 lines. The 4 arms end at dead ends,
    // which stay open. So there are no Corner links. The zebra crossing on
    // each arm splits both of its lines: 16 Sidewalk links and 4 crossings.
    CHECK(countLinks(network, WalkLinkKind::Sidewalk) == 16);
    CHECK(countLinks(network, WalkLinkKind::Corner) == 0);
    CHECK(countLinks(network, WalkLinkKind::Crossing) == 4);
    // 4 corners, 8 dead ends and 8 crossing ends.
    CHECK(network.nodes().size() == 20);

    for (const Vec2 corner : {Vec2{kOffset, kOffset}, Vec2{-kOffset, kOffset},
                              Vec2{-kOffset, -kOffset}, Vec2{kOffset, -kOffset}}) {
        CAPTURE(corner.x);
        CAPTURE(corner.y);
        const std::optional<std::size_t> node = nodeAt(network, corner);
        REQUIRE(node);
        // Two side lines meet at the corner: one of each road.
        const auto links = network.linksAt(*node);
        REQUIRE(links.size() == 2);
        CHECK(network.links()[links[0]].road != network.links()[links[1]].road);
    }
    // Each line runs from its corner to the end of its arm: 50 - 4.45 m.
    CHECK(lengthOfKind(network, WalkLinkKind::Sidewalk) ==
          doctest::Approx(8.0F * (50.0F - kOffset)));
}

TEST_CASE("a T junction cuts the main sidewalk across the side street only") {
    const WalkNetwork network = buildWalkNetwork(tJunction(), openGround());
    checkWellFormed(network);

    // The side street's side (south): the main road's line is cut at both
    // corners. Each corner joins it to a line of the side street.
    for (const float x : {-kOffset, kOffset}) {
        CAPTURE(x);
        const std::optional<std::size_t> node = nodeAt(network, {x, -kOffset});
        REQUIRE(node);
        const auto links = network.linksAt(*node);
        REQUIRE(links.size() == 2);
        CHECK(network.links()[links[0]].road != network.links()[links[1]].road);
    }
    // Nothing runs across the side street's mouth.
    for (const WalkLink& link : network.links()) {
        for (const Vec2 p : link.points) {
            CHECK_FALSE((std::abs(p.y + kOffset) <= kTolerance && std::abs(p.x) < kOffset - 0.1F));
        }
    }
    // The main road's crossings split each line once more.
    const std::vector<const WalkLink*> south = linksAlong(network, -kOffset);
    CHECK(south.size() == 4);
    CHECK(totalLength(south) == doctest::Approx(2.0F * (50.0F - kOffset)));

    // The far side (north) runs straight through: two lines meet end to end
    // above the junction, and nothing else meets there.
    const std::optional<std::size_t> middle = nodeAt(network, {0.0F, kOffset});
    REQUIRE(middle);
    CHECK(network.linksAt(*middle).size() == 2);
    const std::vector<const WalkLink*> north = linksAlong(network, kOffset);
    CHECK(north.size() == 4);
    CHECK(totalLength(north) == doctest::Approx(100.0F));

    // Two lines on each side of the main road, and two along the side
    // street: 6 lines. Each of the 3 crossings splits 2 of them.
    CHECK(countLinks(network, WalkLinkKind::Corner) == 0);
    CHECK(countLinks(network, WalkLinkKind::Crossing) == 3);
    CHECK(countLinks(network, WalkLinkKind::Sidewalk) == 6 + 6);
}

TEST_CASE("a plus junction gets a straight crossing over each arm, through its zebra") {
    const CityMap map = plusJunction();
    const std::vector<ZebraCrossing> zebras = zebrasOf(map);
    REQUIRE(zebras.size() == 4);
    const WalkNetwork network = buildWalkNetwork(map, openGround());
    checkWellFormed(network);
    REQUIRE(countLinks(network, WalkLinkKind::Crossing) == 4);

    for (const ZebraCrossing& zebra : zebras) {
        CAPTURE(zebra.center.x);
        CAPTURE(zebra.center.y);
        // The zebras start 3.25 + 2.4 + 0.8 = 6.45 m from the junction's
        // center, and they are 3 m long. So each center is 7.95 m out.
        CHECK(std::hypot(zebra.center.x, zebra.center.y) == doctest::Approx(7.95F));
        // The crossing link that passes within 5 cm of this zebra's center.
        const auto link = std::ranges::find_if(network.links(), [&](const WalkLink& l) {
            return l.kind == WalkLinkKind::Crossing && distanceToLink(l, zebra.center) <= 0.05F;
        });
        REQUIRE(link != network.links().end());
        CHECK(link->road == zebra.road);
        // Straight across: two points, both on the line through the center
        // along `across`, each in the middle of the paving on its side.
        REQUIRE(link->points.size() == 2);
        CHECK(link->length == doctest::Approx(2.0F * kOffset));
        for (const Vec2 end : link->points) {
            const Vec2 offset{end.x - zebra.center.x, end.y - zebra.center.y};
            const float sideways = (offset.x * zebra.across.y) - (offset.y * zebra.across.x);
            CHECK(std::abs(sideways) <= 0.05F);
            CHECK(std::hypot(offset.x, offset.y) == doctest::Approx(kOffset));
        }
        // Each end splits a sidewalk line, so 3 links meet there.
        CHECK(network.linksAt(link->from).size() == 3);
        CHECK(network.linksAt(link->to).size() == 3);
    }
}

TEST_CASE("in a plus junction, every node can reach every other one") {
    const WalkNetwork network = buildWalkNetwork(plusJunction(), openGround());
    // The 4 corners of the junction are 4 groups of sidewalk lines. The
    // crossings join them into one.
    CHECK(countGroups(network, false) == 4);
    CHECK(countGroups(network, true) == 1);
}

TEST_CASE("an arm with no sidewalk gets no crossing") {
    // The south-north road is a shared street: pavers from edge to edge, and
    // no sidewalks. Only the west-east road gets crossings.
    CityMap map = plusJunction();
    map.roads[1].kind = "living_street";
    CHECK(zebrasOf(map).size() == 2);
    const WalkNetwork network = buildWalkNetwork(map, openGround());
    checkWellFormed(network);
    REQUIRE(countLinks(network, WalkLinkKind::Crossing) == 2);
    for (const WalkLink& link : network.links()) {
        if (link.kind == WalkLinkKind::Crossing) {
            CHECK(link.road == 0);
            // Straight north-south, 7.95 m east or west of the junction.
            CHECK(std::abs(link.points.front().x) == doctest::Approx(7.95F));
            CHECK(link.points.back().x == doctest::Approx(link.points.front().x));
        }
    }
}

TEST_CASE("a crossing that touches a solid is dropped whole") {
    // A lamp pole stands at the north end of the east arm's crossing.
    CollisionMap solids = openGround();
    solids.addCircle({7.95F, kOffset}, 0.1F);
    const WalkNetwork network = buildWalkNetwork(plusJunction(), solids);
    checkWellFormed(network);
    // The other 3 crossings stay. No piece of the fourth one is left.
    REQUIRE(countLinks(network, WalkLinkKind::Crossing) == 3);
    for (const WalkLink& link : network.links()) {
        if (link.kind == WalkLinkKind::Crossing) {
            CHECK(link.length == doctest::Approx(2.0F * kOffset));
            CHECK(distanceToLink(link, {7.95F, 0.0F}) > 1.0F);
        }
    }
}

TEST_CASE("a straight road split in two gives two unbroken lines") {
    const WalkNetwork network = buildWalkNetwork(splitRoad(), openGround());
    checkWellFormed(network);
    CHECK(countLinks(network, WalkLinkKind::Corner) == 0);
    CHECK(network.links().size() == 4);
    CHECK(network.nodes().size() == 6);
    for (const float y : {kOffset, -kOffset}) {
        CAPTURE(y);
        // The two pieces join end to end at a shared node over the split.
        const std::optional<std::size_t> joint = nodeAt(network, {0.0F, y});
        REQUIRE(joint);
        CHECK(network.linksAt(*joint).size() == 2);
        const std::vector<const WalkLink*> side = linksAlong(network, y);
        REQUIRE(side.size() == 2);
        CHECK(side[0]->length + side[1]->length == doctest::Approx(100.0F));
    }
}

TEST_CASE("a bend gets a crossing on the inside and a Corner link on the outside") {
    // One road turns left at (0, 0): it comes from the west and goes north.
    // A graph node splits it at the bend.
    CityMap map;
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 50.0F}}));
    map.graph.nodes = {{-50.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 50.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 0);
    const WalkNetwork network = buildWalkNetwork(map, openGround());
    checkWellFormed(network);

    // Inside the bend, the lines cross at the corner of the paving.
    const std::optional<std::size_t> inner = nodeAt(network, {-kOffset, kOffset});
    REQUIRE(inner);
    CHECK(network.linksAt(*inner).size() == 2);

    // Outside the bend, a Corner link goes round through the sidewalk's
    // mitered corner, from the west arm's line to the north arm's line.
    REQUIRE(countLinks(network, WalkLinkKind::Corner) == 1);
    const auto corner = std::ranges::find_if(
        network.links(), [](const WalkLink& link) { return link.kind == WalkLinkKind::Corner; });
    REQUIRE(corner->points.size() == 3);
    CHECK(near(corner->points[1], {kOffset, -kOffset}));
    const bool forward = near(corner->points.front(), {0.0F, -kOffset}) &&
                         near(corner->points.back(), {kOffset, 0.0F});
    const bool backward = near(corner->points.front(), {kOffset, 0.0F}) &&
                          near(corner->points.back(), {0.0F, -kOffset});
    CHECK((forward || backward));
    CHECK(corner->length == doctest::Approx(2.0F * kOffset));
    CHECK(network.linksAt(corner->from).size() == 2);
    CHECK(network.linksAt(corner->to).size() == 2);
}

TEST_CASE("a narrow road that goes on as a wide one keeps both sidewalks joined") {
    // A residential road comes from the west to (0, 0). There it goes on east
    // as a 10 m tertiary road with 3.2 m sidewalks. Its lines are
    // 10 / 2 + 3.2 / 2 = 6.6 m from the center line, so the lines do not meet
    // end to end. The narrow road's line ends 4.45 m from the node, inside
    // half the wide road's width (5 m). A short Corner link still joins each
    // side: it keeps half the narrow road's width off both center lines.
    constexpr float kWideOffset = 6.6F;
    CityMap map;
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}}));
    map.roads.push_back(makeRoad({{0.0F, 0.0F}, {50.0F, 0.0F}}, "tertiary", 10.0F));
    map.graph.nodes = {{-50.0F, 0.0F}, {0.0F, 0.0F}, {50.0F, 0.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 1);
    const WalkNetwork network = buildWalkNetwork(map, openGround());
    checkWellFormed(network);
    REQUIRE(countLinks(network, WalkLinkKind::Corner) == 2);
    for (const float side : {1.0F, -1.0F}) {
        CAPTURE(side);
        const std::optional<std::size_t> narrow = nodeAt(network, {0.0F, side * kOffset});
        const std::optional<std::size_t> wide = nodeAt(network, {0.0F, side * kWideOffset});
        REQUIRE(narrow);
        REQUIRE(wide);
        // Each end has its sidewalk line and the Corner link between them.
        CHECK(network.linksAt(*narrow).size() == 2);
        CHECK(network.linksAt(*wide).size() == 2);
    }
    for (const WalkLink& link : network.links()) {
        if (link.kind == WalkLinkKind::Corner) {
            CHECK(link.length == doctest::Approx(kWideOffset - kOffset));
        }
    }
}

TEST_CASE("a sharp fork cuts the inner lines where they really cross") {
    // A road comes from the west. At (0, 0) it forks into two arms 20 degrees
    // apart: one at +10 degrees, one at -10 degrees. The facing lines inside
    // the fork cross on the x axis, at 4.45 / sin(10 degrees) = 25.6 m. That
    // is farther out than kCornerReach.
    CityMap map;
    const Vec2 northEast = polar(10.0F, 50.0F);
    const Vec2 southEast = polar(-10.0F, 50.0F);
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}}));
    map.roads.push_back(makeRoad({{0.0F, 0.0F}, northEast}));
    map.roads.push_back(makeRoad({{0.0F, 0.0F}, southEast}));
    map.graph.nodes = {{0.0F, 0.0F}, {-50.0F, 0.0F}, northEast, southEast};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 0, 2, 1);
    addTwoWay(map, 0, 3, 2);
    const WalkNetwork network = buildWalkNetwork(map, openGround());
    checkWellFormed(network);

    // No straight link cuts across the fork, and nothing runs over the road there.
    CHECK(countLinks(network, WalkLinkKind::Corner) == 0);
    checkOffTheRoadAt(network, {0.0F, 0.0F});
    const float crossing = kOffset / std::sin(10.0F * std::numbers::pi_v<float> / 180.0F);
    CHECK(crossing > kCornerReach);
    const std::optional<std::size_t> tip = nodeAt(network, {crossing, 0.0F});
    REQUIRE(tip);
    CHECK(network.linksAt(*tip).size() == 2);
}

TEST_CASE("a hairpin sharper than 120 degrees keeps its lines off the road") {
    // One road comes from the west to (0, 0) and turns back at 150 degrees, so
    // its two arms are only 30 degrees apart. A graph node splits it there.
    CityMap map;
    const Vec2 back = polar(150.0F, 50.0F);
    map.roads.push_back(makeRoad({{-50.0F, 0.0F}, {0.0F, 0.0F}, back}));
    map.graph.nodes = {{-50.0F, 0.0F}, {0.0F, 0.0F}, back};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 0);
    const WalkNetwork network = buildWalkNetwork(map, openGround());
    checkWellFormed(network);
    checkOffTheRoadAt(network, {0.0F, 0.0F});

    // Inside the hairpin, the lines cross 4.45 / sin(15 degrees) = 17.2 m
    // out, in the middle of the 30-degree wedge.
    const float inside = kOffset / std::sin(15.0F * std::numbers::pi_v<float> / 180.0F);
    const std::optional<std::size_t> tip = nodeAt(network, polar(165.0F, inside));
    REQUIRE(tip);
    CHECK(network.linksAt(*tip).size() == 2);

    // Outside, the mitered corner would be 17.2 m out too. The sidewalk ribbon
    // cuts it short at 2 x 4.45 m, in the middle direction (-15 degrees). The
    // Corner link goes through that point.
    REQUIRE(countLinks(network, WalkLinkKind::Corner) == 1);
    const auto corner = std::ranges::find_if(
        network.links(), [](const WalkLink& link) { return link.kind == WalkLinkKind::Corner; });
    REQUIRE(corner->points.size() == 3);
    CHECK(near(corner->points[1], polar(-15.0F, 2.0F * kOffset)));
    CHECK(network.linksAt(corner->from).size() == 2);
    CHECK(network.linksAt(corner->to).size() == 2);
}

TEST_CASE("a building across a sidewalk line cuts it") {
    // The building stands across the north line, from x = -5 to 5.
    CollisionMap solids = openGround();
    const std::vector<Vec2> building = boxRing({-5.0F, 3.0F}, {5.0F, 12.0F});
    solids.addPolygon(building);
    const WalkNetwork network = buildWalkNetwork(straightRoad(), solids);
    checkWellFormed(network);

    // The north line is now two pieces, one on each side of the building.
    const std::vector<const WalkLink*> north = linksAlong(network, kOffset);
    REQUIRE(north.size() == 2);
    for (const WalkLink* link : north) {
        CHECK(link->from != link->to);
        for (const Vec2 p : link->points) {
            CHECK(std::abs(p.x) > 5.0F + kWalkClearance);
        }
    }
    CHECK(network.linksAt(north[0]->from).size() + network.linksAt(north[0]->to).size() == 2);
    // The south line is whole.
    const std::vector<const WalkLink*> south = linksAlong(network, -kOffset);
    REQUIRE(south.size() == 1);
    CHECK(south[0]->length == doctest::Approx(100.0F));

    // No link point touches the building with a person's circle. Neither does
    // any point between them, tested every 10 cm or closer.
    for (const WalkLink& link : network.links()) {
        for (std::size_t i = 0; i + 1 < link.points.size(); ++i) {
            const Vec2 a = link.points[i];
            const Vec2 b = link.points[i + 1];
            const int steps = static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / 0.1F));
            for (int k = 0; k <= steps; ++k) {
                const float t = static_cast<float>(k) / static_cast<float>(steps);
                const Vec2 p{a.x + ((b.x - a.x) * t), a.y + ((b.y - a.y) * t)};
                CAPTURE(p.x);
                CAPTURE(p.y);
                REQUIRE_FALSE(solids.overlaps(p, kWalkClearance));
            }
        }
    }
}

TEST_CASE("a cut drops pieces shorter than 3 m") {
    // The building leaves 2 m of the north line clear at the west end, and
    // 9 m at the east end. The 2 m stub is dropped.
    CollisionMap solids = openGround();
    const std::vector<Vec2> building = boxRing({-47.5F, 3.0F}, {40.0F, 12.0F});
    solids.addPolygon(building);
    const WalkNetwork network = buildWalkNetwork(straightRoad(), solids);
    checkWellFormed(network);
    const std::vector<const WalkLink*> north = linksAlong(network, kOffset);
    REQUIRE(north.size() == 1);
    CHECK(north[0]->length == doctest::Approx(9.0F));
    for (const Vec2 p : north[0]->points) {
        CHECK(p.x >= 40.0F + kWalkClearance);
    }
}

TEST_CASE("roads with no sidewalks or no graph edges get no lines") {
    SUBCASE("a service road") {
        CityMap map = straightRoad();
        map.roads[0].kind = "service";
        CHECK(buildWalkNetwork(map, openGround()).links().empty());
    }
    SUBCASE("a road that is not in the graph") {
        CityMap map = straightRoad();
        map.graph.edges.clear();
        CHECK(buildWalkNetwork(map, openGround()).links().empty());
    }
    SUBCASE("a one-way road still gets both sides") {
        CityMap map = straightRoad();
        map.graph.edges.pop_back();
        CHECK(buildWalkNetwork(map, openGround()).links().size() == 2);
    }
}

TEST_CASE("nearest finds the closest point of the network") {
    const WalkNetwork network = buildWalkNetwork(straightRoad(), openGround());
    REQUIRE(network.links().size() == 2);

    const std::optional<NetworkPoint> found = network.nearest({10.0F, 7.0F}, 20.0F);
    REQUIRE(found);
    const WalkLink& link = network.links()[found->link];
    CHECK(std::abs(link.points.front().y - kOffset) <= kTolerance); // the north line
    CHECK(near(found->point, {10.0F, kOffset}));
    CHECK(found->distance == doctest::Approx(7.0F - kOffset));
    // The station counts from the link's first point, whichever end that is.
    CHECK(found->station == doctest::Approx(std::abs(10.0F - link.points.front().x)));

    // Halfway between the two lines, the lower link index wins.
    const std::optional<NetworkPoint> middle = network.nearest({0.0F, 0.0F}, 20.0F);
    REQUIRE(middle);
    CHECK(middle->link == 0);
    CHECK(middle->distance == doctest::Approx(kOffset));

    // Past the end of a line, the line's end is the closest point.
    const std::optional<NetworkPoint> pastEnd = network.nearest({60.0F, kOffset}, 20.0F);
    REQUIRE(pastEnd);
    CHECK(near(pastEnd->point, {50.0F, kOffset}));
    CHECK(pastEnd->distance == doctest::Approx(10.0F));

    CHECK_FALSE(network.nearest({0.0F, 300.0F}, 50.0F));
    CHECK_FALSE(network.nearest({60.0F, kOffset}, 9.0F));
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(network.nearest({nan, 0.0F}, 50.0F));
    CHECK_FALSE(network.nearest({0.0F, 0.0F}, nan));
    CHECK_FALSE(network.nearest({0.0F, 0.0F}, -1.0F));
    // No limit: the whole network is searched.
    CHECK(network.nearest({0.0F, 300.0F}, std::numeric_limits<float>::infinity()));
}

TEST_CASE("an empty network has no links and finds nothing") {
    const WalkNetwork network;
    CHECK(network.nodes().empty());
    CHECK(network.links().empty());
    CHECK(network.linksAt(0).empty());
    CHECK_FALSE(network.nearest({0.0F, 0.0F}, 1000.0F));
}

TEST_CASE("the same map always gives the same network") {
    CityMap map = plusJunction();
    CollisionMap solids = openGround();
    const std::vector<Vec2> building = boxRing({10.0F, 3.0F}, {20.0F, 12.0F});
    solids.addPolygon(building);
    const WalkNetwork first = buildWalkNetwork(map, solids);
    const WalkNetwork second = buildWalkNetwork(map, solids);
    REQUIRE(first.nodes().size() == second.nodes().size());
    REQUIRE(first.links().size() == second.links().size());
    for (std::size_t i = 0; i < first.nodes().size(); ++i) {
        CHECK(first.nodes()[i].x == second.nodes()[i].x);
        CHECK(first.nodes()[i].y == second.nodes()[i].y);
    }
    for (std::size_t i = 0; i < first.links().size(); ++i) {
        const WalkLink& a = first.links()[i];
        const WalkLink& b = second.links()[i];
        CHECK(a.from == b.from);
        CHECK(a.to == b.to);
        CHECK(a.kind == b.kind);
        CHECK(a.road == b.road);
        CHECK(a.length == b.length);
        REQUIRE(a.points.size() == b.points.size());
        for (std::size_t k = 0; k < a.points.size(); ++k) {
            CHECK(a.points[k].x == b.points[k].x);
            CHECK(a.points[k].y == b.points[k].y);
        }
    }
}

// A timing check for the real city. It is skipped by default, because it
// reads a big file and its time depends on the machine. Run it with:
//   haganav_tests --no-skip --test-case="*walk network*whole city*"
TEST_CASE("time the walk network for the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const auto start = std::chrono::steady_clock::now();
    const WalkNetwork network = buildWalkNetwork(map, solids);
    const auto built = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(built - start).count();
    // Open ends: nodes with only one link, where a person must turn back.
    std::size_t openEnds = 0;
    for (std::size_t node = 0; node < network.nodes().size(); ++node) {
        openEnds += network.linksAt(node).size() == 1 ? 1 : 0;
    }
    // A crossing is skipped when an end is too far from a sidewalk line.
    // With no solids, every crossing that is not skipped is kept. So the
    // open-ground network tells the skipped ones from the ones dropped at a
    // solid.
    const std::size_t zebras = zebrasOf(map).size();
    const std::size_t crossings = countLinks(network, WalkLinkKind::Crossing);
    const CollisionMap open(solids.boundsMin(), solids.boundsMax());
    const std::size_t openCrossings =
        countLinks(buildWalkNetwork(map, open), WalkLinkKind::Crossing);
    MESSAGE(network.nodes().size()
            << " nodes, " << network.links().size() << " links ("
            << countLinks(network, WalkLinkKind::Corner) << " corners, " << crossings
            << " crossings), " << totalLength(network) / 1000.0F << " km, " << openEnds
            << " open ends, built in " << ms << " ms. Of " << zebras << " zebras, "
            << zebras - openCrossings << " were skipped (an end over " << kCrossingReach
            << " m from a sidewalk line) and " << openCrossings - crossings
            << " were dropped at a solid.");
    checkWellFormed(network);
    for (const WalkLink& link : network.links()) {
        for (const Vec2 p : link.points) {
            CHECK_FALSE(solids.overlaps(p, kWalkClearance));
        }
    }
}
