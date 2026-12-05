#pragma once

// The walk network: the lines that pedestrians walk along.
//
// Every street with sidewalks gets a line down the middle of the paving, on
// each side of the road. At each road graph node, the lines of neighboring
// streets are joined around the street corner. At each painted zebra
// crossing, a link joins the two sides of the street. Where a solid (a
// building, a wall, a tree trunk or a lamp pole) stands on a line, the line
// is cut.
//
// People walk the lines both ways.
//
// This is pure logic with no raylib.

#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// A pedestrian's radius plus 5 cm. A line is cut where a circle this big
// touches a solid.
inline constexpr float kWalkClearance = 0.35F;
// The solid check tests a link at points this far apart, in meters.
inline constexpr float kWalkSampleStep = 1.0F;
// A piece of a cut link shorter than this is dropped, in meters. It would be
// a tiny stub that leads nowhere.
inline constexpr float kMinWalkPiece = 3.0F;
// Two side lines are cut where they cross, if they cross this close to the
// road graph node, in meters. At a sharp fork they cross farther out, and
// they are cut there too (see buildWalkNetwork).
inline constexpr float kCornerReach = 15.0F;
// The cells of the grid that nearest() searches, in meters.
inline constexpr float kWalkGridCell = 16.0F;
// Each end of a zebra crossing joins the nearest sidewalk line of its road,
// if that line is this close, in meters. Otherwise the crossing is skipped.
inline constexpr float kCrossingReach = 1.5F;

// What a link of the walk network is.
enum class WalkLinkKind : std::uint8_t {
    Sidewalk, // along a sidewalk, in the middle of the paving
    Corner,   // a short join between two sidewalk lines at a road graph node
    Crossing, // straight across a road, at a painted zebra crossing
};

// One link: a line people walk along, between two nodes of the network.
struct WalkLink {
    std::size_t from = 0; // index into the network's nodes
    std::size_t to = 0;
    WalkLinkKind kind = WalkLinkKind::Sidewalk;
    std::vector<Vec2> points; // from `from` to `to`. People walk a link both ways.
    float length = 0.0F;      // meters
    // The road it runs along (or crosses). A Corner link gets the road of
    // arm A, the first of its two arms (see buildWalkNetwork).
    std::size_t road = 0;
};

// A point on the network, as nearest() finds it.
struct NetworkPoint {
    std::size_t link = 0;
    float station = 0.0F; // meters along the link, from its first point
    Vec2 point;
    float distance = 0.0F; // from the asked position
};

// The nodes and links that people walk on, with a grid to find the nearest
// link quickly.
class WalkNetwork {
public:
    // An empty network.
    WalkNetwork() = default;

    // A network of these nodes and links. Each link's `from` and `to` should
    // be node indices. A link with an index out of range is kept, but
    // linksAt() does not list it at that end.
    WalkNetwork(std::vector<Vec2> nodes, std::vector<WalkLink> links);

    [[nodiscard]] std::span<const Vec2> nodes() const { return nodes_; }
    [[nodiscard]] std::span<const WalkLink> links() const { return links_; }

    // The indices of the links that start or end at `node`, in link order.
    // A node out of range has none.
    [[nodiscard]] std::span<const std::size_t> linksAt(std::size_t node) const;

    // The point of the network closest to `position`. There is none (nullopt)
    // when no link comes within `maxDistance`, when the network is empty, or
    // when `position` or `maxDistance` is not a number. If two links are
    // equally close, the lower link index wins, so the answer never depends
    // on the grid.
    [[nodiscard]] std::optional<NetworkPoint> nearest(Vec2 position, float maxDistance) const;

private:
    // One segment of a link, listed in each grid cell it touches.
    struct GridEntry {
        std::size_t link = 0;
        std::size_t segment = 0; // from points[segment] to points[segment + 1]
        float station = 0.0F;    // meters along the link to the segment's start
    };
    using GridCell = std::vector<GridEntry>;

    std::vector<Vec2> nodes_;
    std::vector<WalkLink> links_;
    std::vector<std::vector<std::size_t>> linksAt_;
    // An empty network still needs a grid. One cell at the origin will do.
    GridIndex<GridCell> grid_{GrowingBox{{0.0F, 0.0F}, {0.0F, 0.0F}}, kWalkGridCell};
};

// Builds the walk network of a city.
//
// Sidewalk lines: each pair of road graph nodes linked by a road with
// sidewalks (streetStyle(road).sidewalk > 0) gives one piece of road. The
// piece gets a line on each side, width / 2 + sidewalk / 2 from its center
// line: the middle of the paving. Roads that are not in the graph get none.
//
// Corners: at each graph node, the arms with sidewalks are sorted by angle.
// For each pair of neighbors in counter-clockwise order (arm A, then arm B),
// A's side line that faces B is joined to B's side line that faces A:
// - If they cross within kCornerReach of the node, both are cut there, and
//   the crossing becomes one shared node.
// - If their ends meet (a straight road split in two), the ends share a node.
// - Otherwise, a Corner link joins their ends, if it keeps off both roads:
//   no closer to either arm's center line than half the narrower road's
//   width. On the outer side of a bend, it goes round through the sidewalk's
//   mitered corner. Its road is arm A's road.
// - Otherwise, if the lines meet ahead of both ends (a sharp fork), both are
//   cut where they really cross, however far out. If they never cross, as
//   when a piece ends at a nearby node first, both ends stay open.
// - Otherwise both ends stay open.
// A dead end (one arm) stays open.
//
// Crossings: each zebra crossing that the road paint shows (layoutCrossings)
// gets a Crossing link. Its two ends are in the middle of the paving on each
// side: center +/- across * (halfLength + sidewalk / 2). Each end finds the
// nearest point on a Sidewalk line of the crossing's road, and the line is
// split there with a new node. (If that point is an end of the line, the
// line's own node is used.) A straight Crossing link joins the two nodes.
// When an end is more than kCrossingReach from such a line, the crossing is
// skipped.
//
// Solids: every link is tested every kWalkSampleStep meters. Where a circle
// of kWalkClearance touches a solid in `solids`, the link is cut. Pieces of a
// cut link shorter than kMinWalkPiece are dropped. A Crossing link is never
// cut: if it touches a solid, it is dropped whole, because half a crossing
// would end in the road.
//
// The same map always gives the same network.
[[nodiscard]] WalkNetwork buildWalkNetwork(const CityMap& map, const CollisionMap& solids);

} // namespace haganav::core
