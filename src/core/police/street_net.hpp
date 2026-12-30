#pragma once

// The street net: how a police car in a chase finds its way to a goal.
//
// The AI cars' routes (traffic/routes.hpp) are not enough for that. They
// leave out service roads, they never drive against a one-way street, and
// they never turn around. This net uses the same lane lines, but every
// drivable street is in it, both ways.
//
// The search runs backward, from the goal outward: fieldTo() works out how
// far every node is from the goal. One such field serves all the police cars
// at once. Each car then asks wayAlong() for the points of its own way.
//
// This is pure logic with no raylib and no Box2D. It uses no random numbers.

#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/traffic/routes.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// Driving against a one-way street costs this many times its length. So a
// police car does it only when the proper way is a lot longer.
inline constexpr float kWrongWayCost = 1.5F;

// closest() with a heading: a lane across the heading counts as this much
// farther off, in meters. A lane that points the opposite way counts as twice
// that, unless its street is one-way. Police cars drive a one-way street both
// ways. With the full cost there, a car on it could take a street that crosses
// it for its own. Test cars then drove around the same blocks for minutes.
inline constexpr float kHeadingCost = 3.0F;

// What a turn on the spot costs, in meters of driving: right at the start of
// a way, and at a node, back into the street the car came from.
inline constexpr float kTurnAtStartCost = 25.0F;
inline constexpr float kTurnAtNodeCost = 40.0F;

// A way leaves out the last meters of a street before a node, and the first
// meters after it, so the turn has room. A short street keeps its middle.
inline constexpr float kNodeCut = 5.0F;         // meters
inline constexpr float kMaxNodeCutShare = 0.4F; // of the street's length, at each end

// Each round of rounding cuts a corner off at most this far from its point,
// in meters. Without this limit, a corner between two long straight streets
// would be cut off a quarter of the way along them, far off the street.
inline constexpr float kMaxCornerCut = 4.0F;

// The most streets in one way.
inline constexpr int kMaxWayStreets = 12;

// A place on a street, seen from one of its lanes.
struct StreetSpot {
    std::size_t edge = 0; // index into RoadGraph::edges
    float station = 0.0F; // meters along the lane, from its first point
    Vec2 point;
    Vec2 direction;        // unit vector: where the lane goes at that point
    float distance = 0.0F; // meters from the point that closest() was asked about
    // The heading given to closest() points against the lane. So this car goes
    // on without a turn when it drives back along the street. Without this, a
    // car on its way against a one-way street kept turning around.
    bool facesBack = false;
};

// How far every node is from one goal.
struct StreetField {
    StreetSpot goal;
    // One entry for each graph node: the cost of the best way to the goal, in
    // meters. A stretch against a one-way street counts kWrongWayCost times.
    // Infinity: no way, or none within the limit.
    std::vector<float> toGoal;
};

class StreetNet {
public:
    // `routes` must come from this same map. The net copies what it needs, so
    // both may go away afterward.
    StreetNet(const CityMap& map, const Routes& routes);

    // The closest spot on a drivable street, at most `reach` meters away. With
    // a `heading` (radians), a lane that points another way looks farther off
    // than it is (see kHeadingCost). So a car finds its own side of the street.
    // std::nullopt if there is none, or if any input is not finite.
    [[nodiscard]] std::optional<StreetSpot> closest(Vec2 p, float reach,
                                                    std::optional<float> heading) const;

    // The cost from every node to the goal, up to `limit` meters. A broken
    // goal or limit gives infinity everywhere.
    [[nodiscard]] StreetField fieldTo(const StreetSpot& goal, float limit) const;

    // The points of the way from a spot to the field's goal, with rounded
    // corners. It starts at from.point. It ends at the goal, after `length`
    // meters, or after kMaxWayStreets streets, whatever comes first.
    //
    // A car on the other lane of the goal's street stays in its lane: its way
    // ends beside the goal. A spot at the goal gives one point. If there is
    // no way, the answer is empty.
    [[nodiscard]] std::vector<Vec2> wayAlong(const StreetField& field, const StreetSpot& from,
                                             float length) const;

private:
    // One graph edge with its lane line. A street that is not in the net has
    // no points.
    struct Street {
        std::size_t from = 0; // graph nodes
        std::size_t to = 0;
        std::vector<Vec2> points;
        std::vector<float> stations;     // meters along the line, at each point
        std::optional<std::size_t> twin; // the edge of the same street the other way

        [[nodiscard]] float length() const { return stations.empty() ? 0.0F : stations.back(); }
    };
    // One street, driven from one end to the other.
    struct Leg {
        std::size_t edge = 0;
        bool wrongWay = false; // against a one-way street: from its `to` node to `from`
    };
    struct Segment {
        std::size_t edge = 0;
        std::size_t index = 0; // from points[index] to points[index + 1]
    };

    // True for a spot on a street of this net.
    [[nodiscard]] bool knows(const StreetSpot& spot) const;
    [[nodiscard]] std::size_t endOf(Leg leg) const;
    // The same street the other way.
    [[nodiscard]] Leg opposite(Leg leg) const;
    // The place on opposite(leg) beside `driven` meters along `leg`.
    [[nodiscard]] float mirrored(Leg leg, float driven) const;
    // How many meters along the leg the goal is, if it is on this street. The
    // goal is on both directions of its street.
    [[nodiscard]] std::optional<float> goalOn(Leg leg, const StreetSpot& goal) const;
    // The cost to the goal from `driven` meters along the leg.
    [[nodiscard]] float costFrom(Leg leg, float driven, const StreetField& field) const;
    // The best leg out of the node at the end of `before`.
    [[nodiscard]] std::optional<Leg> nextLeg(Leg before, const StreetField& field) const;
    // Adds the points of a leg from `start` to `end` meters along it.
    void addStretch(std::vector<Vec2>& line, Leg leg, float start, float end) const;

    std::vector<Street> streets_;            // one for each graph edge
    std::vector<std::vector<Leg>> leaving_;  // for each node: the legs that start there
    std::vector<std::vector<Leg>> arriving_; // for each node: the legs that end there
    std::vector<Segment> segments_;
    // Each cell lists the segments whose box touches it, as indices.
    GridIndex<std::vector<std::size_t>> grid_;
};

} // namespace haganav::core
