#pragma once

// Traffic lanes: the line an AI car follows along each road graph edge.
//
// Israel drives on the right. So each lane sits on the right side of its
// road, seen in its own driving direction. A lane also keeps clear of the
// parked cars: a road side with parked cars gives up a car's width plus the
// curb gap.
//
// This is pure data with no raylib and no Box2D. Nothing drives on it yet.

#include "core/map/city_map.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

// Speed limits, in meters per second. A km/h value divided by 3.6 gives m/s.
// They are named, so a playtest can tune them in one place.
inline constexpr float kSpeedLimitMainRoad = 13.9F;    // primary, secondary: 50 km/h
inline constexpr float kSpeedLimitTertiary = 12.5F;    // 45 km/h
inline constexpr float kSpeedLimitLink = 11.1F;        // any "*_link" ramp: 40 km/h
inline constexpr float kSpeedLimitStreet = 9.7F;       // every other drivable kind: 35 km/h
inline constexpr float kSpeedLimitService = 5.6F;      // service roads: 20 km/h
inline constexpr float kSpeedLimitLivingStreet = 4.2F; // shared streets: 15 km/h

// On a closed road (a roundabout), an edge's node can match two road points:
// the first and the last. The right stretch of road is the one whose length
// matches the edge's length this closely, in meters. The map file rounds
// lengths to 0.1 m, so 0.5 m is plenty.
inline constexpr float kEdgeLengthTolerance = 0.5F;

// At a bend, a lane point moves out along the corner's miter (the line that
// halves the corner). A sharp bend makes a long miter. It may reach at most
// this many times the lane's offset, so a hairpin does not make a spike.
inline constexpr float kMaxMiterRatio = 2.0F;

// One lane: the path of one road graph edge, shifted to its side of the road.
struct Lane {
    std::size_t edge = 0;     // index into RoadGraph::edges
    std::vector<Vec2> points; // from the edge's `from` node to its `to` node, in driving order
    float speedLimit = 0.0F;  // meters per second
    bool aiAllowed = false;   // AI cars may spawn and route here
};

// The speed limit of a road kind (the OSM "highway" value), in meters per second.
[[nodiscard]] float laneSpeedLimit(std::string_view kind);

// False for service roads, living streets and tracks. Those are driveways,
// parking aisles and shared streets. Every other kind is true.
[[nodiscard]] bool aiMayDrive(std::string_view kind);

// Builds one lane per graph edge, in edge order.
//
// - The edge's stretch of road runs from the `from` node's point to the `to`
//   node's point. On a closed road, the stretch whose length matches
//   edge.length (within kEdgeLengthTolerance) wins.
// - The open part of the road runs from -width/2 (the right curb) to
//   +width/2 (the left curb), measured left of the point order. A side with
//   a parked car in `parked` gives up 2 * carHalfSize.y + kParkedCarCurbGap.
// - A one-way road gets one lane, in the middle of the open part.
// - A two-way road splits the open part at its middle. A lane that follows
//   the point order runs in the middle of the right half. A lane that runs
//   against it runs in the middle of the left half.
//
// The same inputs always give the same lanes.
[[nodiscard]] std::vector<Lane> buildLanes(const CityMap& map, std::span<const ParkedCar> parked,
                                           Vec2 carHalfSize);

} // namespace haganav::core
