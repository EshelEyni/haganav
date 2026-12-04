#pragma once

#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <span>
#include <string>
#include <vector>

namespace haganav::core {

// One street name to draw at one place on the map.
struct StreetLabel {
    Vec2 position;          // ground point in meters, on the street
    std::string visualText; // UTF-8 in visual (left-to-right) order, ready to draw
    float streetLength = 0; // length of the road piece it sits on, in meters
};

// Street names repeat at most this often along the same street.
constexpr float kStreetLabelSpacing = 300.0F; // meters
// Road pieces shorter than this get no label. Their text would not fit.
constexpr float kStreetLabelMinRoadLength = 40.0F; // meters

// Returns the point `distance` meters along a polyline. The distance is
// clamped to the line, so it never walks past either end.
// An empty polyline gives (0, 0).
[[nodiscard]] Vec2 pointAlong(std::span<const Vec2> points, float distance);

// The total length of a polyline in meters.
[[nodiscard]] float polylineLength(std::span<const Vec2> points);

// Picks where to put Hebrew street names. Each named road piece is a
// candidate at its middle. Long pieces come first, and a name is skipped
// when the same name already has a label closer than `spacing` meters.
// A name the label font cannot draw (see labelFontCanDraw) gets no label.
// The result is sorted from the most important label (longest street piece)
// to the least, so a renderer that runs out of room keeps the best ones.
// The output is deterministic: same map in, same labels out.
[[nodiscard]] std::vector<StreetLabel> buildStreetLabels(const CityMap& map,
                                                         float spacing = kStreetLabelSpacing);

} // namespace haganav::core
