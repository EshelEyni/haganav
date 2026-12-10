#include "core/traffic/road_cover.hpp"

#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_index.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace haganav::core {

namespace {

// The side of one grid cell. A city street is a few meters wide, so a cell
// lists only the few roads that pass near it.
constexpr float kCellSize = 20.0F; // meters

// True for a road whose surface can be measured: drivable, with a proper
// width.
bool measurable(const Road& road) {
    return road.drivable && std::isfinite(road.width) && road.width > 0.0F;
}

// The box that holds every measurable road, grown by `pad`. The grid only
// needs to cover that box: farther out, every point is beyond the reach.
GrowingBox coveredBox(const CityMap& map, float pad) {
    GrowingBox box;
    for (const Road& road : map.roads) {
        if (measurable(road)) {
            box.add(boxOf(road.points));
        }
    }
    if (box.isEmpty()) {
        return GrowingBox{Vec2{}, Vec2{}}; // a map with no roads: one tiny cell
    }
    return box.grown(pad);
}

// The widest road of the map, in meters.
float widestRoad(const CityMap& map) {
    float widest = 0.0F;
    for (const Road& road : map.roads) {
        if (measurable(road)) {
            widest = std::max(widest, road.width);
        }
    }
    return widest;
}

} // namespace

RoadCover::RoadCover(const CityMap& map, float reach)
    : reach_(reach), cells_(coveredBox(map, (widestRoad(map) / 2.0F) + reach), kCellSize) {
    for (const Road& road : map.roads) {
        if (!measurable(road)) {
            continue;
        }
        const float half = road.width / 2.0F;
        for (std::size_t i = 1; i < road.points.size(); ++i) {
            const Vec2 a = road.points[i - 1];
            const Vec2 b = road.points[i];
            if (!isFinite(a) || !isFinite(b)) {
                continue;
            }
            // Every cell that a point within `reach` of this road's surface
            // can be in.
            GrowingBox box;
            box.add(a);
            box.add(b);
            cells_.forCells(box.grown(half + reach),
                            [&](Cell& cell) { cell.push_back({.a = a, .b = b, .half = half}); });
        }
    }
}

float RoadCover::outside(Vec2 p) const {
    float nearest = reach_;
    // cellAt() gives null for a point outside the grid, or one that is not
    // a finite number.
    const Cell* cell = cells_.cellAt(p);
    if (cell == nullptr) {
        return nearest;
    }
    for (const Segment& segment : *cell) {
        nearest = std::min(nearest, distanceToSegment(p, segment.a, segment.b) - segment.half);
    }
    return nearest;
}

} // namespace haganav::core
