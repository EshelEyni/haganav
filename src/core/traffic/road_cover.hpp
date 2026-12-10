#pragma once

// How far a point is outside the drivable roads of a map.
//
// A road's surface is its center line, widened by half the road's width on
// each side. A point within that half width of the line is on the road.
// Routes (routes.hpp) uses this to check that a turn's curve stays on the
// asphalt, and does not cut across a roundabout's island or a block.
//
// This is pure logic with no raylib and no Box2D.

#include "core/map/city_map.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"

#include <vector>

namespace haganav::core {

class RoadCover {
public:
    // `reach` is how far outside a road it still measures, in meters. A
    // bigger reach puts each road into more grid cells, so it costs memory.
    // It copies what it needs from the map. So the map may go away
    // afterward.
    RoadCover(const CityMap& map, float reach);

    // How many meters `p` is outside the nearest drivable road: its distance
    // to the road's center line, less half the road's width. 0 or less is on
    // a road. It gives `reach` for a point at least that far from every
    // road, and for a point that is not a finite number.
    [[nodiscard]] float outside(Vec2 p) const;

private:
    // One straight piece of a road's center line.
    struct Segment {
        Vec2 a;
        Vec2 b;
        float half = 0.0F; // half the road's width
    };
    using Cell = std::vector<Segment>;

    float reach_;
    // Each cell lists the segments within `reach` of it. So a question only
    // looks at a few segments, not at every road in the city.
    GridIndex<Cell> cells_;
};

} // namespace haganav::core
