#pragma once

#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace haganav::core {

// The answer to "which named street is closest to this point?".
struct NearestStreet {
    std::size_t road = 0;  // index into CityMap::roads
    float distance = 0.0F; // meters from the point to the road's center line
};

// The grid cell size of a StreetIndex, in meters. Most city blocks are
// 50-100 m across, so a query only looks at a few cells.
inline constexpr float kStreetIndexCellSize = 50.0F;

// The HUD names a street only when the camera is this close to it.
// Farther away (in a field or a big park) no street is shown.
inline constexpr float kStreetNearbyDistance = 50.0F; // meters

// The shortest distance from point `p` to the line segment from `a` to `b`.
[[nodiscard]] float distanceToSegment(Vec2 p, Vec2 a, Vec2 b);

// Finds the named street nearest to a point, fast.
//
// A city has tens of thousands of road segments. Checking all of them every
// frame would be slow. So the index lays a grid of square cells over the
// city, and each cell lists the segments that pass through it. A query then
// checks only the cells near the point.
//
// Only roads with a Hebrew name are indexed: the HUD has nothing to show
// for an unnamed road.
class StreetIndex {
public:
    explicit StreetIndex(const CityMap& map, float cellSize = kStreetIndexCellSize);

    // The named road whose center line is closest to `point`, if one is
    // within `maxDistance` meters. Ties go to the lower road index, so the
    // answer never depends on the order cells are visited.
    [[nodiscard]] std::optional<NearestStreet> nearest(Vec2 point, float maxDistance) const;

    // How many road segments the index holds. Useful in tests.
    [[nodiscard]] std::size_t segmentCount() const { return segments_.size(); }

private:
    struct Segment {
        Vec2 a;
        Vec2 b;
        std::size_t road = 0;
    };

    // The column or row that holds a coordinate, clamped to the grid.
    [[nodiscard]] int cellColumn(float x) const;
    [[nodiscard]] int cellRow(float y) const;
    // Where cell (column, row) is in cells_.
    [[nodiscard]] std::size_t cellAt(int column, int row) const;

    std::vector<Segment> segments_;
    // One list of segment indices per cell, row by row: cell (column, row)
    // is cells_[row * columns_ + column].
    std::vector<std::vector<std::size_t>> cells_;
    Vec2 origin_; // south-west corner of the grid, in meters
    float cellSize_ = kStreetIndexCellSize;
    int columns_ = 0;
    int rows_ = 0;
};

} // namespace haganav::core
