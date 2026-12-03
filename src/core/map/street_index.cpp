#include "core/map/street_index.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace haganav::core {

namespace {

// A grid side never gets more cells than this, even for a huge or broken
// map. That caps the memory the index can use.
constexpr double kMaxCellsPerSide = 1024.0;

// Turns a position measured in cells (such as 3.7) into a whole cell number
// that is inside the grid. Casting a float that is NaN or too large to int
// is undefined behavior in C++, so every such value is clamped first.
int clampedCell(float cell, int count) {
    if (!(cell > 0.0F)) { // also true for NaN, because every NaN compare is false
        return 0;
    }
    if (cell >= static_cast<float>(count - 1)) {
        return count - 1;
    }
    return static_cast<int>(cell); // for positive numbers, this rounds down
}

} // namespace

float distanceToSegment(Vec2 p, Vec2 a, Vec2 b) {
    const float abX = b.x - a.x;
    const float abY = b.y - a.y;
    const float lengthSquared = (abX * abX) + (abY * abY);
    // t says where the closest point is along the segment: 0 at a, 1 at b.
    // A segment with no length is just the point a.
    float t = 0.0F;
    if (lengthSquared > 0.0F) {
        const float along = ((p.x - a.x) * abX) + ((p.y - a.y) * abY);
        t = std::clamp(along / lengthSquared, 0.0F, 1.0F);
    }
    return std::hypot(p.x - (a.x + (t * abX)), p.y - (a.y + (t * abY)));
}

StreetIndex::StreetIndex(const CityMap& map, float cellSize) {
    // 1. Collect the segments of every named road, and the box around them.
    Vec2 low{std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    Vec2 high{std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest()};
    for (std::size_t i = 0; i < map.roads.size(); ++i) {
        const Road& road = map.roads[i];
        if (road.nameHe.empty()) {
            continue;
        }
        for (std::size_t j = 0; j + 1 < road.points.size(); ++j) {
            segments_.push_back({road.points[j], road.points[j + 1], i});
        }
        for (const Vec2& p : road.points) {
            low = {std::min(low.x, p.x), std::min(low.y, p.y)};
            high = {std::max(high.x, p.x), std::max(high.y, p.y)};
        }
    }
    if (segments_.empty()) {
        return; // no grid: nearest() finds nothing
    }

    // 2. Size the grid. The extent is in double: the distance between two
    // far-apart floats can be too big for a float.
    const double extentX = static_cast<double>(high.x) - static_cast<double>(low.x);
    const double extentY = static_cast<double>(high.y) - static_cast<double>(low.y);
    double size = (cellSize > 0.0F && std::isfinite(cellSize)) ? cellSize : kStreetIndexCellSize;
    size = std::max(size, std::max(extentX, extentY) / kMaxCellsPerSide);
    cellSize_ = static_cast<float>(size);
    origin_ = low;
    // +1: a point exactly on the north or east edge still gets a cell.
    columns_ = static_cast<int>(extentX / size) + 1;
    rows_ = static_cast<int>(extentY / size) + 1;
    cells_.resize(static_cast<std::size_t>(columns_) * static_cast<std::size_t>(rows_));

    // 3. Put each segment in every cell its bounding box touches. That can
    // be a few more cells than the segment really crosses. It never misses
    // one, which is what matters.
    for (std::size_t s = 0; s < segments_.size(); ++s) {
        const Segment& seg = segments_[s];
        const int column0 = cellColumn(std::min(seg.a.x, seg.b.x));
        const int column1 = cellColumn(std::max(seg.a.x, seg.b.x));
        const int row0 = cellRow(std::min(seg.a.y, seg.b.y));
        const int row1 = cellRow(std::max(seg.a.y, seg.b.y));
        for (int row = row0; row <= row1; ++row) {
            for (int column = column0; column <= column1; ++column) {
                cells_[cellAt(column, row)].push_back(s);
            }
        }
    }
}

int StreetIndex::cellColumn(float x) const {
    return clampedCell((x - origin_.x) / cellSize_, columns_);
}

int StreetIndex::cellRow(float y) const {
    return clampedCell((y - origin_.y) / cellSize_, rows_);
}

std::size_t StreetIndex::cellAt(int column, int row) const {
    return (static_cast<std::size_t>(row) * static_cast<std::size_t>(columns_)) +
           static_cast<std::size_t>(column);
}

std::optional<NearestStreet> StreetIndex::nearest(Vec2 point, float maxDistance) const {
    if (cells_.empty() || !isFinite(point) || !(maxDistance >= 0.0F)) {
        return std::nullopt;
    }
    // Any segment within maxDistance must touch a cell in this square.
    const int column0 = cellColumn(point.x - maxDistance);
    const int column1 = cellColumn(point.x + maxDistance);
    const int row0 = cellRow(point.y - maxDistance);
    const int row1 = cellRow(point.y + maxDistance);

    std::optional<NearestStreet> best;
    for (int row = row0; row <= row1; ++row) {
        for (int column = column0; column <= column1; ++column) {
            for (const std::size_t s : cells_[cellAt(column, row)]) {
                const Segment& seg = segments_[s];
                const float distance = distanceToSegment(point, seg.a, seg.b);
                if (distance > maxDistance) {
                    continue;
                }
                // A long segment sits in many cells, so we may test it more
                // than once. That is harmless: it gives the same distance.
                const bool better = !best || distance < best->distance ||
                                    (distance == best->distance && seg.road < best->road);
                if (better) {
                    best = NearestStreet{seg.road, distance};
                }
            }
        }
    }
    return best;
}

} // namespace haganav::core
