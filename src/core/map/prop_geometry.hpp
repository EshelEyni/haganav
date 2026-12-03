#pragma once

// Shared tools for placing and building city props: plants (plants.hpp),
// garden walls and street lamps (walls_and_lamps.hpp).
//
// - A growing box and a few polygon tests, to judge a spot.
// - A uniform grid index, so a spot only checks the map items near it.
// - Sun shading and quads, to build the props' meshes.
//
// This is pure logic with no raylib.

#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <span>
#include <vector>

namespace haganav::core {

// An axis-aligned box that grows to hold the points added to it. A new box
// is empty: its min is +infinity and its max is -infinity, so the first
// point becomes both corners.
struct GrowingBox {
    Vec2 min{std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()};
    Vec2 max{-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};

    void add(Vec2 p) {
        min = {std::min(min.x, p.x), std::min(min.y, p.y)};
        max = {std::max(max.x, p.x), std::max(max.y, p.y)};
    }
    void add(const GrowingBox& other) {
        // An empty box has min = +inf and max = -inf. Adding those two corners
        // would make this box endless. So an empty box adds nothing.
        if (other.isEmpty()) {
            return;
        }
        add(other.min);
        add(other.max);
    }
    [[nodiscard]] GrowingBox grown(float margin) const {
        return {{min.x - margin, min.y - margin}, {max.x + margin, max.y + margin}};
    }
    [[nodiscard]] bool contains(Vec2 p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
    // True when the boxes share some area, or touch.
    [[nodiscard]] bool overlaps(const GrowingBox& other) const {
        return min.x <= other.max.x && other.min.x <= max.x && min.y <= other.max.y &&
               other.min.y <= max.y;
    }
    // A box with no points is inside out: its min is above its max.
    [[nodiscard]] bool isEmpty() const { return min.x > max.x || min.y > max.y; }
};

[[nodiscard]] GrowingBox boxOf(std::span<const Vec2> points);

// Whether p is inside a polygon. This works for either winding.
[[nodiscard]] bool insidePolygon(std::span<const Vec2> ring, Vec2 p);

// The shortest distance from p to the outline of a ring.
[[nodiscard]] float distanceToRing(std::span<const Vec2> ring, Vec2 p);

// Twice the signed area of the triangle o, a, b. It is positive when the
// turn o -> a -> b goes counter-clockwise, and 0 when the points line up.
[[nodiscard]] float cross(Vec2 o, Vec2 a, Vec2 b);

// The shortest distance between the segments a-b and c-d. It is 0 when they
// cross or touch.
[[nodiscard]] float distanceBetweenSegments(Vec2 a, Vec2 b, Vec2 c, Vec2 d);

// The most cells a grid index has across. It keeps a broken map (say, with
// points 10,000 km apart) from making a huge grid. Rosh HaAyin needs about
// 260 cells of 40 m across.
inline constexpr int kMaxGridCellsPerSide = 1024;

// A uniform grid over a part of the city. Each square cell holds a `Cell`:
// for example, lists of the roads and buildings near it.
//
// A placer puts each item into every cell that its box, grown by its search
// distance, touches. Then a spot only needs the items listed in its own
// cell, not every item in the city.
//
// It is a template: `Cell` is a type parameter. Each placer picks its own
// cell type, and the compiler writes a GridIndex for each one.
template <class Cell>
class GridIndex {
public:
    // `cellSize` is in meters. A very big area gets bigger cells, so the grid
    // never has more than kMaxGridCellsPerSide cells across.
    GridIndex(const GrowingBox& bounds, float cellSize) : origin_(bounds.min) {
        const float width = bounds.max.x - bounds.min.x;
        const float height = bounds.max.y - bounds.min.y;
        constexpr auto kMaxCells = static_cast<float>(kMaxGridCellsPerSide);
        cellSize_ = std::max({cellSize, width / kMaxCells, height / kMaxCells});
        columns_ = static_cast<int>(width / cellSize_) + 1;
        rows_ = static_cast<int>(height / cellSize_) + 1;
        cells_.resize(static_cast<std::size_t>(columns_) * static_cast<std::size_t>(rows_));
    }

    // Calls visit(cell) for every cell that `box` touches. This version can
    // change the cells: it is how items go in.
    template <class Visit>
    void forCells(const GrowingBox& box, Visit visit) {
        forIndices(box, [&](std::size_t i) { visit(cells_[i]); });
    }
    // The same, for reading only. A const GridIndex picks this one.
    template <class Visit>
    void forCells(const GrowingBox& box, Visit visit) const {
        forIndices(box, [&](std::size_t i) { visit(cells_[i]); });
    }

    // The cell that holds p, or null outside the grid.
    [[nodiscard]] const Cell* cellAt(Vec2 p) const {
        const float x = (p.x - origin_.x) / cellSize_;
        const float y = (p.y - origin_.y) / cellSize_;
        // Every compare with NaN is false, so a NaN spot is not inside.
        const bool inside = x >= 0.0F && y >= 0.0F && x < static_cast<float>(columns_) &&
                            y < static_cast<float>(rows_);
        if (!inside) {
            return nullptr;
        }
        return &cells_[index(static_cast<int>(x), static_cast<int>(y))];
    }

private:
    template <class Visit>
    void forIndices(const GrowingBox& box, Visit visit) const {
        const int column0 = column(box.min.x);
        const int column1 = column(box.max.x);
        const int row0 = row(box.min.y);
        const int row1 = row(box.max.y);
        for (int r = row0; r <= row1; ++r) {
            for (int c = column0; c <= column1; ++c) {
                visit(index(c, r));
            }
        }
    }
    // A coordinate's column or row, clamped to the grid. Casting a float
    // that is too big to int is undefined behavior, so clamp first.
    [[nodiscard]] static int clampedCell(float cell, int count) {
        if (!(cell > 0.0F)) { // also true for NaN: every compare with NaN is false
            return 0;
        }
        return static_cast<int>(std::min(cell, static_cast<float>(count - 1)));
    }
    [[nodiscard]] int column(float x) const {
        return clampedCell((x - origin_.x) / cellSize_, columns_);
    }
    [[nodiscard]] int row(float y) const { return clampedCell((y - origin_.y) / cellSize_, rows_); }
    [[nodiscard]] std::size_t index(int c, int r) const {
        return (static_cast<std::size_t>(r) * static_cast<std::size_t>(columns_)) +
               static_cast<std::size_t>(c);
    }

    Vec2 origin_;
    float cellSize_ = 1.0F;
    int columns_ = 0;
    int rows_ = 0;
    std::vector<Cell> cells_;
};

// A side turned fully away from the sun is this much darker
// (docs/art-direction.md, "Light and shadow").
inline constexpr float kMaxSunDarkening = 0.28F;

// Brightness of an upright side that faces `facing` on the ground: 1 toward
// the sun, 1 - kMaxSunDarkening away from it. (city_mesh.cpp shades walls
// the same way.)
[[nodiscard]] float sunShade(Vec2 facing);

// `c` with its red, green and blue times `factor`, kept in 0 to 255.
[[nodiscard]] Rgba scaled(Rgba c, float factor);

// Adds a quad as two triangles. The corners go counter-clockwise, seen from
// the side the quad faces.
void addQuad(MeshData& mesh, const std::array<Vec3, 4>& corners, const std::array<Vec2, 4>& uvs,
             Rgba color);

} // namespace haganav::core
