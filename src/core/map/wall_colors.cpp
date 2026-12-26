#include "core/map/wall_colors.hpp"

#include "core/map/city_mesh.hpp"
#include "core/map/walls_and_lamps.hpp"

#include <array>
#include <span>
#include <utility>

namespace haganav::core {

namespace {

// A city block or less, so a cell lists only a few houses.
constexpr float kCellMeters = 40.0F;

} // namespace

WallColors::WallColors(const CityMap& map, const CityProps& props) {
    GrowingBox bounds;
    bounds.add(map.city.boundsMin);
    bounds.add(map.city.boundsMax);
    Grid grid(bounds, kCellMeters);
    const auto add = [this, &grid](std::vector<Vec2> ring, Rgba color) {
        if (ring.empty()) {
            return;
        }
        const std::size_t index = walls_.size();
        grid.forCells(boxOf(ring).grown(kWallColorReach),
                      [index](std::vector<std::size_t>& cell) { cell.push_back(index); });
        walls_.push_back({.ring = std::move(ring), .color = color});
    };
    walls_.reserve(map.buildings.size() + props.walls.size());
    for (const MapBuilding& building : map.buildings) {
        add(building.footprint, buildingWallColor(building));
    }
    for (const GardenWall& wall : props.walls) {
        const std::array<Vec2, 4> corners = wallOutline(wall);
        add({corners.begin(), corners.end()}, kWallStones.at(wall.stone % kWallStones.size()));
    }
    grid_ = std::move(grid);
}

Rgba WallColors::colorAt(Vec2 point) const {
    const std::vector<std::size_t>* cell = grid_ ? grid_->cellAt(point) : nullptr;
    Rgba color = kPlainDust;
    if (cell == nullptr) {
        return color;
    }
    float closest = kWallColorReach;
    for (const std::size_t index : *cell) {
        const float distance = distanceToRing(walls_[index].ring, point);
        if (distance <= closest) {
            closest = distance;
            color = walls_[index].color;
        }
    }
    return color;
}

} // namespace haganav::core
