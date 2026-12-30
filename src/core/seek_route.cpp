#include "core/seek_route.hpp"

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/player.hpp"

#include <algorithm>
#include <cmath>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <queue>
#include <vector>

namespace haganav::core {

namespace {

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// The circle that must fit along the way. It is a little smaller than the
// player: by as much as the player may sink into a wall. So a player who
// leans on a wall still finds a way along it, or away from it.
constexpr float kBodyRadius = kPlayerRadius - kSolidOverlapTolerance;

// How far apart the tested circles are along a way, in meters. That is
// less than their radius. So a solid can reach at most 2 cm into the way
// between two circles, and the player slides past that.
constexpr float kWayStep = 0.25F;

// No point of a car is farther than this from the car's center, in meters.
constexpr float kCarReach = kCarHalfSize.x + kCarHalfSize.y;

// The things around the start that matter for one search.
class Surroundings {
public:
    Surroundings(const World& world, Vec2 from) : world_(&world) {
        for (std::size_t i = 0; i < world.carCount(); ++i) {
            const Vec2 at = world.carPosition(i);
            // "Not within" also skips a place that is not finite: every
            // compare with NaN is false.
            if (!(distanceBetween(at, from) <= kSeekReach)) {
                continue;
            }
            const TurnedBox box{
                .center = at, .halfSize = kCarHalfSize, .heading = world.carHeading(i)};
            if (world.carIsParked(i)) {
                parkedCars_.push_back(box);
            } else if (world.carActive(i)) {
                const float speed =
                    distanceBetween(world.previousCarPosition(i), at) * static_cast<float>(kSimHz);
                if (speed < kCarStopSpeed) {
                    stillAiCars_.push_back(box);
                }
            }
        }
    }

    [[nodiscard]] bool hasParkedCar() const { return !parkedCars_.empty(); }

    // The closest parked car that a player at `at` can get into, or null.
    // The pointer stays valid as long as this object lives.
    [[nodiscard]] const TurnedBox* carInRange(Vec2 at) const {
        const TurnedBox* best = nullptr;
        float bestDistance = kEnterRange;
        for (const TurnedBox& car : parkedCars_) {
            if (!closeTo(at, car, kEnterRange)) {
                continue;
            }
            const float distance = distanceToBox(at, car);
            if (distance <= bestDistance) {
                best = &car;
                bestDistance = distance;
            }
        }
        return best;
    }

    // The least that a player at `at` still has to run to reach a parked
    // car, in meters: the straight way to the closest one, with nothing in
    // the way. Call it only if hasParkedCar().
    [[nodiscard]] float leastWayLeft(Vec2 at) const {
        float leastSquared = std::numeric_limits<float>::infinity();
        for (const TurnedBox& car : parkedCars_) {
            const float dx = car.center.x - at.x;
            const float dy = car.center.y - at.y;
            leastSquared = std::min(leastSquared, (dx * dx) + (dy * dy));
        }
        // The way ends in range of the car's box, before its center.
        return std::max(std::sqrt(leastSquared) - kEnterRange - kCarReach, 0.0F);
    }

    // True if the player can run straight from `from` to `to`.
    [[nodiscard]] bool freeWay(Vec2 from, Vec2 to) const {
        return walkUntil(from, to, [](Vec2 /*at*/) { return false; });
    }

    // The same for a run at a car's center. The way ends where the player
    // can get in, so what stands closer to the car does not matter.
    [[nodiscard]] bool freeWayToCar(Vec2 from, const TurnedBox& car) const {
        return walkUntil(from, car.center,
                         [&car](Vec2 at) { return distanceToBox(at, car) <= kEnterRange; });
    }

    // The parked car whose center is closest to `at`, if the player can run
    // straight to it, or null. No way to another car can be much shorter:
    // at most by a meter or two, when that car's long end points at `at`.
    [[nodiscard]] const TurnedBox* nearestCarInView(Vec2 at) const {
        const auto nearest = std::ranges::min_element(parkedCars_, {}, [at](const TurnedBox& car) {
            return distanceBetween(at, car.center);
        });
        return nearest != parkedCars_.end() && freeWayToCar(at, *nearest) ? &*nearest : nullptr;
    }

private:
    // A cheap first test: false only if the car's box is farther than
    // `range` from `at`. The car fits in a circle around its center, and
    // most cars are much too far away.
    [[nodiscard]] static bool closeTo(Vec2 at, const TurnedBox& car, float range) {
        const float reach = range + kCarReach;
        const float dx = car.center.x - at.x;
        const float dy = car.center.y - at.y;
        return (dx * dx) + (dy * dy) <= reach * reach;
    }

    [[nodiscard]] bool blocked(Vec2 at) const {
        return world_->touchesSolid(at, kBodyRadius) ||
               std::ranges::any_of(stillAiCars_, [at](const TurnedBox& car) {
                   return closeTo(at, car, kBodyRadius) && circleTouchesBox(at, kBodyRadius, car);
               });
    }

    // Goes from `from` to `to` in small steps. True if it gets to `to`, or
    // to a point where arrived(point) is true, before anything blocks it.
    template <class Arrived>
    [[nodiscard]] bool walkUntil(Vec2 from, Vec2 to, Arrived arrived) const {
        const int steps = static_cast<int>(distanceBetween(from, to) / kWayStep) + 1;
        for (int k = 0; k <= steps; ++k) {
            const Vec2 at = lerp(from, to, static_cast<float>(k) / static_cast<float>(steps));
            if (arrived(at)) {
                return true;
            }
            if (blocked(at)) {
                return false;
            }
        }
        return true;
    }

    // Not owned. Surroundings lives only during one search, and the world
    // outlives it.
    const World* world_;
    std::vector<TurnedBox> parkedCars_;
    std::vector<TurnedBox> stillAiCars_; // police cars too
};

// How wide a cell of the search's grid is, in meters.
// Garden gates are the narrowest gaps that a seek often has to use. A gate
// is 1.2 m wide (kGateWidth in map/walls_and_lamps.hpp), and the circle is
// 0.8 m wide. So its center has a strip of 0.4 m to pass through. Smaller
// cells than that put a cell center into every such strip. With 1 m cells,
// the search missed most gates, and a player in a garden found no way out.
constexpr float kCellSize = 0.35F;

// The number of cells that cover `length` meters.
constexpr int cellsIn(float length) {
    return static_cast<int>(length / kCellSize) + 1;
}

// Finds the shortest way with the A* algorithm ("A star"). It lays a grid of
// small cells over the ground, and spreads out from the start, from cell to
// cell. For each reached cell it knows the way so far, and the least that is
// left (leastWayLeft()). It always goes on from the cell where the two
// together are smallest. The estimate never says too much. So the first
// cell it goes on from that is next to a parked car has the shortest way of
// all, and the search looks at few cells that lead away from the cars.
//
// The cells line up with the map, not with the player. So the grid stays
// the same while the player runs, and so does the way.
class RouteSearch {
public:
    RouteSearch(const Surroundings& around, Vec2 from)
        : around_(&around), from_(from),
          southWest_{(std::floor(from.x / kCellSize) - static_cast<float>(kHalf)) * kCellSize,
                     (std::floor(from.y / kCellSize) - static_cast<float>(kHalf)) * kCellSize},
          cells_(std::size_t{kSide} * std::size_t{kSide}) {}

    // The answer of nextSeekPoint().
    [[nodiscard]] std::optional<Vec2> nextPoint() {
        // The start is not at a cell's center. So first run straight to the
        // center of each cell within about a meter.
        constexpr int kNear = cellsIn(0.9F);
        for (int row = kHalf - kNear; row <= kHalf + kNear; ++row) {
            for (int column = kHalf - kNear; column <= kHalf + kNear; ++column) {
                const CellIndex cell = indexOf(column, row);
                reach(cell, distanceBetween(from_, centerOf(cell)), from_, kNoCell);
            }
        }
        while (!open_.empty()) {
            const auto [wholeWay, length, cell] = open_.top(); // the smallest one
            open_.pop();
            // A cell is listed again each time a shorter way to it is found.
            // Only the shortest one counts.
            if (length > cells_.at(cell).length) {
                continue;
            }
            if (const TurnedBox* car = around_->carInRange(centerOf(cell))) {
                return firstTurn(cell, *car);
            }
            reachNeighbors(cell, length);
        }
        return std::nullopt;
    }

private:
    // A cell's place in cells_. 32 bits are plenty, and they keep a Cell at
    // 8 bytes. That matters, because every search fills about 750,000.
    using CellIndex = std::uint32_t;
    static constexpr CellIndex kNoCell = std::numeric_limits<CellIndex>::max();
    // The cells on each side of the start's cell. No way is longer than
    // kSeekReach, so a way with one more cell never leaves the grid.
    static constexpr int kHalf = cellsIn(kSeekReach) + 2;
    static constexpr int kSide = (2 * kHalf) + 1;

    struct Cell {
        float length = std::numeric_limits<float>::infinity(); // of the shortest way here
        CellIndex previous = kNoCell;                          // the cell before it on that way
    };

    // A reached cell. The compiler writes operator<=> for it: it compares the
    // members one by one, in this order.
    struct Reached {
        float wholeWay = 0.0F; // the way so far, plus the least that is left
        float length = 0.0F;   // the way so far
        CellIndex cell = 0;
        auto operator<=>(const Reached&) const = default;
    };

    [[nodiscard]] static CellIndex indexOf(int column, int row) {
        return static_cast<CellIndex>((row * kSide) + column);
    }
    [[nodiscard]] static int columnOf(CellIndex cell) { return static_cast<int>(cell) % kSide; }
    [[nodiscard]] static int rowOf(CellIndex cell) { return static_cast<int>(cell) / kSide; }
    [[nodiscard]] Vec2 centerOf(CellIndex cell) const {
        return {southWest_.x + ((static_cast<float>(columnOf(cell)) + 0.5F) * kCellSize),
                southWest_.y + ((static_cast<float>(rowOf(cell)) + 0.5F) * kCellSize)};
    }

    // Notes a way of `length` meters to `cell`, if it is the shortest one so
    // far and its last part, the straight run from `at`, is free.
    void reach(CellIndex cell, float length, Vec2 at, CellIndex previous) {
        if (!(length < cells_.at(cell).length)) {
            return;
        }
        const Vec2 to = centerOf(cell);
        const float wholeWay = length + around_->leastWayLeft(to);
        // The free way test comes last, because it takes the most time.
        if (wholeWay <= kSeekReach && around_->freeWay(at, to)) {
            cells_.at(cell) = {.length = length, .previous = previous};
            open_.push({.wholeWay = wholeWay, .length = length, .cell = cell});
        }
    }

    // Goes on from `cell`, `length` meters from the start, to the 8 cells
    // around it.
    void reachNeighbors(CellIndex cell, float length) {
        const Vec2 at = centerOf(cell);
        for (int up = -1; up <= 1; ++up) {
            for (int right = -1; right <= 1; ++right) {
                // `cell` itself needs no test: a way back to it is longer.
                const float cells = (up != 0 && right != 0) ? std::numbers::sqrt2_v<float> : 1.0F;
                reach(indexOf(columnOf(cell) + right, rowOf(cell) + up),
                      length + (cells * kCellSize), at, cell);
            }
        }
    }

    // The farthest point on the way to `car` that the player can run to in a
    // straight line. The way ends at `cell`, next to the car. So the player
    // cuts across the grid's corners, instead of running from cell to cell.
    [[nodiscard]] Vec2 firstTurn(CellIndex cell, const TurnedBox& car) const {
        if (around_->freeWayToCar(from_, car)) {
            return car.center;
        }
        // Step back along the way until a cell is in plain view. The first
        // cell of the way always is: reach() tested the run to it.
        while (cells_.at(cell).previous != kNoCell && !around_->freeWay(from_, centerOf(cell))) {
            cell = cells_.at(cell).previous;
        }
        return centerOf(cell);
    }

    // Not owned. Both live only inside nextSeekPoint().
    const Surroundings* around_;
    Vec2 from_;
    Vec2 southWest_; // the grid's corner
    std::vector<Cell> cells_;
    // The reached cells to go on from. std::greater puts the smallest one on
    // top. When two are equal, the lower cell comes first, so every run
    // finds the same way.
    std::priority_queue<Reached, std::vector<Reached>, std::greater<>> open_;
};

} // namespace

std::optional<Vec2> nextSeekPoint(const World& world, Vec2 from) {
    const Surroundings around(world, from);
    // No car is within reach of a start that is not finite, so that case
    // ends here too.
    if (!around.hasParkedCar()) {
        return std::nullopt;
    }
    // Most searches end here, so the grid is only for the hard ones.
    if (const TurnedBox* car = around.carInRange(from)) {
        return car->center;
    }
    if (const TurnedBox* car = around.nearestCarInView(from)) {
        return car->center;
    }
    return RouteSearch(around, from).nextPoint();
}

} // namespace haganav::core
