#include "core/traffic/gap.hpp"

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/path.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();

// A box's corners find their spots only on the part of the corridor near
// the spot of the box's center: this many times the box's reach (see
// GapCorridor::gapTo()) to each side. On a straight path a corner is never
// farther along than one reach. A tight turn bends the path, so it can be a
// little more.
constexpr float kCornerSearchFactor = 2.5F;

// How far `v` points to the left of `direction`, times their lengths.
float leftness(Vec2 direction, Vec2 v) {
    return (direction.x * v.y) - (direction.y * v.x);
}

} // namespace

float gapLookAhead(float speed) {
    if (std::isnan(speed)) {
        return kMaxGapLookAhead; // we do not know the speed, so look far
    }
    const float v = std::max(speed, 0.0F);
    // v^2 / (2a) is the distance to stop from v at a steady brake of a.
    const float stopping = v * v / (2.0F * kComfortBrake);
    return std::clamp(stopping + kGapLookAheadExtra, kMinGapLookAhead, kMaxGapLookAhead);
}

GapCorridor::GapCorridor(std::span<const PathPoint> path, Vec2 position, PathRange search,
                         float lookAhead) {
    const std::optional<PathProjection> here = closestOnPath(path, position, search);
    if (!here || !std::isfinite(lookAhead) || !(lookAhead > 0.0F)) {
        return; // the car is not on its path: the corridor stays empty
    }
    front_ = here->distance + kCarHalfSize.x;
    end_ = front_ + lookAhead;

    // Keep the segments from the one under the front bumper to the one
    // where the look-ahead ends.
    float station = 0.0F;
    std::optional<Segment> last; // the path's last segment with a length
    for (std::size_t i = 0; i + 1 < path.size() && station <= end_; ++i) {
        const Vec2 step = sub(path[i + 1].point, path[i].point);
        const float length = lengthOf(step);
        if (!(length > 0.0F)) {
            continue; // two points at the same place: no direction
        }
        last = Segment{.start = path[i].point,
                       .direction = scaled(step, 1.0F / length),
                       .length = length,
                       .station = station};
        if (station + length >= front_) {
            segments_.push_back(*last);
        }
        station += length;
    }
    // A car past the end of its path: the path goes on straight along its
    // last segment, as in path.hpp.
    if (segments_.empty() && last) {
        segments_.push_back(*last);
    }
    if (segments_.empty()) {
        return; // not reached: closestOnPath() found the car on a segment
    }
    for (const Segment& s : segments_) {
        bounds_.add(s.start);
        bounds_.add(add(s.start, scaled(s.direction, s.length)));
    }
    // Where the path ends before the look-ahead does, or starts after the
    // front bumper, the corridor goes on straight. The box covers that too.
    const Segment& first = segments_.front();
    const Segment& lastKept = segments_.back();
    bounds_.add(add(first.start, scaled(first.direction, front_ - first.station)));
    bounds_.add(add(lastKept.start, scaled(lastKept.direction, end_ - lastKept.station)));
}

GapCorridor::Spot GapCorridor::spotOf(Vec2 p, std::size_t first, std::size_t last) const {
    Spot best{.station = 0.0F, .lateral = 0.0F, .squared = kInfinity};
    float side = 0.0F;
    for (std::size_t k = first; k < last; ++k) {
        const Segment& s = segments_[k];
        const Vec2 offset = sub(p, s.start);
        // The two ends of the corridor go on straight, so a point beyond an
        // end still gets a spot, ahead of the front or past the end.
        const float lowest = (k == 0) ? -kInfinity : 0.0F;
        const float highest = (k + 1 == segments_.size()) ? kInfinity : s.length;
        const float along = std::clamp(dot(offset, s.direction), lowest, highest);
        const Vec2 away = sub(offset, scaled(s.direction, along));
        const float squared = dot(away, away);
        // "Less than": where two segments are equally close, the earlier
        // one wins, so the answer never depends on rounding luck.
        if (squared < best.squared) {
            best.station = s.station + along;
            best.squared = squared;
            side = leftness(s.direction, away);
        }
    }
    best.lateral = std::copysign(std::sqrt(best.squared), side);
    return best;
}

std::optional<float> GapCorridor::gapToStretch(float low, float high) const {
    // "Not" on purpose: a NaN end gives std::nullopt.
    if (!(low <= high) || high < front_ || low > end_) {
        return std::nullopt; // wholly behind the front bumper, or past the look-ahead
    }
    return std::max(low, front_) - front_;
}

std::optional<float> GapCorridor::gapToShape(std::span<const Spot> spots) const {
    // The shape's part inside the corridor runs from station `low` to
    // station `high`. Each end of that part is a corner inside the corridor,
    // or a point where an edge crosses one of the corridor's two sides.
    float low = kInfinity;
    float high = -kInfinity;
    const auto take = [&low, &high](float station) {
        low = std::min(low, station);
        high = std::max(high, station);
    };
    constexpr std::array<float, 2> kSides{-kGapCorridorHalfWidth, kGapCorridorHalfWidth};
    for (std::size_t i = 0; i < spots.size(); ++i) {
        const Spot& a = spots[i];
        const Spot& b = spots[(i + 1) % spots.size()];
        if (std::abs(a.lateral) <= kGapCorridorHalfWidth) {
            take(a.station);
        }
        for (const float side : kSides) {
            const float fromA = a.lateral - side;
            const float fromB = b.lateral - side;
            // The two ends lie on different sides of this side line.
            if ((fromA < 0.0F) != (fromB < 0.0F)) {
                const float t = fromA / (fromA - fromB);
                take(lerp(a.station, b.station, t));
            }
        }
    }
    return gapToStretch(low, high);
}

std::optional<float> GapCorridor::gapTo(const TurnedBox& box) const {
    if (empty() || !isFinite(box.center) || !isFinite(box.halfSize) ||
        !std::isfinite(box.heading)) {
        return std::nullopt;
    }
    // No part of the box is farther than half its diagonal from its center.
    const float reach = kGapCorridorHalfWidth + lengthOf(box.halfSize);
    if (!bounds_.grown(reach).contains(box.center)) {
        return std::nullopt; // the cheap test first: far from the whole corridor
    }
    const Spot middle = spotOf(box.center, 0, segments_.size());
    if (middle.squared > reach * reach) {
        return std::nullopt;
    }
    // Each corner looks for its spot only near the middle's spot. It is
    // cheaper, and a path that loops back cannot give a corner a spot on
    // its far side.
    const float window = kCornerSearchFactor * reach;
    const auto first = std::ranges::partition_point(segments_, [&](const Segment& s) {
        return s.station + s.length < middle.station - window;
    });
    const auto last = std::ranges::partition_point(
        segments_, [&](const Segment& s) { return s.station <= middle.station + window; });
    std::size_t from = static_cast<std::size_t>(std::distance(segments_.begin(), first));
    std::size_t to = static_cast<std::size_t>(std::distance(segments_.begin(), last));
    // A middle beyond an end of the corridor may have no segment in its
    // window. The end segment then serves, as it reaches on straight.
    from = std::min(from, segments_.size() - 1);
    to = std::max(to, from + 1);

    const std::array<Vec2, 4> corners = boxCorners(box);
    std::array<Spot, 4> spots;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        spots[i] = spotOf(corners[i], from, to);
    }
    return gapToShape(spots);
}

std::optional<float> GapCorridor::gapTo(Vec2 center, float radius) const {
    if (empty() || !isFinite(center) || !std::isfinite(radius)) {
        return std::nullopt;
    }
    const float r = std::max(radius, 0.0F);
    const float reach = kGapCorridorHalfWidth + r;
    if (!bounds_.grown(reach).contains(center)) {
        return std::nullopt;
    }
    const Spot spot = spotOf(center, 0, segments_.size());
    if (spot.squared > reach * reach) {
        return std::nullopt;
    }
    // A circle whose center is inside the corridor reaches r along the
    // path on both sides. One whose center is outside only pokes in: the
    // part inside is a shorter chord of the circle.
    const float outside = std::max(std::abs(spot.lateral) - kGapCorridorHalfWidth, 0.0F);
    const float half = std::sqrt(std::max((r * r) - (outside * outside), 0.0F));
    return gapToStretch(spot.station - half, spot.station + half);
}

CarGrid::CarGrid(const GrowingBox& area)
    : grid_(area.isEmpty() ? GrowingBox{Vec2{}, Vec2{}} : area, kCarGridCellSize) {
}

void CarGrid::update(const Cars& cars) {
    filedAt_.resize(cars.count());
    for (std::size_t i = 0; i < cars.count(); ++i) {
        std::optional<Vec2> now;
        if (cars.active(i) && isFinite(cars.position(i))) {
            now = cars.position(i);
        }
        std::optional<Vec2>& filed = filedAt_[i];
        // A parked car keeps the very same place, bit for bit, while it
        // rests. So exact equality is the right test here.
        const bool same = filed && now && filed->x == now->x && filed->y == now->y;
        if (same || (!filed && !now)) {
            continue;
        }
        if (filed) {
            grid_.forCells(GrowingBox{*filed, *filed}, [i](Cell& cell) { std::erase(cell, i); });
        }
        if (now) {
            grid_.forCells(GrowingBox{*now, *now}, [i](Cell& cell) { cell.push_back(i); });
        }
        filed = now;
    }
}

void CarGrid::carsNear(const GrowingBox& box, std::vector<std::size_t>& found) const {
    grid_.forCells(
        box, [&found](const Cell& cell) { found.insert(found.end(), cell.begin(), cell.end()); });
}

void noteWait(StandingWait& wait, bool standing, const std::optional<Obstacle>& nearest) {
    // "Not within" on purpose: a NaN gap ends the wait.
    if (!standing || !nearest || !(nearest->gap <= kWaitGap)) {
        wait = {};
        return;
    }
    const bool moved = !(lengthOf(sub(nearest->center, wait.obstacleAt)) <= kWaitMoveTolerance);
    if (wait.steps == 0 || moved) {
        wait = {.steps = 0, .obstacleAt = nearest->center}; // a new wait begins
    }
    // The count stops at kBlockedSteps, so it never overflows.
    wait.steps = std::min(wait.steps + 1, kBlockedSteps);
}

} // namespace haganav::core
