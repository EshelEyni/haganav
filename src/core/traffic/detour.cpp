#include "core/traffic/detour.hpp"

#include "core/car.hpp"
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
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();

// The smooth S from 0 to 1 as `t` goes from 0 to 1: 3t^2 - 2t^3. Its slope
// is 0 at both ends, so the moved path leaves and joins the old one with no
// kink. The car can follow it without a sudden turn of the wheel.
float smoothStep(float t) {
    const float u = std::clamp(t, 0.0F, 1.0F);
    return u * u * (3.0F - (2.0F * u));
}

// How long the car takes to steer back in from `offset`.
float fallLength(float offset) {
    return kDetourFallBase + (kDetourFallPerMeter * std::abs(offset));
}

} // namespace

float offsetAt(const OffsetShape& shape, float station) {
    if (station <= shape.start) {
        return shape.startOffset;
    }
    // Each "station < x" test below is only true when the stretch before x
    // has a length, so the divisions never divide by zero.
    if (station < shape.riseEnd) {
        const float t = (station - shape.start) / (shape.riseEnd - shape.start);
        return lerp(shape.startOffset, shape.offset, smoothStep(t));
    }
    if (station <= shape.fallStart) {
        return shape.offset;
    }
    if (station < shape.end) {
        const float t = (station - shape.fallStart) / (shape.end - shape.fallStart);
        return lerp(shape.offset, 0.0F, smoothStep(t));
    }
    return 0.0F;
}

std::vector<PathPoint> offsetPath(std::span<const PathPoint> path, const OffsetShape& shape) {
    if (path.size() < 2) {
        return {};
    }
    const std::vector<float> stations = pathStations(path);
    std::vector<PathPoint> moved(path.begin(), path.end());
    const std::size_t last = path.size() - 1;
    for (std::size_t i = 0; i <= last; ++i) {
        // The path's direction at a point: from the point before it to the
        // point after it. An end point uses itself in place of the missing
        // neighbor.
        const Vec2 direction =
            sub(path[std::min(i + 1, last)].point, path[i > 0 ? i - 1 : 0].point);
        const float length = lengthOf(direction);
        // "Not" on purpose: a NaN length fails this test too.
        if (!(length > 0.0F)) {
            return {};
        }
        const Vec2 left{-direction.y / length, direction.x / length};
        moved[i].point = add(path[i].point, scaled(left, offsetAt(shape, stations[i])));
        if (stations[i] >= shape.start && stations[i] <= shape.end) {
            moved[i].maxSpeed = std::min(moved[i].maxSpeed, kDetourSpeed);
        }
    }
    // Where the path bends, the inside of the bend gets shorter as it moves
    // in. Too far in, a segment turns around, and the moved path folds over.
    for (std::size_t k = 0; k < last; ++k) {
        const Vec2 before = sub(path[k + 1].point, path[k].point);
        const Vec2 after = sub(moved[k + 1].point, moved[k].point);
        if (!(dot(before, after) > 0.0F)) {
            return {};
        }
    }
    return moved;
}

std::optional<PathExtent> extentOnPath(std::span<const PathPoint> path, const TurnedBox& box,
                                       PathRange search) {
    PathExtent extent{.near = kInfinity, .far = -kInfinity, .right = kInfinity, .left = -kInfinity};
    for (const Vec2 corner : boxCorners(box)) {
        const std::optional<PathProjection> spot = closestOnPath(path, corner, search);
        if (!spot) {
            return std::nullopt;
        }
        extent.near = std::min(extent.near, spot->distance);
        extent.far = std::max(extent.far, spot->distance);
        extent.right = std::min(extent.right, spot->lateralError);
        extent.left = std::max(extent.left, spot->lateralError);
    }
    return extent;
}

PathExtent merged(const PathExtent& a, const PathExtent& b) {
    return {.near = std::min(a.near, b.near),
            .far = std::max(a.far, b.far),
            .right = std::min(a.right, b.right),
            .left = std::max(a.left, b.left)};
}

float detourRoom(float offset) {
    return kDetourRoomBase + (kDetourRoomPerMeter * std::abs(offset));
}

std::vector<float> passOffsets(const PathExtent& still, float lateral) {
    // From the path's line to the car's side, plus the gap to keep.
    const float clear = kCarHalfSize.y + kDetourSideGap;
    const float left = still.left + clear;
    const float right = still.right - clear;
    // The car itself first, then left before right. So the stable sort
    // below keeps that order on a tie.
    const bool clearAlready = lateral >= left || lateral <= right;
    std::vector<float> offsets;
    if (clearAlready && lateral != 0.0F && std::abs(lateral) <= kMaxDetourOffset) {
        offsets.push_back(lateral);
    }
    const std::array<float, 4> tries{left, left + kDetourExtraOffset, right,
                                     right - kDetourExtraOffset};
    for (std::size_t k = 0; k < tries.size(); ++k) {
        const float offset = tries[k];
        const bool onItsSide = k < 2 ? offset > 0.0F : offset < 0.0F;
        if (onItsSide && std::abs(offset) <= kMaxDetourOffset) {
            offsets.push_back(offset);
        }
    }
    std::ranges::stable_sort(offsets, {},
                             [lateral](float offset) { return std::abs(offset - lateral); });
    return offsets;
}

OffsetShape passShape(const PathExtent& still, float offset, float along, float lateral) {
    // The stations of the car's center. Its front bumper is half a car
    // ahead of its center, and its rear bumper half a car behind.
    float riseEnd = still.near - kCarHalfSize.x;
    float start = riseEnd - detourRoom(offset - lateral);
    if (offset == lateral) {
        // Nothing to pull out. Even a car with its nose beside `still`
        // may drive on from where it is.
        riseEnd = along;
        start = along;
    }
    const float fallStart = still.far + kCarHalfSize.x + kDetourPastGap;
    return {.start = start,
            .startOffset = lateral,
            .riseEnd = riseEnd,
            .offset = offset,
            .fallStart = fallStart,
            .end = fallStart + fallLength(offset)};
}

OffsetShape rejoinShape(float along, float lateral, float hold) {
    const float fallStart = along + std::max(hold, 0.0F);
    return {.start = along,
            .startOffset = lateral,
            .riseEnd = along,
            .offset = lateral,
            .fallStart = fallStart,
            .end = fallStart + fallLength(lateral)};
}

std::vector<TurnedBox> sweptBoxes(std::span<const PathPoint> path, Vec2 position, float heading,
                                  PathRange search, float distance) {
    std::vector<TurnedBox> boxes{{position, kCarHalfSize, heading}};
    // The wheel's largest angle shrinks as the car speeds up, and the driver
    // never slows below kMinTurnSpeed for a turn. So the car turns no tighter
    // than this.
    const float maxCurvature = std::tan(maxSteerAngle(kMinTurnSpeed)) / kCarWheelbase;
    const int steps = static_cast<int>(std::ceil(distance / kSweepStep));
    for (int step = 0; step < steps; ++step) {
        const std::optional<PathProjection> here = closestOnPath(path, position, search);
        if (!here) {
            break;
        }
        // Pure pursuit, as in pursuitWheelAngle() (driver.cpp): the arc that
        // leaves along the nose and passes through the goal point.
        const Vec2 goal = pointAlongPath(path, here->distance + kMinLookAhead);
        const Vec2 toGoal = sub(goal, position);
        const Vec2 nose{std::cos(heading), std::sin(heading)};
        const float alpha =
            std::atan2((nose.x * toGoal.y) - (nose.y * toGoal.x), dot(nose, toGoal));
        const float curvature =
            std::clamp(2.0F * std::sin(alpha) / kMinLookAhead, -maxCurvature, maxCurvature);
        // Half the turn before the move and half after it: the move then
        // follows the arc's chord, which is close to the arc itself.
        heading += 0.5F * curvature * kSweepStep;
        position = add(position, scaled(Vec2{std::cos(heading), std::sin(heading)}, kSweepStep));
        heading += 0.5F * curvature * kSweepStep;
        boxes.push_back({position, kCarHalfSize, heading});
        // The next spot is near this one.
        search = {.from = here->distance - kSweepStep, .to = here->distance + (2.0F * kSweepStep)};
    }
    return boxes;
}

} // namespace haganav::core
