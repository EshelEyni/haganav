#include "core/police/chase_way.hpp"

#include "core/map/mesh_helpers.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace haganav::core {

namespace {

// Points closer than this are one point.
constexpr float kMinStep = 0.01F; // meters

// The angle from one direction to another, in radians, from -pi to pi.
// Positive to the left. The cross product with `from` is the same as the dot
// product with the direction to its left.
float angleBetween(Vec2 from, Vec2 to) {
    return std::atan2(dot(leftOf(from), to), dot(from, to));
}

// The speed for the turn at one spot of the way.
float turnSpeedAt(const ChaseWay& way, float station) {
    const Vec2 spot = way.at(station);
    const Vec2 before = sub(spot, way.at(station - kTurnReach));
    const Vec2 after = sub(way.at(station + kTurnReach), spot);
    const float turn = std::abs(angleBetween(before, after));
    if (turn < kStraightTurn) {
        return kCarTopSpeed;
    }
    const float radius = kTurnReach / turn;
    return std::clamp(std::sqrt(kChaseLateral * radius), kChaseMinTurnSpeed, kCarTopSpeed);
}

} // namespace

ChaseWay::ChaseWay(std::span<const Vec2> points) {
    if (!std::ranges::all_of(points, isFinite)) {
        return;
    }
    float length = 0.0F;
    for (const Vec2 p : points) {
        if (!points_.empty()) {
            const float step = lengthOf(sub(p, points_.back()));
            if (step < kMinStep) {
                continue;
            }
            length += step;
        }
        points_.push_back(p);
        stations_.push_back(length);
    }
    if (length > kMaxWayLength) {
        points_.clear();
        stations_.clear();
        return;
    }
    if (points_.size() < 2) {
        return;
    }
    // A spot past the end can still have a corner in the meters before it.
    // The station comes from the spot's number, and not from adding up steps.
    // So speedCap() gets exactly the same stations.
    for (std::size_t spot = 0;; ++spot) {
        const float station = static_cast<float>(spot) * kTurnSpotStep;
        if (station >= length + kTurnReach) {
            break;
        }
        turnSpeeds_.push_back(turnSpeedAt(*this, station));
    }
}

Vec2 ChaseWay::at(float station) const {
    if (points_.size() < 2) {
        return points_.empty() ? Vec2{} : points_.front();
    }
    // The first point past `station` ends the piece we want. The search leaves
    // out both end points. So there is always a piece, and the first and the
    // last one also take the stations past the ends.
    const auto end = std::upper_bound(stations_.begin() + 1, stations_.end() - 1, station);
    const auto i = static_cast<std::size_t>(end - stations_.begin());
    const float share = (station - stations_[i - 1]) / (stations_[i] - stations_[i - 1]);
    return lerp(points_[i - 1], points_[i], share);
}

std::optional<WayPlace> ChaseWay::project(Vec2 place) const {
    if (points_.empty() || !isFinite(place)) {
        return std::nullopt;
    }
    if (points_.size() == 1) {
        return WayPlace{.station = 0.0F, .distance = lengthOf(sub(place, points_.front()))};
    }
    // First the closest piece, without the lines past the two ends.
    std::size_t piece = 1; // it ends at this point
    float closest = std::numeric_limits<float>::infinity();
    for (std::size_t i = 1; i < points_.size(); ++i) {
        const Vec2 step = sub(points_[i], points_[i - 1]);
        const Vec2 toPlace = sub(place, points_[i - 1]);
        const float share = std::clamp(dot(toPlace, step) / dot(step, step), 0.0F, 1.0F);
        const float distance = lengthOf(sub(toPlace, scaled(step, share)));
        // "Less than", not "less or equal": the earlier piece wins a tie.
        if (distance < closest) {
            closest = distance;
            piece = i;
        }
    }
    // Then the place on it. The first and the last piece go on straight.
    constexpr float kEndless = std::numeric_limits<float>::infinity();
    const Vec2 direction = unit(sub(points_[piece], points_[piece - 1]));
    const float along = dot(sub(place, points_[piece - 1]), direction);
    const float lowest = piece == 1 ? -kEndless : 0.0F;
    const float highest =
        piece + 1 == points_.size() ? kEndless : stations_[piece] - stations_[piece - 1];
    const float station = stations_[piece - 1] + std::clamp(along, lowest, highest);
    return WayPlace{.station = station, .distance = lengthOf(sub(place, at(station)))};
}

float speedCap(const ChaseWay& way, float station) {
    const std::span<const float> speeds = way.turnSpeeds();
    if (speeds.empty() || !std::isfinite(station)) {
        return 0.0F;
    }
    // Start at the last spot behind the car. The clamp also keeps a wild
    // station from giving a number that std::size_t cannot hold.
    const float behind = std::floor(station / kTurnSpotStep);
    const auto first =
        static_cast<std::size_t>(std::clamp(behind, 0.0F, static_cast<float>(speeds.size())));
    float cap = kCarTopSpeed;
    for (std::size_t spot = first; spot < speeds.size(); ++spot) {
        const float ahead = (static_cast<float>(spot) * kTurnSpotStep) - station;
        if (ahead > kTurnLookAhead) {
            break;
        }
        // The highest speed from which the car can still brake down to the
        // turn's speed. It comes from the physics rule v^2 = u^2 + 2 * a * d.
        const float room = std::max(ahead - kChaseBrakeMargin, 0.0F);
        cap = std::min(cap, std::sqrt((speeds[spot] * speeds[spot]) + (2.0F * kChaseBrake * room)));
    }
    return cap;
}

float stopShortCap(float distance) {
    // Written as "not at least", so NaN stops the car too.
    if (!(distance >= kStopShort + kStopShortSlack)) {
        return 0.0F;
    }
    return std::min(kCarTopSpeed, std::sqrt(2.0F * kStopShortBrake * (distance - kStopShort)));
}

Vec2 steeringPoint(const ChaseWay& way, float station, float speed) {
    return way.at(station + std::clamp(kChaseLookAheadBase + (kChaseLookAheadPerSpeed * speed),
                                       kChaseMinLookAhead, kChaseMaxLookAhead));
}

float steerAlong(const ChaseWay& way, float station, Vec2 position, const CarMotion& motion) {
    if (way.points().empty() || !std::isfinite(station) || !isFinite(position) ||
        !isFinite(motion.velocity) || !std::isfinite(motion.heading)) {
        return 0.0F;
    }
    const float speed = forwardSpeed(motion.velocity, motion.heading);
    const Vec2 toGoal = sub(steeringPoint(way, station, speed), position);
    const Vec2 nose{std::cos(motion.heading), std::sin(motion.heading)};
    const float ahead = dot(toGoal, nose);
    const float left = dot(toGoal, leftOf(nose));
    if (ahead < 0.0F) {
        return left >= 0.0F ? -1.0F : 1.0F;
    }
    const float distance = lengthOf(toGoal);
    if (!(distance > 0.0F)) {
        return 0.0F; // the car stands on the point
    }
    // The arc that leaves the car along its nose and goes through the point has
    // a curvature of 2 * sin(angle) / distance, and sin(angle) is
    // left / distance. The car's own curvature is tan(wheel angle) / wheelbase
    // (see stepCarMotion()). So this wheel angle drives that arc.
    const float wheelAngle = std::atan(2.0F * kCarWheelbase * left / (distance * distance));
    // Angles grow to the left, but steer +1 is right. So the sign flips.
    return std::clamp(-wheelAngle / maxSteerAngle(speed), -1.0F, 1.0F);
}

bool straightIsFree(const CollisionMap& solids, Vec2 from, Vec2 to) {
    // One long box is the whole strip. overlapsBox() calls a box with a value
    // that is not finite "not free", so broken points need no test here.
    const Vec2 way = sub(to, from);
    const TurnedBox strip{
        .center = lerp(from, to, 0.5F),
        .halfSize = {lengthOf(way) / 2.0F, kCarHalfSize.y},
        .heading = std::atan2(way.y, way.x),
    };
    return !solids.overlapsBox(strip, SolidFilter::CarBlockers);
}

} // namespace haganav::core
