#include "core/people/car_awareness.hpp"

#include "core/collision_map.hpp"    // boxCorners, circleTouchesBox, nearestOnBox
#include "core/map/mesh_helpers.hpp" // add, sub, scaled, dot, lengthOf, unit, leftOf
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// A speed along an axis this small counts as no speed: the shadow on that
// axis stands still. Dividing by it would give a huge, useless time.
constexpr float kStillSpeed = 1.0e-6F; // meters per second

// The shadow of a box on an axis: the lowest and highest point of its
// corners, measured along the axis.
struct Shadow {
    float min = 0.0F;
    float max = 0.0F;
};

Shadow shadowAlong(const std::array<Vec2, 4>& corners, Vec2 axis) {
    Shadow shadow{.min = std::numeric_limits<float>::infinity(),
                  .max = -std::numeric_limits<float>::infinity()};
    for (const Vec2 corner : corners) {
        const float along = dot(corner, axis);
        shadow.min = std::min(shadow.min, along);
        shadow.max = std::max(shadow.max, along);
    }
    return shadow;
}

bool boxIsFinite(const TurnedBox& box) {
    return isFinite(box.center) && isFinite(box.halfSize) && std::isfinite(box.heading);
}

bool fasterThan(Vec2 velocity, float speed) {
    // "Not slower" is not the same: a NaN speed is never faster.
    return lengthOf(velocity) > speed;
}

} // namespace

std::optional<TurnedBox> crossingStrip(const WalkLink& link) {
    if (link.points.size() < 2) {
        return std::nullopt;
    }
    // A crossing link is straight, so its two ends are enough.
    const Vec2 from = link.points.front();
    const Vec2 to = link.points.back();
    const Vec2 along = sub(to, from);
    return TurnedBox{.center = lerp(from, to, 0.5F),
                     .halfSize = {lengthOf(along) / 2.0F, kCrossingStripWidth / 2.0F},
                     .heading = std::atan2(along.y, along.x)};
}

bool boxReachesBox(const TurnedBox& moving, Vec2 velocity, const TurnedBox& still, float seconds) {
    if (!boxIsFinite(moving) || !boxIsFinite(still) || !isFinite(velocity) ||
        !std::isfinite(seconds)) {
        return true;
    }
    // No time back into the past: a box that touches now touches at 0 s,
    // whether it moves or not.
    seconds = std::max(seconds, 0.0F);
    // The separating axis test, as in boxTouchesBox(): two boxes miss each
    // other exactly when their shadows leave a gap on one of four axes.
    // Here one box moves. On each axis its shadow slides at a steady speed,
    // so the shadows overlap during one stretch of time. The boxes touch
    // when all four stretches overlap: from the latest start to the
    // earliest end.
    const std::array<Vec2, 4> movingCorners = boxCorners(moving);
    const std::array<Vec2, 4> stillCorners = boxCorners(still);
    const std::array<Vec2, 4> axes{{
        {std::cos(moving.heading), std::sin(moving.heading)},
        {-std::sin(moving.heading), std::cos(moving.heading)},
        {std::cos(still.heading), std::sin(still.heading)},
        {-std::sin(still.heading), std::cos(still.heading)},
    }};
    float start = 0.0F;
    float end = seconds;
    for (const Vec2 axis : axes) {
        const Shadow a = shadowAlong(movingCorners, axis);
        const Shadow b = shadowAlong(stillCorners, axis);
        const float speed = dot(velocity, axis);
        if (!(std::abs(speed) > kStillSpeed)) {
            // The shadow stands still on this axis. A gap now stays a gap.
            if (a.max < b.min || b.max < a.min) {
                return false;
            }
            continue;
        }
        // After t seconds the moving shadow runs from a.min + speed * t to
        // a.max + speed * t. It overlaps b from the moment its leading end
        // reaches b until its trailing end leaves b.
        float from = (b.min - a.max) / speed;
        float to = (b.max - a.min) / speed;
        if (from > to) {
            std::swap(from, to); // the shadow slides the other way
        }
        start = std::max(start, from);
        end = std::min(end, to);
        if (start > end) {
            return false;
        }
    }
    return true;
}

bool carComing(std::span<const CarView> cars, const TurnedBox& strip) {
    return std::ranges::any_of(cars, [&strip](const CarView& car) {
        return fasterThan(car.velocity, kComingCarSpeed) &&
               boxReachesBox(car.box, car.velocity, strip, kCrossingLookAhead);
    });
}

float sweptHalfWidth(const CarView& car) {
    // Measure the box across the way it moves. Its long side counts by how
    // much the car moves sideways, and its short side by how much it moves
    // along its nose.
    const Vec2 way = unit(car.velocity);
    const Vec2 nose{std::cos(car.box.heading), std::sin(car.box.heading)};
    const float alongNose = std::abs(dot(way, nose));
    const float sideways = std::abs(dot(way, leftOf(nose)));
    return (car.box.halfSize.x * sideways) + (car.box.halfSize.y * alongNose);
}

std::vector<ThreatSource> threatSources(std::span<const CarView> cars,
                                        std::optional<Threat> player) {
    std::vector<ThreatSource> sources;
    for (const CarView& car : cars) {
        if (fasterThan(car.velocity, kCarThreatSpeed)) {
            sources.push_back({.threat = {.position = car.box.center,
                                          .velocity = car.velocity,
                                          .radius = sweptHalfWidth(car)},
                               .range = kCarThreatRange});
        }
    }
    if (player && fasterThan(player->velocity, kPlayerThreatSpeed)) {
        sources.push_back({.threat = *player, .range = kPlayerThreatRange});
    }
    return sources;
}

void threatsNear(std::span<const ThreatSource> sources, Vec2 position, std::vector<Threat>& out) {
    out.clear();
    for (const ThreatSource& source : sources) {
        // Squared distances need no square root, and rank the same way.
        const Vec2 apart = sub(source.threat.position, position);
        if (dot(apart, apart) <= source.range * source.range) {
            out.push_back(source.threat);
        }
    }
}

std::optional<float> hitSpeed(const CarView& car, Vec2 person, Vec2 personVelocity, float radius) {
    // circleTouchesBox() calls a broken value touching. Then no way out of
    // the car can be found below, and the speed is 0: no knock.
    if (!circleTouchesBox(person, radius + kKnockTouchMargin, car.box)) {
        return std::nullopt;
    }
    // The way from the car to the person: from the car's nearest point. If
    // the person's center is inside the box, from the car's center.
    const Vec2 nearest = nearestOnBox(person, car.box);
    Vec2 out = sub(person, nearest);
    if (!(lengthOf(out) > 0.0F)) {
        out = sub(person, car.box.center);
    }
    const float length = lengthOf(out);
    if (!(length > 0.0F)) {
        return 0.0F; // right on the car's center: no way to push
    }
    out = scaled(out, 1.0F / length);
    // The velocity of the car's nearest point. A turning car's points move
    // faster than its center: the turn rate times their distance from it,
    // a quarter turn ahead of the arm from the center.
    const Vec2 arm = sub(nearest, car.box.center);
    const Vec2 point = add(car.velocity, {-car.turnRate * arm.y, car.turnRate * arm.x});
    const float carToward = dot(point, out);
    // A person who moves away softens the hit. One who moves toward the car
    // adds nothing: std::max() keeps that part at 0.
    const float personAway = std::max(dot(personVelocity, out), 0.0F);
    return carToward - personAway;
}

std::optional<CarHit> hardestHit(std::span<const CarView> cars, Vec2 person, Vec2 personVelocity,
                                 float radius) {
    std::optional<CarHit> hardest;
    for (const CarView& car : cars) {
        // A cheap test first: a car whose center is farther away than its
        // corners, plus the touch circle, cannot touch the person.
        const float reach = lengthOf(car.box.halfSize) + radius + kKnockTouchMargin;
        const Vec2 apart = sub(car.box.center, person);
        if (dot(apart, apart) > reach * reach) {
            continue;
        }
        const std::optional<float> speed = hitSpeed(car, person, personVelocity, radius);
        // The speed to beat: the hardest hit so far, or kKnockSpeed. A NaN
        // speed beats nothing, so it is never a hit.
        if (speed && *speed > (hardest ? hardest->speed : kKnockSpeed)) {
            hardest = CarHit{.speed = *speed, .byAiCar = car.aiDriver};
        }
    }
    return hardest;
}

} // namespace haganav::core
