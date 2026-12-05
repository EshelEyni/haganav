#include "core/cars.hpp"

#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

namespace haganav::core {

namespace {

// The radius of the circle around a car: the distance from its center to a
// corner. Every point of the car lies inside it, however the car turns.
// It is a function, not a constant, because std::hypot() cannot run while
// the code compiles.
float carReach() {
    return std::hypot(kCarHalfSize.x, kCarHalfSize.y);
}

} // namespace

std::array<Vec2, 2> exitSpots(const TurnedBox& car, float clearance) {
    // Two unit vectors in the car's frame: one along its nose, one out of
    // its left side. The left one is the forward one turned a quarter turn
    // counter-clockwise.
    const Vec2 forward{std::cos(car.heading), std::sin(car.heading)};
    const Vec2 left{-forward.y, forward.x};
    // From the center: up to the front seats, then out past the side.
    const float out = car.halfSize.y + clearance + kExitGap;
    const Vec2 seat{car.center.x + (forward.x * kFrontSeatForward),
                    car.center.y + (forward.y * kFrontSeatForward)};
    return {{
        {seat.x + (left.x * out), seat.y + (left.y * out)}, // the driver's side
        {seat.x - (left.x * out), seat.y - (left.y * out)}, // the other side
    }};
}

bool carFasterThanTopSpeed(Vec2 from, Vec2 to) {
    const float distance = std::hypot(to.x - from.x, to.y - from.y);
    const float limit = (kCarTopSpeed + kCarSpeedTolerance) * static_cast<float>(kSimStepSeconds);
    // Written as "not within the limit" on purpose. Every compare with NaN
    // is false, so a NaN distance counts as too fast.
    return !(distance <= limit);
}

void Cars::add(PhysicsWorld& physics, std::span<const ParkedCar> parked) {
    cars_.reserve(cars_.size() + parked.size());
    for (const ParkedCar& p : parked) {
        Car car;
        car.body = physics.addCarBody(p.center, p.heading, kCarHalfSize, kCarDensity, false);
        // A bad number in the map gives no body. Then setSafetyFactor() says
        // no and the position below is NaN, which the invariants report.
        physics.setSafetyFactor(car.body, kCarSafetyFactor);
        // A bullet is also swept against moving bodies, such as a person. So
        // a car at top speed stops at a person's side (see
        // kCarOverlapTolerance). Box2D sweeps only a car that moves fast
        // enough (see kCarSafetyFactor), so a parked or slow car costs
        // nothing extra.
        physics.setBullet(car.body, true);
        car.look = p.look;
        car.position = physics.position(car.body);
        car.previousPosition = car.position;
        car.heading = physics.heading(car.body);
        car.previousHeading = car.heading;
        if (physics.owns(car.body)) {
            byBody_.emplace(car.body.index1, cars_.size());
        }
        cars_.push_back(car);
    }
}

std::optional<std::size_t> Cars::indexOf(b2BodyId body) const {
    const auto found = byBody_.find(body.index1);
    if (found == byBody_.end()) {
        return std::nullopt;
    }
    // Box2D reuses the number of a destroyed body. The generation tells an
    // old body from a new one with the same number.
    if (cars_[found->second].body.generation != body.generation) {
        return std::nullopt;
    }
    return found->second;
}

bool Cars::moved(std::size_t i) const {
    const Car& car = cars_.at(i);
    // Exact != is right here. A car that Box2D did not move keeps the very
    // same numbers, because nothing wrote to them.
    return car.placed || car.position.x != car.previousPosition.x ||
           car.position.y != car.previousPosition.y || car.heading != car.previousHeading;
}

void Cars::beforeStep(PhysicsWorld& physics, float dt, std::optional<Driver> driver) {
    // Copying a few numbers for every car is cheap, even for thousands.
    for (Car& car : cars_) {
        car.previousPosition = car.position;
        car.previousHeading = car.heading;
        car.placed = false;
    }
    // One car's motion for this step. A small local function, so the parked
    // cars and the driven car share the same code.
    const auto drive = [&physics, dt](Car& car, DriveInput input, bool hasDriver) {
        const CarMotion now{.velocity = physics.velocity(car.body),
                            .heading = car.heading,
                            .turnRate = physics.angularVelocity(car.body),
                            .rearSlip = car.rearSlip};
        const CarMotion next = stepCarMotion(now, input, hasDriver, dt);
        car.rearSlip = next.rearSlip;
        // A velocity that is not zero wakes a sleeping body. So the gas pedal
        // wakes a driven car that fell asleep at rest.
        physics.setVelocity(car.body, next.velocity);
        physics.setAngularVelocity(car.body, next.turnRate);
    };
    // A bad index means nobody drives. World::checkInvariants() reports it.
    if (driver && driver->car >= cars_.size()) {
        driver.reset();
    }
    for (const std::size_t i : awake_) {
        if (!driver || i != driver->car) {
            // No driver, so the pedals and the wheel stay at rest.
            drive(cars_[i], DriveInput{}, false);
        }
    }
    if (driver) {
        drive(cars_[driver->car], driver->input, true);
    }
}

void Cars::afterStep(const PhysicsWorld& physics) {
    awake_.clear();
    for (const BodyMove& move : physics.movedBodies()) {
        const std::optional<std::size_t> i = indexOf(move.body);
        if (!i) {
            continue; // the player or the crate
        }
        Car& car = cars_[*i];
        car.position = move.position;
        car.heading = move.heading;
        if (!move.fellAsleep) {
            awake_.push_back(*i);
        }
    }
}

void Cars::place(PhysicsWorld& physics, std::size_t i, Vec2 at, float heading, Vec2 velocity) {
    Car& car = cars_.at(i);
    physics.teleport(car.body, at, heading);
    // A velocity that is not zero wakes the body.
    physics.setVelocity(car.body, velocity);
    car.position = physics.position(car.body);
    car.previousPosition = car.position;
    car.heading = physics.heading(car.body);
    car.previousHeading = car.heading;
    car.rearSlip = 0.0F; // a placed car starts with its tires gripping
    car.placed = true;
    if (physics.awake(car.body) && std::ranges::find(awake_, i) == awake_.end()) {
        awake_.push_back(i);
    }
}

void Cars::addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const {
    for (const std::size_t i : awake_) {
        const Car& car = cars_[i];
        // A turning car's corners move faster than its center: by the turn
        // rate times their distance from the center. Add that, so a spinning
        // car's push is never missed.
        const Vec2 v = physics.velocity(car.body);
        const float spin = std::abs(physics.angularVelocity(car.body)) * carReach();
        bodies.push_back(MovingBody{car.position, carReach(), std::hypot(v.x, v.y) + spin});
    }
}

bool Cars::touches(Vec2 center, float radius) const {
    const float reach = radius + carReach();
    return std::ranges::any_of(cars_, [center, radius, reach](const Car& car) {
        // A cheap test first: a circle that misses the circle around the car
        // cannot touch the car. Most cars are far away, so this skips them.
        // A NaN distance fails ">", so it goes on to the exact test, which
        // calls it touching.
        const float dx = center.x - car.position.x;
        const float dy = center.y - car.position.y;
        if ((dx * dx) + (dy * dy) > reach * reach) {
            return false;
        }
        return circleTouchesBox(center, radius, TurnedBox{car.position, kCarHalfSize, car.heading});
    });
}

float Cars::overlapDepth(Vec2 center, float radius) const {
    if (!isFinite(center) || !std::isfinite(radius)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    float deepest = 0.0F;
    const float reach = radius + carReach();
    for (const Car& car : cars_) {
        // The cheap circle test first, as in touches(). "Not within" also
        // skips a car whose place is NaN.
        const float dx = center.x - car.position.x;
        const float dy = center.y - car.position.y;
        if (!((dx * dx) + (dy * dy) <= reach * reach)) {
            continue;
        }
        // The signed distance is negative when the center is inside the box.
        // Then the circle reaches in by its radius and more.
        const float depth =
            radius -
            signedDistanceToBox(center, TurnedBox{car.position, kCarHalfSize, car.heading});
        // A car with a NaN heading gives a NaN depth. Skip it, as the header
        // says. checkCars() reports that car.
        if (std::isnan(depth)) {
            continue;
        }
        deepest = std::max(deepest, depth);
    }
    return deepest;
}

std::optional<std::size_t> Cars::nearest(Vec2 point, float range) const {
    std::optional<std::size_t> best;
    float bestDistance = 0.0F;
    const float reach = range + carReach();
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& car = cars_[i];
        // The cheap circle test first, as in touches(). "Not within" also
        // skips a NaN distance, so a broken point finds no car.
        const float dx = point.x - car.position.x;
        const float dy = point.y - car.position.y;
        if (!((dx * dx) + (dy * dy) <= reach * reach)) {
            continue;
        }
        const float distance =
            distanceToBox(point, TurnedBox{car.position, kCarHalfSize, car.heading});
        // Every compare with NaN is false, so a broken car is never in
        // range. A later car must be strictly closer to win, so a tie keeps
        // the lower index.
        if (distance <= range && (!best || distance < bestDistance)) {
            best = i;
            bestDistance = distance;
        }
    }
    return best;
}

Vec2 Cars::velocity(const PhysicsWorld& physics, std::size_t i) const {
    return physics.velocity(cars_.at(i).body);
}

float Cars::speed(const PhysicsWorld& physics, std::size_t i) const {
    const Vec2 v = velocity(physics, i);
    return std::hypot(v.x, v.y);
}

Vec2 Cars::limitApproach(Vec2 center, float radius, Vec2 velocity, float dt) const {
    if (!(dt > 0.0F)) {
        return velocity; // no time, no move: nothing to stop
    }
    // A car farther than this cannot be reached in this step.
    const float reach = radius + (std::hypot(velocity.x, velocity.y) * dt) + carReach();
    for (const Car& car : cars_) {
        const float dx = center.x - car.position.x;
        const float dy = center.y - car.position.y;
        // "Not within" also skips a NaN distance: there is nothing to stop.
        if (!((dx * dx) + (dy * dy) <= reach * reach)) {
            continue;
        }
        const Vec2 nearest =
            nearestOnBox(center, TurnedBox{car.position, kCarHalfSize, car.heading});
        const Vec2 away{center.x - nearest.x, center.y - nearest.y};
        const float distance = std::hypot(away.x, away.y);
        if (!(distance > 0.0F)) {
            continue; // the center is inside the car: Box2D pushes it out
        }
        // A unit vector that points from the car to the circle.
        const Vec2 out{away.x / distance, away.y / distance};
        // How fast the circle heads into the car, and how fast it may: just
        // fast enough to close the gap in this step, and no more.
        const float inward = -((velocity.x * out.x) + (velocity.y * out.y));
        const float allowed = std::max(distance - radius, 0.0F) / dt;
        if (inward > allowed) {
            const float cut = inward - allowed;
            velocity = {velocity.x + (out.x * cut), velocity.y + (out.y * cut)};
        }
    }
    return velocity;
}

} // namespace haganav::core
