#include "core/cars.hpp"

#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

namespace {

// The radius of the circle around a car: the distance from its center to a
// corner. Every point of the car lies inside it, however the car turns.
// It is a function, not a constant, because std::hypot() cannot run while
// the code compiles.
float carReach() {
    return std::hypot(kCarHalfSize.x, kCarHalfSize.y);
}

// Gives a new car body the sweep settings that every car shares, so a fast
// car stops at a wall or a person instead of sinking in.
void makeCarSafe(PhysicsWorld& physics, b2BodyId body) {
    // A bad number in the map gives no body. Then setSafetyFactor() says
    // no and the car's position is NaN, which the invariants report.
    physics.setSafetyFactor(body, kCarSafetyFactor);
    // A bullet is also swept against moving bodies, such as a person. So
    // a car at top speed stops at a person's side (see
    // kCarOverlapTolerance). Box2D sweeps only a car that moves fast
    // enough (see kCarSafetyFactor), so a parked or slow car costs
    // nothing extra. Box2D keeps both settings while a body is off.
    physics.setBullet(body, true);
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
        makeCarSafe(physics, car.body);
        car.look = p.look;
        keep(physics, car);
    }
}

void Cars::addTrafficPool(PhysicsWorld& physics, std::size_t count, Vec2 restSpot) {
    cars_.reserve(cars_.size() + count);
    for (std::size_t n = 0; n < count; ++n) {
        Car car;
        // The body starts turned off, so all the slots can wait on the same
        // spot without touching each other or anything else.
        car.body = physics.addCarBody(restSpot, 0.0F, kCarHalfSize, kCarDensity, BodyStart::Off);
        makeCarSafe(physics, car.body);
        car.traffic = true;
        car.active = false;
        traffic_.push_back(cars_.size());
        keep(physics, car);
    }
}

void Cars::keep(const PhysicsWorld& physics, Car car) {
    car.position = physics.position(car.body);
    car.previousPosition = car.position;
    car.heading = physics.heading(car.body);
    car.previousHeading = car.heading;
    if (physics.owns(car.body)) {
        byBody_.emplace(car.body.index1, cars_.size());
    }
    cars_.push_back(car);
}

void Cars::activate(PhysicsWorld& physics, std::size_t i, Vec2 at, float heading,
                    std::uint32_t look) {
    Car& car = cars_.at(i);
    if (!car.traffic) {
        return; // a parked car is always on
    }
    car.active = true;
    car.look = look;
    // Move the body first, then turn it on, as World::standPlayer() does.
    // So the body never shows up in the physics world at its old spot.
    // place() then stops it and sets the rest.
    physics.teleport(car.body, at, heading);
    physics.setEnabled(car.body, true);
    place(physics, i, at, heading, {});
}

void Cars::deactivate(PhysicsWorld& physics, std::size_t i) {
    Car& car = cars_.at(i);
    if (!car.traffic) {
        return; // a parked car is always on
    }
    // Turning the body off stops it too. Box2D keeps no speed for a body
    // that is off, and a body turned on again starts from rest.
    physics.setEnabled(car.body, false);
    car.active = false;
    car.rearSlip = 0.0F;
    // Box2D no longer moves the body, so it is not awake any more.
    std::erase(awake_, i);
}

std::optional<std::string_view> Cars::bodyProblem(const PhysicsWorld& physics,
                                                  std::size_t i) const {
    const Car& car = cars_.at(i);
    const bool on = physics.enabled(car.body);
    if (car.active && !on) {
        return "is active, but its body is turned off";
    }
    if (!car.active && on) {
        return "is inactive, but its body is turned on";
    }
    return std::nullopt;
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

void Cars::beforeStep(PhysicsWorld& physics, float dt, std::span<const Driver> drivers) {
    // Copying a few numbers for every car is cheap, even for thousands.
    for (Car& car : cars_) {
        car.previousPosition = car.position;
        car.previousHeading = car.heading;
        car.placed = false;
        car.driven = false;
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
    // Each car's motion depends only on that car, so the order of the cars
    // does not change the result.
    for (const Driver& driver : drivers) {
        // A bad index means nobody drives that car. For the player's car,
        // World::checkInvariants() reports it.
        if (driver.car >= cars_.size()) {
            continue;
        }
        Car& car = cars_[driver.car];
        // An inactive car is out of the world, so it cannot drive. A car
        // already driven in this step keeps its first driver's input.
        if (!car.active || car.driven) {
            continue;
        }
        car.driven = true;
        drive(car, driver.input, true);
    }
    for (const std::size_t i : awake_) {
        if (!cars_[i].driven) {
            // No driver, so the pedals and the wheel stay at rest.
            drive(cars_[i], DriveInput{}, false);
        }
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
        // Box2D never moves a body that is off. This guard keeps an inactive
        // car out of awake_ all the same, so addPushers() never sees one.
        if (!car.active) {
            continue;
        }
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
        if (!car.active) {
            continue; // never in awake_ (see afterStep()), but cheap to check
        }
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
        // calls it touching. An inactive car is out of the world, so
        // nothing touches it.
        const float dx = center.x - car.position.x;
        const float dy = center.y - car.position.y;
        if ((dx * dx) + (dy * dy) > reach * reach || !car.active) {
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
        // skips a car whose place is NaN. An inactive car is out of the
        // world, so it cannot sink into anyone.
        const float dx = center.x - car.position.x;
        const float dy = center.y - car.position.y;
        if (!((dx * dx) + (dy * dy) <= reach * reach) || !car.active) {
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

std::vector<float> Cars::overlapDepths(std::span<const Vec2> centers, float radius) const {
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    std::vector<float> depths(centers.size(), 0.0F);
    if (!std::isfinite(radius)) {
        std::ranges::fill(depths, kNaN);
        return depths;
    }
    // The box around every circle, grown by how far a car's center can be
    // from a circle it touches. A car whose center is outside this box
    // touches none of them. A circle that is not finite gets NaN, as in
    // overlapDepth(), and stays out of the box.
    const float reach = radius + carReach();
    constexpr float kInf = std::numeric_limits<float>::infinity();
    Vec2 low{kInf, kInf};
    Vec2 high{-kInf, -kInf};
    for (std::size_t k = 0; k < centers.size(); ++k) {
        if (!isFinite(centers[k])) {
            depths[k] = kNaN;
            continue;
        }
        low = {std::min(low.x, centers[k].x - reach), std::min(low.y, centers[k].y - reach)};
        high = {std::max(high.x, centers[k].x + reach), std::max(high.y, centers[k].y + reach)};
    }
    for (const Car& car : cars_) {
        // "Not inside" also skips a car whose place is NaN, as
        // overlapDepth() does. With no finite circle, the box is empty, so
        // every car is skipped here.
        const Vec2 p = car.position;
        const bool inBox = p.x >= low.x && p.x <= high.x && p.y >= low.y && p.y <= high.y;
        if (!car.active || !inBox) {
            continue;
        }
        for (std::size_t k = 0; k < centers.size(); ++k) {
            // The same tests as in overlapDepth(), one circle at a time.
            const float dx = centers[k].x - p.x;
            const float dy = centers[k].y - p.y;
            if (std::isnan(depths[k]) || !((dx * dx) + (dy * dy) <= reach * reach)) {
                continue;
            }
            const float depth =
                radius - signedDistanceToBox(centers[k], TurnedBox{p, kCarHalfSize, car.heading});
            if (!std::isnan(depth)) {
                depths[k] = std::max(depths[k], depth);
            }
        }
    }
    return depths;
}

std::optional<std::size_t> Cars::nearest(Vec2 point, float range, Find find) const {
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
        if (!car.active || (find == Find::NoAiDriver && car.traffic)) {
            continue; // out of the world, or an AI drives it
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
        // An inactive car is out of the world, so it stops nobody.
        if (!((dx * dx) + (dy * dy) <= reach * reach) || !car.active) {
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
