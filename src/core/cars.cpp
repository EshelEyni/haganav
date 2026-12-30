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
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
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

// A speed into a car this small needs no cut, in meters per second. After
// a cut, rounding can leave a tiny speed into the car. Without this slack,
// the velocity after a cut would not count as allowed, and a circle that
// only slides along one car would stop.
constexpr float kApproachSlack = 0.001F;

// Two stops whose directions are closer to parallel than this have no
// useful corner (see closestAllowed()). It is the sine of the angle
// between them: 0.001 is about 0.06 degrees.
constexpr float kParallelStops = 0.001F;

// A circle that stands still this close to a car leans on it, in meters
// (see findLeaners()). So does one this close to a circle that leans.
// Box2D lets two shapes in contact rest up to its "linear slop" apart:
// 5 mm. Twice that catches every touch, with room for rounding.
constexpr float kLeanMargin = 0.01F;

// How far from a circle's center a car's center can be, and the car still
// be in the circle's way in this step.
float approachReach(float radius, Vec2 velocity, float dt) {
    return radius + (std::hypot(velocity.x, velocity.y) * dt) + carReach();
}

// True if `b` is within `reach` of `a`. "Not within" on purpose: a NaN
// distance is never within, so a broken place stops nothing.
bool within(Vec2 a, Vec2 b, float reach) {
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    return (dx * dx) + (dy * dy) <= reach * reach;
}

// One thing a circle must not run into: a car or a solid. It limits only
// the part of the velocity that heads into the thing.
struct Stop {
    Vec2 out;             // a unit vector that points from the thing to the circle
    float allowed = 0.0F; // the most speed toward the thing, in meters per second
};

// How fast `velocity` heads into the thing behind `stop`, in meters per
// second. Below 0 when it heads away.
float inwardSpeed(Vec2 velocity, const Stop& stop) {
    return -((velocity.x * stop.out.x) + (velocity.y * stop.out.y));
}

// True if `velocity` heads into no stop faster than that stop allows.
// A NaN velocity fails the compare, so it never counts as allowed.
bool obeysAll(Vec2 velocity, std::span<const Stop> stops) {
    return std::ranges::all_of(stops, [velocity](const Stop& stop) {
        return inwardSpeed(velocity, stop) <= stop.allowed + kApproachSlack;
    });
}

// The velocity closest to `wanted` that obeys every stop.
//
// Think of every velocity as a point on a flat sheet. Each stop draws a
// straight line on it: the velocities that head into its thing at exactly
// the allowed speed. One side of the line is allowed. Together the allowed
// sides make a shape with straight edges and no dents (a "convex" shape).
// Standing still is always inside it, because every stop allows at least
// 0 m/s. The point of such a shape closest to `wanted` is one of these:
// - `wanted` itself, if it is inside;
// - the point of one line closest to `wanted` (on an edge of the shape);
// - a corner, where two lines cross.
// So try them all, and keep the closest one that obeys every stop. There
// are only a few stops (the cars and solids next to the circle), so this
// is quick.
//
// A plain cut for one stop after another is not enough. In a gap between a
// wall and a car that closes up ahead, each cut undoes part of the other,
// and the cuts never settle.
Vec2 closestAllowed(Vec2 wanted, std::span<const Stop> stops) {
    if (obeysAll(wanted, stops)) {
        return wanted;
    }
    Vec2 best{}; // standing still: always allowed
    float bestDistance = std::hypot(wanted.x, wanted.y);
    const auto consider = [&](Vec2 candidate) {
        const float distance = std::hypot(candidate.x - wanted.x, candidate.y - wanted.y);
        if (distance < bestDistance && obeysAll(candidate, stops)) {
            best = candidate;
            bestDistance = distance;
        }
    };
    for (const Stop& stop : stops) {
        // The point of this stop's line closest to `wanted`: take away just
        // the speed into the thing that is too much. Velocity along the
        // thing's side stays, so the circle slides.
        const float cut = inwardSpeed(wanted, stop) - stop.allowed;
        if (cut > 0.0F) {
            consider({wanted.x + (stop.out.x * cut), wanted.y + (stop.out.y * cut)});
        }
    }
    for (std::size_t i = 0; i < stops.size(); ++i) {
        for (std::size_t j = i + 1; j < stops.size(); ++j) {
            // The corner v where both lines cross. It solves two equations:
            // v.x * a.out.x + v.y * a.out.y = -a.allowed, and the same for
            // b. "Cramer's rule" solves two such equations with the cross
            // product `det`. It is near 0 when the lines are near parallel.
            const Stop& a = stops[i];
            const Stop& b = stops[j];
            const float det = (a.out.x * b.out.y) - (a.out.y * b.out.x);
            if (!(std::abs(det) > kParallelStops)) {
                continue; // parallel lines have no corner
            }
            consider({((-a.allowed * b.out.y) + (b.allowed * a.out.y)) / det,
                      ((-b.allowed * a.out.x) + (a.allowed * b.out.x)) / det});
        }
    }
    return best;
}

// The cut of Cars::limitApproach(), against the cars in `near` and the
// solids in `solids`. `leanStops` are stops for the people who lean on a
// car (see Cars::limitApproaches()). They count with no car in reach too:
// a person behind a leaner is often too far from the car to reach it.
Vec2 limitAgainst(std::span<const TurnedBox> near, std::span<const NearSolid> solids,
                  std::span<const Stop> leanStops, Vec2 center, float radius, Vec2 velocity,
                  float dt) {
    if (near.empty() && leanStops.empty()) {
        return velocity; // nothing in reach to push. Box2D stops the circle at solids by itself.
    }
    // Each stop allows just enough speed to close the gap in this step, and
    // no more.
    std::vector<Stop> stops;
    stops.reserve(leanStops.size() + solids.size() + near.size());
    stops.assign(leanStops.begin(), leanStops.end());
    // Box2D slides a body along each solid it touches as it steps: it takes
    // away the speed into the solid, and keeps the rest. That slide can head
    // into a car beside the circle, even after the cut for that car (#225).
    // A runner 4 cm from a car slid 10 cm toward it in one step, and sank
    // 6 cm in. So the solids get the same limit as the cars, with the same
    // rule. A velocity that already obeys every stop is one that Box2D's
    // slide leaves alone.
    for (const NearSolid& solid : solids) {
        stops.push_back({.out = solid.out, .allowed = std::max(solid.gap, 0.0F) / dt});
    }
    for (const TurnedBox& box : near) {
        const Vec2 nearest = nearestOnBox(center, box);
        const Vec2 away{center.x - nearest.x, center.y - nearest.y};
        const float distance = std::hypot(away.x, away.y);
        if (!(distance > 0.0F)) {
            continue; // the center is inside the car: Box2D pushes it out
        }
        stops.push_back({.out = {away.x / distance, away.y / distance},
                         .allowed = std::max(distance - radius, 0.0F) / dt});
    }
    return closestAllowed(velocity, stops);
}

// How far `person` can move in a step of `dt` seconds, in meters.
float stepReach(const Cars::Person& person, float dt) {
    return std::hypot(person.velocity.x, person.velocity.y) * dt;
}

// How far each person may get in this step, in meters: their own move, or
// further if someone can push them, plus kLeanMargin.
//
// Box2D lets one circle push another. Someone who heads toward a person
// can push them on by what is left of their move once the gap is closed.
// In a test, the player ran at 14 m/s into a person who stood 2 cm from a
// car. The person's own move was 0, so they did not lean. The player pushed
// them, and the car, 9 m in 3 s.
// Only a move toward the person counts: someone who walks away pushes
// nobody. A pushed person moves the way the push goes, and may push the
// next one on that way, and so on down a line. Each pass carries the
// pushes one more person along. A person with two pushes keeps the longer
// one. A NaN center or velocity gives a NaN distance or speed. Every
// compare with NaN is false, so it adds no push of its own.
std::vector<float> pushReach(std::span<const Cars::Person> people, float dt) {
    // The move that a push from others gives each person: its way, and how
    // far, in meters.
    std::vector<Vec2> pushed(people.size());
    std::vector<float> pushedLength(people.size(), 0.0F);
    float farthest = 0.0F; // the longest move of anyone
    for (const Cars::Person& person : people) {
        farthest = std::max(farthest, stepReach(person, dt));
    }
    // The pairs close enough for one to push the other, found once. Most
    // people are far apart, so this list is short.
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    for (std::size_t a = 0; a < people.size(); ++a) {
        for (std::size_t b = a + 1; b < people.size(); ++b) {
            const float touching = people[a].radius + people[b].radius;
            if (within(people[a].center, people[b].center, touching + farthest)) {
                pairs.emplace_back(a, b);
            }
        }
    }
    // How far `from` can head the way `way` goes (a unit vector): by its own
    // velocity, or by the push it got.
    const auto toward = [&](std::size_t from, Vec2 way) {
        const Vec2 v = people[from].velocity;
        const Vec2 p = pushed[from];
        return std::max((p.x * way.x) + (p.y * way.y), ((v.x * way.x) + (v.y * way.y)) * dt);
    };
    // Gives person `to` a push of `length` meters the way `way` goes, if it
    // is longer than the push they have. Returns true if it is.
    const auto push = [&](std::size_t to, Vec2 way, float length) {
        if (!(length > pushedLength[to])) {
            return false;
        }
        pushed[to] = {way.x * length, way.y * length};
        pushedLength[to] = length;
        return true;
    };
    // A pass can only make a push longer, and never past `farthest`: each
    // push loses the gap on the way. A line of n people needs at most n
    // passes.
    bool raised = true;
    for (std::size_t pass = 0; raised && pass < people.size(); ++pass) {
        raised = false;
        for (const auto& [a, b] : pairs) {
            const Vec2 ab{people[b].center.x - people[a].center.x,
                          people[b].center.y - people[a].center.y};
            const float apart = std::hypot(ab.x, ab.y);
            if (!(apart > 0.0F)) {
                continue; // the same spot has no direction: Box2D pushes them apart
            }
            // Two people who overlap are 0 apart, not less. The overlap is
            // Box2D's to fix.
            const float gap = std::max(apart - people[a].radius - people[b].radius, 0.0F);
            const Vec2 aToB{ab.x / apart, ab.y / apart};
            const Vec2 bToA{-aToB.x, -aToB.y};
            // Both from the pushes as they were before this pair.
            const float onB = toward(a, aToB) - gap;
            const float onA = toward(b, bToA) - gap;
            raised = push(b, aToB, onB) || raised;
            raised = push(a, bToA, onA) || raised;
        }
    }
    std::vector<float> reach(people.size());
    for (std::size_t k = 0; k < people.size(); ++k) {
        reach[k] = kLeanMargin + std::max(stepReach(people[k], dt), pushedLength[k]);
    }
    return reach;
}

// The people who lean on a car in `cars`, directly or through others.
// A person leans on a thing if they can get to it in this step: if the gap
// is at most their `reach` (see pushReach()). They lean if they can get to
// a car, or to a person who leans. Returns their indices into `people`:
// first those at a car, then ring after ring of those behind.
//
// Why "can get to", and not "touches"? Say a line of runners reaches a car.
// In this step the front runner reaches the car, and the one behind reaches
// the front runner. If only touches counted, nothing would stop the second
// runner yet. It would push the first one into the car.
std::vector<std::size_t> findLeaners(std::span<const Cars::Person> people,
                                     std::span<const float> reach,
                                     std::span<const TurnedBox> cars) {
    std::vector<std::size_t> leaners;
    std::vector<bool> leaning(people.size(), false);
    for (std::size_t k = 0; k < people.size(); ++k) {
        const bool atCar = std::ranges::any_of(cars, [&](const TurnedBox& box) {
            return distanceToBox(people[k].center, box) - people[k].radius <= reach[k];
        });
        if (atCar) {
            leaning[k] = true;
            leaners.push_back(k);
        }
    }
    // A plain index, not a range-for loop, on purpose: the loop adds to the
    // list it reads. push_back() may move a vector's items to new memory,
    // and a range-for loop would go on reading the old memory.
    for (std::size_t n = 0; n < leaners.size(); ++n) {
        const Cars::Person& leaner = people[leaners[n]];
        for (std::size_t k = 0; k < people.size(); ++k) {
            // Two people touch when their centers are their two radii apart.
            const float touching = people[k].radius + leaner.radius;
            if (!leaning[k] && within(people[k].center, leaner.center, touching + reach[k])) {
                leaning[k] = true;
                leaners.push_back(k);
            }
        }
    }
    return leaners;
}

// A person who may be in the way of a car in the last step, and how deep the
// car may be in them.
struct InTheWay {
    Vec2 center;
    float radius = 0.0F;
    float allowed = 0.0F; // meters
};

// How deep a circle reaches into a box. Below 0 when they are apart.
float depthInBox(Vec2 center, float radius, const TurnedBox& box) {
    return radius - signedDistanceToBox(center, box);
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
    addPool(physics, count, restSpot, CarRole::Traffic, traffic_);
}

void Cars::addPolicePool(PhysicsWorld& physics, std::size_t count, Vec2 restSpot) {
    addPool(physics, count, restSpot, CarRole::Police, police_);
}

void Cars::addPool(PhysicsWorld& physics, std::size_t count, Vec2 restSpot, CarRole role,
                   std::vector<std::size_t>& slots) {
    cars_.reserve(cars_.size() + count);
    for (std::size_t n = 0; n < count; ++n) {
        Car car;
        // The body starts turned off, so all the slots can wait on the same
        // spot without touching each other or anything else.
        car.body = physics.addCarBody(restSpot, 0.0F, kCarHalfSize, kCarDensity, BodyStart::Off);
        makeCarSafe(physics, car.body);
        car.role = role;
        car.active = false;
        slots.push_back(cars_.size());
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

bool Cars::activate(PhysicsWorld& physics, std::size_t i, Vec2 at, float heading,
                    std::uint32_t look) {
    Car& car = cars_.at(i);
    if (car.role == CarRole::Parked) {
        return false; // a parked car is always on
    }
    // teleport() skips a value that is not finite. The car would then turn
    // on wherever it waited, so refuse it here and leave the car off.
    if (!isFinite(at) || !std::isfinite(heading)) {
        return false;
    }
    car.active = true;
    car.look = look;
    // Move the body first, then turn it on, as World::standPlayer() does.
    // So the body never shows up in the physics world at its old spot.
    // place() then stops it and sets the rest.
    physics.teleport(car.body, at, heading);
    physics.setEnabled(car.body, true);
    place(physics, i, at, heading, {});
    return true;
}

void Cars::deactivate(PhysicsWorld& physics, std::size_t i) {
    Car& car = cars_.at(i);
    if (car.role == CarRole::Parked) {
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
    // Box2D reuses the number of a destroyed body, and every physics world
    // counts from 1. The rest of the id tells such bodies apart.
    if (B2_ID_EQUALS(cars_[found->second].body, body)) {
        return found->second;
    }
    return std::nullopt;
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

void Cars::afterStep(PhysicsWorld& physics) {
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
        // Box2D made its list of moves inside the step, so the list does not
        // know about this push. Ask the body where it is now.
        if (physics.pushOutOfSolids(car.body, kCarMaxSink, kCarMaxPushOut) > 0.0F) {
            car.position = physics.position(car.body);
        }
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

bool Cars::touchesBox(const TurnedBox& box) const {
    if (!isFinite(box.center) || !isFinite(box.halfSize) || !std::isfinite(box.heading)) {
        return true; // a broken box is never called free
    }
    // The same cheap test first as in touches(), with the circle around the
    // box: every point of the box lies inside it.
    const float reach = std::hypot(box.halfSize.x, box.halfSize.y) + carReach();
    return std::ranges::any_of(cars_, [&box, reach](const Car& car) {
        const float dx = box.center.x - car.position.x;
        const float dy = box.center.y - car.position.y;
        if ((dx * dx) + (dy * dy) > reach * reach || !car.active) {
            return false;
        }
        return boxTouchesBox(box, TurnedBox{car.position, kCarHalfSize, car.heading});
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

std::vector<TurnedBox> Cars::standingNear(const PhysicsWorld& physics, Vec2 center,
                                          float reach) const {
    std::vector<TurnedBox> boxes;
    for (std::size_t i = 0; i < cars_.size(); ++i) {
        const Car& car = cars_[i];
        // The speed comes last. It asks Box2D, and there are thousands of cars.
        if (car.active && within(center, car.position, reach) &&
            speed(physics, i) < kCarStopSpeed) {
            boxes.push_back({car.position, kCarHalfSize, car.heading});
        }
    }
    return boxes;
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
        if (!car.active || (find == Find::NoAiDriver && car.role != CarRole::Parked)) {
            continue; // out of the world, or not free to take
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

Vec2 Cars::limitApproach(Vec2 center, float radius, Vec2 velocity, float dt,
                         std::span<const NearSolid> solids) const {
    if (!(dt > 0.0F)) {
        return velocity; // no time, no move: nothing to stop
    }
    // A car farther than this cannot be reached in this step. A cut only
    // ever slows the circle, so this stays true after every cut.
    const float reach = approachReach(radius, velocity, dt);
    // The cars within reach, found once.
    std::vector<TurnedBox> near;
    for (const Car& car : cars_) {
        // "Not within" also skips a NaN distance: there is nothing to stop.
        // An inactive car is out of the world, so it stops nobody.
        if (car.active && within(center, car.position, reach)) {
            near.push_back(TurnedBox{car.position, kCarHalfSize, car.heading});
        }
    }
    return limitAgainst(near, solids, {}, center, radius, velocity, dt);
}

void Cars::limitApproaches(std::span<Person> people, float dt) const {
    if (!(dt > 0.0F) || people.empty()) {
        return;
    }
    // How far each person may get in this step, pushes from others too.
    const std::vector<float> reach = pushReach(people, dt);
    // The box around every person, grown by how far a car's center can be
    // from them and still be in their way, as in overlapDepths(). A car
    // outside it is out of reach of everyone. Each person's own move is in
    // `reach` too, so the box holds every car a person can run into or
    // lean on. A person with a value that is not finite reaches no car, as
    // in limitApproach(), so they stay out of the box.
    constexpr float kInf = std::numeric_limits<float>::infinity();
    Vec2 low{kInf, kInf};
    Vec2 high{-kInf, -kInf};
    for (std::size_t k = 0; k < people.size(); ++k) {
        const Vec2 c = people[k].center;
        const float grow = people[k].radius + reach[k] + carReach();
        if (!isFinite(c) || !std::isfinite(grow)) {
            continue;
        }
        low = {std::min(low.x, c.x - grow), std::min(low.y, c.y - grow)};
        high = {std::max(high.x, c.x + grow), std::max(high.y, c.y + grow)};
    }
    // One pass over all the cars keeps the few inside the box.
    std::vector<TurnedBox> inBox;
    for (const Car& car : cars_) {
        const Vec2 p = car.position;
        if (car.active && p.x >= low.x && p.x <= high.x && p.y >= low.y && p.y <= high.y) {
            inBox.push_back(TurnedBox{p, kCarHalfSize, car.heading});
        }
    }
    // Box2D lets one circle push another. So a person who walks into the
    // back of someone at a car's side pushes them into the car, and the car
    // moves (#237). The cut for each car cannot stop that: the person at
    // the car is pushed, and the one who pushes is not at a car. So the
    // people who lean on a car, directly or through others, stop the rest
    // as a car does.
    const std::vector<std::size_t> leaners = findLeaners(people, reach, inBox);
    // Then each person only looks at those cars and leaners. The loop
    // changes person k's velocity, and no other person's limit reads it:
    // findLeaners() already ran, and the stops below only use centers. So
    // the order of the people does not change the result.
    std::vector<TurnedBox> near;
    std::vector<Stop> leanStops;
    for (std::size_t k = 0; k < people.size(); ++k) {
        Person& person = people[k];
        // The cars that this person's own move can reach.
        const float carsReach = approachReach(person.radius, person.velocity, dt);
        near.clear();
        for (const TurnedBox& box : inBox) {
            if (within(person.center, box.center, carsReach)) {
                near.push_back(box);
            }
        }
        const float move = stepReach(person, dt);
        leanStops.clear();
        for (const std::size_t j : leaners) {
            const Vec2 away{person.center.x - people[j].center.x,
                            person.center.y - people[j].center.y};
            const float distance = std::hypot(away.x, away.y);
            // The two touch when their centers are this far apart. A leaner
            // closer than that plus this step's move may be in the way.
            const float touching = person.radius + people[j].radius;
            // A person is no stop for themselves. A distance of 0 has no
            // direction: Box2D pushes two circles on the very same spot
            // apart. A NaN distance fails both compares, so it is skipped.
            const bool inWay = j != k && distance > 0.0F && distance <= touching + move;
            if (!inWay) {
                continue;
            }
            // The same rule as for a car: close the gap, and no more.
            leanStops.push_back({.out = {away.x / distance, away.y / distance},
                                 .allowed = std::max(distance - touching, 0.0F) / dt});
        }
        person.velocity = limitAgainst(near, person.solids, leanStops, person.center, person.radius,
                                       person.velocity, dt);
    }
}

void Cars::stopAtPeople(PhysicsWorld& physics, std::span<const Person> people) {
    // Halving the step 10 times finds the place to within a thousandth of it.
    // That is 0.5 mm at top speed.
    constexpr int kHalvings = 10;
    constexpr float kTurn = 2.0F * std::numbers::pi_v<float>; // a full turn, in radians
    std::vector<InTheWay> inTheWay;
    for (const std::size_t i : awake_) {
        Car& car = cars_[i];
        if (!car.active) {
            continue; // never in awake_ (see afterStep()), but cheap to check
        }
        // The car's box after the part `t` of its step: 0 is where it stood
        // before the step, and 1 is where it is now. std::remainder() gives
        // the short way around from one heading to the other. Without it, a
        // turn from 179 to -179 degrees would go all the way around.
        const float turn = std::remainder(car.heading - car.previousHeading, kTurn);
        const auto boxAt = [&car, turn](float t) {
            return TurnedBox{lerp(car.previousPosition, car.position, t), kCarHalfSize,
                             car.previousHeading + (turn * t)};
        };
        const float drove = std::hypot(car.position.x - car.previousPosition.x,
                                       car.position.y - car.previousPosition.y);
        bool stop = false;
        inTheWay.clear();
        for (const Person& person : people) {
            // A cheap test first: most people are far from the car.
            if (!within(person.center, car.position, person.radius + carReach() + drove)) {
                continue;
            }
            const float before = depthInBox(person.center, person.radius, boxAt(0.0F));
            const float now = depthInBox(person.center, person.radius, boxAt(1.0F));
            const float allowed = std::max(kPersonRestDepth, before);
            inTheWay.push_back({person.center, person.radius, allowed});
            // Every compare with NaN is false, so a broken place stops no car.
            stop = stop || now > allowed;
        }
        if (!stop) {
            continue;
        }
        // Find the last place that is not too deep in anyone. `clear` is
        // always such a place, and `deep` never is. Each round looks halfway
        // between them, and moves one of them there.
        float clear = 0.0F;
        float deep = 1.0F;
        for (int round = 0; round < kHalvings; ++round) {
            const float half = (clear + deep) / 2.0F;
            const TurnedBox box = boxAt(half);
            const bool ok = std::ranges::all_of(inTheWay, [&box](const InTheWay& p) {
                return depthInBox(p.center, p.radius, box) <= p.allowed;
            });
            (ok ? clear : deep) = half;
        }
        const TurnedBox box = boxAt(clear);
        physics.moveKeepingSpeed(car.body, box.center, box.heading);
        car.position = physics.position(car.body);
        car.heading = physics.heading(car.body);
    }
}

} // namespace haganav::core
