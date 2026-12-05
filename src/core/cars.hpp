#pragma once

// The cars in the world. Each car is a Box2D body, plus a few numbers the
// game keeps between steps: its look, and where it is now and one step ago.
// Every car is parked, except the one the player drives (if any).
//
// The PhysicsWorld owns the bodies. This class keeps only their ids, so it
// gets the PhysicsWorld as a parameter whenever it reads or moves a body.
//
// This is pure logic with no raylib.

#include "core/input.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"

#include <box2d/box2d.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>
#include <vector>

namespace haganav::core {

// When Box2D sweeps a car's body along its path, so it stops at a wall
// instead of sinking into it. kPlayerSafetyFactor in player.hpp explains the
// idea. Box2D sweeps a body that moves more than this factor times its
// smallest half size in one step. A car's smallest half size is its half
// width, 0.9 m. So 0.02 sweeps a car that moves more than 1.8 cm in one step
// (1.1 m/s). A slower car needs no sweep: Box2D's contacts look 2 cm ahead.
// Measured with a car thrown at a wall at 0.5 to 30 m/s, the car never got
// past the wall's face: it stopped 0 to 5 mm short (tests/test_cars.cpp).
// The sweep only works with Box2D's contact recycling off (see the
// PhysicsWorld constructor).
// At 0.05, a car at 2 m/s moved 3.3 cm a step without a sweep and sank 9 mm.
inline constexpr float kCarSafetyFactor = 0.02F;

// How much faster than kCarTopSpeed a car may move in one step before
// World::checkInvariants() complains, in meters per second.
// Box2D pushes a body out of a wall by moving it, at up to 3 m/s (its
// default "contact speed"). That move comes on top of the car's own speed.
// The rest is room for rounding.
inline constexpr float kCarSpeedTolerance = 3.5F;

// How far a car may sink into a person before World::checkInvariants()
// complains, in meters. Every car is a Box2D bullet (see Cars::add()), so a
// fast car stops at a person's side. In tests/test_cars.cpp a car at top
// speed, with the gas held on, sank 6 mm into a person pinned to a wall. It
// sank 2.2 cm into a person pinned to a parked car, because the person was
// pressed a little into the parked car too. Without bullets, the car sank up
// to 34 cm. 5 cm is the same room that kSolidOverlapTolerance gives a wall.
inline constexpr float kCarOverlapTolerance = 0.05F;

// How close the player's center must be to a car's box to get in, in
// meters. A player who touches the car is one radius (0.45 m) away. So the
// player may stand about a meter off the door and still get in.
inline constexpr float kEnterRange = 1.5F;

// The player gets out only when the car is slower than this, in meters per
// second. A faster car ignores the get out key, so the player brakes first.
inline constexpr float kMaxExitSpeed = 2.0F;

// How far ahead of the car's center the front seats are, in meters. The
// drawn cabin (art/car_mesh.cpp) runs from 1.4 m behind the center to 0.7 m
// ahead of it, and the front seats fill its front half.
inline constexpr float kFrontSeatForward = 0.2F;

// How much room the exit spot leaves past the clearance circle, in meters.
// "Just touching" counts as blocked, so the circle must stay a little off
// the car's side.
inline constexpr float kExitGap = 0.05F;

// The two spots where the player can get out of `car`: first beside the
// driver's door, then beside the other front door. Israel drives on the
// right, so the driver sits on the left. Each spot is level with the front
// seats, and far enough out that a circle of `clearance` around it stays
// clear of the car.
[[nodiscard]] std::array<Vec2, 2> exitSpots(const TurnedBox& car, float clearance);

// True if a car that went from `from` to `to` in one simulation step moved
// faster than kCarTopSpeed plus kCarSpeedTolerance. A point that is not
// finite counts as too fast, so a broken value is never fine.
[[nodiscard]] bool carFasterThanTopSpeed(Vec2 from, Vec2 to);

// Every car in the world.
class Cars {
public:
    // Adds one body for each car to `physics`. The bodies start asleep, so
    // they cost almost no time until something touches them. Call it after
    // every static shape (see PhysicsWorld::addStaticBody()).
    void add(PhysicsWorld& physics, std::span<const ParkedCar> parked);

    [[nodiscard]] std::size_t count() const { return cars_.size(); }

    // Each car now and one step ago, so the renderer can interpolate.
    // `i` must be below count(). The functions use .at(), so a bigger index
    // throws std::out_of_range instead of reading memory it should not.
    [[nodiscard]] Vec2 position(std::size_t i) const { return cars_.at(i).position; }
    [[nodiscard]] Vec2 previousPosition(std::size_t i) const {
        return cars_.at(i).previousPosition;
    }
    [[nodiscard]] float heading(std::size_t i) const { return cars_.at(i).heading; }
    [[nodiscard]] float previousHeading(std::size_t i) const { return cars_.at(i).previousHeading; }
    // A random number that picks the car's color (see ParkedCar::look).
    [[nodiscard]] std::uint32_t look(std::size_t i) const { return cars_.at(i).look; }

    // True if the car moved or turned in the last step, or place() moved it
    // since then. A car that did not move cannot have moved into a wall.
    [[nodiscard]] bool moved(std::size_t i) const;

    // The car with a driver, and what the driver does with the pedals and
    // the wheel in this step.
    struct Driver {
        std::size_t car = 0;
        DriveInput input;
    };

    // Call it just before the physics step. It remembers where each car is.
    // Then each awake car gets its velocity and turn rate from
    // stepCarMotion(). The `driver`'s car gets its input, and it gets it even
    // while it sleeps: a car at rest falls asleep, and the gas must wake it.
    // Every other car has no driver, so its parking brake slows any push.
    // A sleeping car with no driver needs nothing: Box2D does not move it.
    void beforeStep(PhysicsWorld& physics, float dt, std::optional<Driver> driver = std::nullopt);

    // Call it just after the physics step. It reads where each car went.
    // Box2D lists the bodies it moved (PhysicsWorld::movedBodies()), so
    // this only looks at the few awake cars, not at all of them.
    void afterStep(const PhysicsWorld& physics);

    // Moves car `i` at once to `at`, turned to `heading`, with `velocity`.
    // The previous state is set too, so the renderer does not glide from the
    // old place. Like World::placePlayer(), it does not check for solids.
    void place(PhysicsWorld& physics, std::size_t i, Vec2 at, float heading, Vec2 velocity);

    // Adds every awake car to `bodies`, as a body that can push the player.
    // A sleeping car does not move, so it cannot push anyone.
    void addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const;

    // True if a circle touches a car. Just touching counts.
    [[nodiscard]] bool touches(Vec2 center, float radius) const;

    // How deep a circle reaches into the cars, in meters: the most that any
    // car's box overlaps it. 0 if it touches no car. It takes any circle, so
    // it works for the player and for any other person.
    // NaN if the center or the radius is not finite, so a check written as
    // "not within the tolerance" reports it. A car whose place is not
    // finite is skipped here. World::checkInvariants() reports that car.
    [[nodiscard]] float overlapDepth(Vec2 center, float radius) const;

    // The car whose box is closest to `point`, if that box is no more than
    // `range` meters away. A point inside a box is 0 m away. When two cars
    // are equally close, the one with the lower index wins, so the answer is
    // always the same. Returns std::nullopt if no car is in range, or if
    // `point` is not finite.
    [[nodiscard]] std::optional<std::size_t> nearest(Vec2 point, float range) const;

    // How fast and which way car `i` moves, in meters per second, on the
    // ground axes. A sleeping car gives zero. `i` must be below count().
    [[nodiscard]] Vec2 velocity(const PhysicsWorld& physics, std::size_t i) const;

    // How fast car `i` moves, in meters per second: the length of its
    // velocity. A sleeping car gives 0. `i` must be below count().
    [[nodiscard]] float speed(const PhysicsWorld& physics, std::size_t i) const;

    // A person cannot push a car. This makes sure of it: it takes a circle
    // that will move at `velocity` for `dt` seconds, and slows the part of
    // the velocity that heads into a car. The circle then stops at the car's
    // side, the way it stops at a wall. Velocity along the car's side stays,
    // so the circle slides past. A circle already touching a car gets no
    // speed into it at all.
    [[nodiscard]] Vec2 limitApproach(Vec2 center, float radius, Vec2 velocity, float dt) const;

private:
    struct Car {
        // The PhysicsWorld owns the body. This is only its id.
        b2BodyId body{};
        std::uint32_t look = 0;
        Vec2 position;
        Vec2 previousPosition;
        float heading = 0.0F;
        float previousHeading = 0.0F;
        float rearSlip = 0.0F; // CarMotion::rearSlip, which Box2D cannot keep
        bool placed = false;   // place() moved it since the last step
    };

    // The car with this body, or nullopt for another body (the player).
    [[nodiscard]] std::optional<std::size_t> indexOf(b2BodyId body) const;

    std::vector<Car> cars_;
    // The cars that Box2D moves in each step, by index. Most cars sleep, so
    // this list is short, and the work for each step stays small.
    std::vector<std::size_t> awake_;
    // Finds a car from its body. Box2D numbers its bodies, and the map goes
    // from that number (b2BodyId::index1) to the car's index in cars_.
    std::unordered_map<std::int32_t, std::size_t> byBody_;
};

} // namespace haganav::core
