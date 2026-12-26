#pragma once

#include "core/math.hpp"

#include <box2d/box2d.h>

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// Collision filtering. Box2D gives every shape "category" bits, which say
// what it is, and "mask" bits, which say what it hits. Two shapes collide
// only if each one's category shares a bit with the other one's mask.
//
// Most shapes keep Box2D's defaults: the kSolidCategory bit, and a mask with
// every bit set, so they hit everything. Two kinds of shape differ:
// - A tree trunk or a lamp pole is in kPropCategory (see addCircleShape()).
// - A car's mask, kCarMask, leaves out kPropCategory. So a car drives
//   through trunks and poles. Box2D does not even make a contact for them.
// The player keeps the full mask, so a person still bumps into them.
inline constexpr std::uint64_t kSolidCategory = B2_DEFAULT_CATEGORY_BITS;
inline constexpr std::uint64_t kPropCategory = 0b10;
// ~ flips every bit: every bit is set except the kPropCategory bit.
inline constexpr std::uint64_t kCarMask = ~kPropCategory;

// How a new body that moves starts (see PhysicsWorld::addCarBody() and
// PhysicsWorld::addDynamicCircle()).
enum class BodyStart : std::uint8_t {
    Awake,  // Box2D moves it from the first step
    Asleep, // it stays put until another body touches it
    Off,    // turned off, as setEnabled(false) does: out of the simulation
};

// A solid that never moves, close to a circle (see PhysicsWorld::solidsNear()).
struct NearSolid {
    Vec2 out;         // a unit vector that points from the solid to the circle's center
    float gap = 0.0F; // meters from the circle's edge to the solid, below 0 if they overlap
};

// The first thing on the way of a ray (see PhysicsWorld::castRay()).
struct RayHit {
    b2BodyId body{}; // the body that was hit
    Vec2 point;      // where the ray meets its edge
    Vec2 normal;     // a unit vector that points straight out of that edge
};

// A body that Box2D moved in the last step, and where it ended up.
struct BodyMove {
    b2BodyId body{};
    Vec2 position;
    float heading = 0.0F;    // radians, as in PhysicsWorld::heading()
    bool fellAsleep = false; // it went to sleep at the end of the step
};

// RAII owner of a Box2D world.
//
// Box2D is a C library. You create a world with b2CreateWorld() and must
// destroy it with b2DestroyWorld(). This class does both for you: the
// constructor creates the world and the destructor destroys it. So the
// world can never leak, even if code returns early.
//
// Copying is deleted. A copy would hold the same world id, and both copies
// would try to destroy it (a "double free"). Moving is deleted too, to keep
// this first wrapper simple.
class PhysicsWorld {
public:
    PhysicsWorld();
    ~PhysicsWorld();

    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;
    PhysicsWorld(PhysicsWorld&&) = delete;
    PhysicsWorld& operator=(PhysicsWorld&&) = delete;

    // Advances the physics by dtSeconds.
    void step(float dtSeconds);

    // Adds a box that never moves (a wall, a building).
    b2BodyId addStaticBox(Vec2 center, Vec2 halfSize);

    // Adds a box that moves and bounces. restitution 1 means a perfect bounce.
    b2BodyId addDynamicBox(Vec2 center, Vec2 halfSize, Vec2 velocity, float restitution);

    // Adds a body that never moves and has no shapes yet. Give it shapes with
    // addPolygonShape() and addBoxShape(). Its origin is the map origin, so
    // shape points are plain map points. One body can hold thousands of
    // shapes, which is cheaper than one body per building.
    //
    // Add static shapes before any moving body. Box2D does not scan for
    // contacts when a static shape is created (that scan is slow for a whole
    // city), so a body already resting on the spot could miss the new shape.
    b2BodyId addStaticBody();

    // Adds the convex polygon around `points` (at most 8) to `body`.
    // Returns false, and adds nothing, if Box2D cannot make a solid polygon:
    // for example a "sliver" triangle so thin that its points nearly line up.
    bool addPolygonShape(b2BodyId body, std::span<const Vec2> points);

    // Adds a box with its center at `center` (relative to the body) to `body`.
    // Returns false if `body` is not in this world.
    bool addBoxShape(b2BodyId body, Vec2 center, Vec2 halfSize);

    // Adds a circle with its center at `center` (relative to the body) to
    // `body`, such as a tree trunk. `category` says what kind of solid it is
    // (see kSolidCategory). A trunk or a pole passes kPropCategory, so cars
    // drive through it. Returns false, and adds nothing, if `body` is not in
    // this world or the radius is not above 0.
    bool addCircleShape(b2BodyId body, Vec2 center, float radius,
                        std::uint64_t category = kSolidCategory);

    // Adds a round body that moves, such as the player. It does not bounce
    // and has no friction, so it slides along walls. It never spins: a
    // person who brushes a wall should not start to rotate. density is in
    // kg per square meter, so the mass is density * pi * radius^2.
    // `start` works as for addCarBody(). A pedestrian waits with
    // BodyStart::Off until the game needs it (see Pedestrians).
    b2BodyId addDynamicCircle(Vec2 center, float radius, float density = 1.0F,
                              BodyStart start = BodyStart::Awake);

    // Adds a car: a box that moves and may turn. `heading` is the way its nose
    // points, in radians: 0 is east and pi/2 is north. halfSize.x is half the
    // car's length (along the heading) and halfSize.y is half its width.
    // density is in kg per square meter: a 4.4 x 1.8 m car of about 1200 kg
    // has a density near 150. The car does not bounce, and it has a little
    // friction. Its mask is kCarMask, so it drives through trunks and poles.
    //
    // awake = false starts the car asleep, like a parked car. Box2D skips a
    // sleeping body in every step, so it costs almost no time. It stays put
    // until another body touches it. Then it wakes and moves like any body.
    //
    // Returns b2_nullBodyId, and adds nothing, if a number is not finite, or
    // a half size or the density is not above 0. Box2D would stop with an
    // assert on such values.
    b2BodyId addCarBody(Vec2 center, float heading, Vec2 halfSize, float density, bool awake);

    // The same, with a third way to start: BodyStart::Off makes a car that
    // starts turned off. It is the same as setEnabled(false) right after
    // the add, but Box2D never puts the body in its search tree, so the add
    // leaves no trace in the rest of the world. A traffic car waits like this
    // until the game needs it (see Cars::addTrafficPool()).
    b2BodyId addCarBody(Vec2 center, float heading, Vec2 halfSize, float density, BodyStart start);

    // Sets how fast a body moves, in meters per second. Box2D then moves it
    // on the next step() and stops it at walls. Does nothing for a body that
    // is not in this world.
    //
    // This is not const, even though it changes no member of this class.
    // The body lives inside the Box2D world that this object owns, so
    // changing its speed changes this object's world. The .cpp file tells
    // clang-tidy so.
    void setVelocity(b2BodyId body, Vec2 velocity);

    // Tells Box2D when to sweep a body along its path ("continuous
    // collision"), so it stops at a wall instead of sinking into it.
    // Box2D sweeps a body that moves more than safetyFactor times its
    // smallest half-width (for a circle, its radius) in one step. Box2D's
    // default is 0.5. A lower value sweeps slower bodies too. Returns false, and changes nothing,
    // if `body` is not in this world or the value is negative or not finite. Not const, for the
    // same reason as setVelocity().
    bool setSafetyFactor(b2BodyId body, float safetyFactor);

    // Makes a body a "bullet", or a plain body again. Box2D sweeps every
    // fast body along its path against static shapes (see
    // setSafetyFactor()). It sweeps a bullet against moving bodies too, such
    // as a person. So a fast bullet stops at a person's side instead of
    // sinking into them for a step.
    // Box2D sweeps a bullet after every other body has moved, against their
    // new places. It does not sweep a bullet against another bullet.
    // Returns false, and changes nothing, if `body` is not in this world.
    // Not const, for the same reason as setVelocity().
    bool setBullet(b2BodyId body, bool on);

    // Sets how fast a body turns, in radians per second ("angular
    // velocity"). A positive value turns it counter-clockwise, from east
    // toward north. Box2D then turns it on the next step(). Does nothing for
    // a body that is not in this world, for a value that is not finite, or
    // for a body that never spins (such as the player). Not const, for the
    // same reason as setVelocity().
    void setAngularVelocity(b2BodyId body, float radiansPerSecond);

    // Turns a body off or on. A disabled body leaves the simulation: it keeps
    // its shape and its place, but it does not move and nothing touches it.
    // The player's body is disabled while the player sits in a car. Enabled
    // again, it collides as before. Does nothing for a body that is not in
    // this world. Not const, for the same reason as setVelocity().
    void setEnabled(b2BodyId body, bool on);

    // Moves a body to `position` at once and stops it. Box2D does not sweep
    // the path, so the body can land inside a wall: the caller checks the
    // spot first. It also stops any turning. The first form keeps the
    // heading. The second form also sets it (see addCarBody() for what a
    // heading is). Does nothing for a body that is not in this world, or for
    // a position or heading that is not finite.
    void teleport(b2BodyId body, Vec2 position);
    void teleport(b2BodyId body, Vec2 position, float heading);

    // Moves a body out of the static shapes it sank into. Call it after
    // step(). It leaves a sink of up to `allowedSink` alone. The body keeps
    // its velocity, its turn rate and its heading.
    //
    // It may take a few moves, one for each solid. It returns the length of
    // all its moves together, in meters, and that is at most `maxMove`. This
    // is not always how far the body got: a car jammed between two walls
    // moves to and fro, and ends up almost where it was.
    //
    // Box2D needs this help at a wall's corner. It finds the contact points
    // once, at the start of a step. Say a car's side slides past the corner
    // of a building while the car turns. At the end of the step, the corner
    // meets another spot on the car's side, and that side points another
    // way. Box2D still used the old contact point, so the corner ends up
    // inside the car: by up to 14 cm in a few steps (#287). The sweep (see
    // setSafetyFactor()) does not catch it. Box2D gives up on the full sweep
    // for two shapes that already touch.
    //
    // It only looks at what the body's first shape collides with, so a car
    // stays over a trunk. It handles polygons and no circles: every solid
    // that stops a car is a polygon. Returns 0, and does nothing, for a body
    // that is not in this world, that touched nothing in the last step, or
    // whose first shape is no polygon, and for a number that is not finite.
    // Not const, for the same reason as setVelocity().
    float pushOutOfSolids(b2BodyId body, float allowedSink, float maxMove);

    // Moves a body like teleport(), but it keeps its speed and its turning.
    // Cars::stopAtPeople() uses it to end a car's step a little earlier.
    void moveKeepingSpeed(b2BodyId body, Vec2 position, float heading);

    // Position and velocity of a body. A body that is not in this world
    // gives NaN values, which the world invariants report.
    [[nodiscard]] Vec2 position(b2BodyId body) const;
    [[nodiscard]] Vec2 velocity(b2BodyId body) const;

    // The way a body points, in radians: 0 is east and pi/2 is north. This
    // is the same rule as the player's facing. The value is always from -pi
    // to pi, so a heading of 3*pi/2 comes back as -pi/2. NaN for a body that
    // is not in this world.
    [[nodiscard]] float heading(b2BodyId body) const;

    // How fast a body turns, in radians per second. Counter-clockwise is
    // positive. NaN for a body that is not in this world.
    [[nodiscard]] float angularVelocity(b2BodyId body) const;

    // True if the body takes part in the simulation (see setEnabled()).
    // False for a disabled body and for a body that is not in this world.
    [[nodiscard]] bool enabled(b2BodyId body) const;

    // True if Box2D moves the body in each step. A sleeping body is not
    // awake: it rested long enough that Box2D stopped work on it. So is a
    // disabled body, a body that never moves (static), and a body that is
    // not in this world.
    [[nodiscard]] bool awake(b2BodyId body) const;

    // True if the body is a bullet (see setBullet()). False for a body that
    // is not in this world.
    [[nodiscard]] bool bullet(b2BodyId body) const;

    // True if the body touched something at the end of the last step(): a
    // wall, a car, a person, any other shape. Box2D keeps a list of contacts
    // for each body, and this asks it for one that touches. Box2D counts two
    // shapes as touching a little before they meet, once they are closer
    // than about 2 cm. False for a body that is turned off (Box2D drops its
    // contacts), and for a body that is not in this world.
    [[nodiscard]] bool touchesAnything(b2BodyId body) const;

    // True if bodies `a` and `b` pushed each other during the last step().
    // Use it with a test of where the shapes are now. A fast body can hit
    // another one inside a step, and Box2D has parted them again before the
    // step ends (#283). Then only the push shows that they met.
    // Two bodies that only pass each other, however close, give false. So
    // does a body that sleeps, is turned off, or is not in this world. A body
    // that is moved after the step does not change the answer.
    [[nodiscard]] bool pushedInLastStep(b2BodyId a, b2BodyId b) const;

    // Every shape on a static body (a building, a wall, a trunk, a pole, the
    // city edge) whose edge is no more than `margin` from the circle at
    // `center`. There is one entry for each shape, in the order Box2D finds
    // them, which is the same in every run. Shapes on bodies that move (cars,
    // people, the crate) are left out. So is a shape that holds the circle's
    // center: there is no clear way out of it, and Box2D pushes the body out
    // anyway. Empty for a value that is not finite.
    [[nodiscard]] std::vector<NearSolid> solidsNear(Vec2 center, float radius, float margin) const;

    // What a straight line from `from` to `to` hits first: a wall, a trunk, a
    // car, a person, any shape on any body. std::nullopt if the way is free.
    // Asking changes nothing, so a sleeping car sleeps on. A shot uses it.
    // - A body that is turned off is not there, so the ray goes through.
    // - A shape that holds the start of the ray is skipped. So a ray from
    //   the player's center never hits the player.
    // - A value that is not finite, or a line with no length, hits nothing.
    [[nodiscard]] std::optional<RayHit> castRay(Vec2 from, Vec2 to) const;

    // Every body that Box2D moved in the last step(): each awake body that
    // can move. Box2D lists them itself as it steps. So with thousands of
    // sleeping bodies, this is much cheaper than asking each body where it
    // is. A body moved by teleport() is not in the list.
    [[nodiscard]] std::vector<BodyMove> movedBodies() const;

    // True if the body is alive and belongs to this world.
    [[nodiscard]] bool owns(b2BodyId body) const;
    [[nodiscard]] int bodyCount() const { return bodyCount_; }
    // Every shape on every body. Each add...() call above adds at most one.
    // A disabled body and its shape still count: they still exist.
    [[nodiscard]] int shapeCount() const { return shapeCount_; }
    // The shapes Box2D really holds on one body, or 0 for a body that is not
    // in this world.
    [[nodiscard]] int shapesOn(b2BodyId body) const;

private:
    b2WorldId id_{};
    int bodyCount_ = 0;
    int shapeCount_ = 0;
};

} // namespace haganav::core
