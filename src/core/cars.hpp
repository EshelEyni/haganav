#pragma once

// The cars in the world. Each car is a Box2D body, plus a few numbers the
// game keeps between steps: its look, and where it is now and one step ago.
// First come the parked cars. Any of them can be the one the player drives.
// After them come two fixed pools: the traffic cars (see addTrafficPool()),
// and in a city the police cars (see addPolicePool()).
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
#include <string_view>
#include <unordered_map>
#include <vector>

namespace haganav::core {

// How many AI traffic cars can be on the streets at once. Every World holds
// this many traffic slots after its parked cars (see Cars::addTrafficPool()).
// The user chose 40 for milestone 5. Tune it in the playtest.
inline constexpr std::size_t kMaxTrafficCars = 40;

// How many police cars can be on the streets at once, on top of the traffic
// (see Cars::addPolicePool()). At most 7 of them chase the player. The other
// slots are for patrols, for cars that leave, and for cars whose crew is dead.
inline constexpr std::size_t kMaxPoliceCars = 16;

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

// How far a car may be inside a wall at the end of a step, in meters. After
// each step, Cars::afterStep() moves a car that is deeper back out to this
// (see PhysicsWorld::pushOutOfSolids()). A car that scrapes along a flat wall
// rests about 5 mm in, so it is not moved. The help is for a car that turns
// against the corner of a building. A car jammed between two walls gets it
// too. It still stands still (see tests/test_car_wall_hits.cpp).
inline constexpr float kCarMaxSink = 0.01F;

// The most that this help moves a car in one step, in meters. It is how far a
// car at top speed drives in one step: 30 m/s / 60 = 0.5 m.
// - A car that hits a wall alone needs less than 7 cm.
// - A parked car next to a wall needs much more when a car rams it at top
//   speed. In 55,000 such hits it was pressed up to 43 cm into the wall in one
//   step. With a limit of 0.3 m, some were still up to 16 cm in. With
//   0.5 m, none was more than 1 cm in.
// The push cannot carry a car through a thin garden wall. It takes the
// shortest way out. That leads to the far side only for a car that is more
// than 1.05 m in: half of the car's width plus the wall's (1.8 m + 0.3 m).
// A car that somehow got deeper into a building than this limit is still
// reported by World::checkInvariants().
inline constexpr float kCarMaxPushOut = 0.5F;

// How far a car may sink into a person before World::checkInvariants()
// complains, in meters. Every car is a Box2D bullet (see Cars::add()), so a
// fast car stops at a person's side. In tests/test_cars.cpp a car at top
// speed, with the gas held on, sank 6 mm into a person pinned to a wall. It
// sank 2.2 cm into a person pinned to a parked car, because the person was
// pressed a little into the parked car too. Without bullets, the car sank up
// to 34 cm. 5 cm is the same room that kSolidOverlapTolerance gives a wall.
inline constexpr float kCarOverlapTolerance = 0.05F;

// How deep a car may end a step in a person before Cars::stopAtPeople()
// moves it back, in meters. A normal touch must not count. Box2D lets shapes
// in contact rest 5 mm deep. In city runs, a car that rolled into a person at
// about 1 m/s, too slow for a sweep (see kCarSafetyFactor), went 1.6 cm deep.
inline constexpr float kPersonRestDepth = 0.02F;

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

// What a car is for. It never changes while the game runs.
enum class CarRole : std::uint8_t {
    Parked,  // stands at a curb until the player takes it. Always active
    Traffic, // a slot of the traffic pool: an AI drives it
    Police,  // a slot of the police pool. The player can never take it
};

// Every car in the world.
class Cars {
public:
    // Adds one body for each car to `physics`. The bodies start asleep, so
    // they cost almost no time until something touches them. Call it after
    // every static shape (see PhysicsWorld::addStaticBody()).
    void add(PhysicsWorld& physics, std::span<const ParkedCar> parked);

    // Adds `count` traffic cars after the cars already here. Call it after
    // add(). Their indices run from the old count() up to the new one.
    // The pool is fixed. The traffic AI turns a slot on when a car joins the
    // traffic (activate()), and off when it leaves (deactivate()). No car is
    // added or removed while the game runs. So every index stays valid (the
    // player's car keeps its number), and the body and shape counts never
    // change. Each slot starts inactive at `restSpot`, with its body off.
    // Box2D skips a body that is off, so a free slot costs nothing.
    void addTrafficPool(PhysicsWorld& physics, std::size_t count, Vec2 restSpot);

    // The same for `count` police cars. World calls it after every other body
    // is made. Box2D numbers its bodies in the order they are made. So the
    // older bodies keep their numbers, and old runs stay the same.
    void addPolicePool(PhysicsWorld& physics, std::size_t count, Vec2 restSpot);

    [[nodiscard]] std::size_t count() const { return cars_.size(); }

    // How many of the cars are parked cars. The player may have moved some.
    [[nodiscard]] std::size_t parkedCount() const {
        return cars_.size() - traffic_.size() - police_.size();
    }

    // True if car `i` takes part in the world. A parked car always does. A
    // pool car does from activate() to deactivate(). Every query below
    // skips an inactive car, as if it were not there: nothing touches it,
    // nothing finds it, and it is never drawn. `i` must be below count().
    [[nodiscard]] bool active(std::size_t i) const { return cars_.at(i).active; }
    // What car `i` is for, active or not (see CarRole). Exactly one of the
    // three is true. A car that the player took is still a parked car here.
    [[nodiscard]] bool isParked(std::size_t i) const { return cars_.at(i).role == CarRole::Parked; }
    [[nodiscard]] bool isTraffic(std::size_t i) const {
        return cars_.at(i).role == CarRole::Traffic;
    }
    [[nodiscard]] bool isPolice(std::size_t i) const { return cars_.at(i).role == CarRole::Police; }
    // The index of every traffic car, smallest first. A loop over the pool
    // can use it instead of asking every one of the thousands of cars.
    [[nodiscard]] std::span<const std::size_t> trafficCars() const { return traffic_; }
    // The same for the police cars.
    [[nodiscard]] std::span<const std::size_t> policeCars() const { return police_; }

    // Turns traffic or police car `i` on, standing still at `at`, turned to
    // `heading`.
    // `look` picks its color (see ParkedCar::look). Like place(), it does
    // not check for solids, and it sets the previous state too. Returns
    // true if the car is on now. It does nothing, and returns false, for a
    // parked car, which is always on, and for a place or heading that is
    // not a finite number. Box2D cannot move a body there, so the car
    // stays off instead of turning on at its old spot.
    bool activate(PhysicsWorld& physics, std::size_t i, Vec2 at, float heading, std::uint32_t look);

    // Stops traffic or police car `i` and turns its body off. The car stays
    // where it was, but it is out of the world (see active()). It does
    // nothing for a parked car.
    void deactivate(PhysicsWorld& physics, std::size_t i);

    // The id of car `i`'s body. The PhysicsWorld owns the body: this is only
    // its id. Tests use it to check a body, or to break a car on purpose.
    [[nodiscard]] b2BodyId body(std::size_t i) const { return cars_.at(i).body; }

    // The other way round: the index of the car with this body, active or
    // not. std::nullopt for any other body (a person, a wall), and for a body
    // of another physics world. A shot asks it what it hit.
    [[nodiscard]] std::optional<std::size_t> indexOf(b2BodyId body) const;

    // An active car's body must be on, and an inactive car's body must be
    // off. Returns the broken rule for car `i`, or std::nullopt if its body
    // agrees. World::checkInvariants() reports it.
    [[nodiscard]] std::optional<std::string_view> bodyProblem(const PhysicsWorld& physics,
                                                              std::size_t i) const;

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
    // stepCarMotion(). Each car in `drivers` gets its driver's input: the
    // player's car, and each AI traffic car. It gets it even while it
    // sleeps: a car at rest falls asleep, and the gas must wake it.
    // A driver with a bad index, or for an inactive car, is skipped. If one
    // car is listed twice, the first entry wins.
    // Every other car has no driver, so its parking brake slows any push.
    // A sleeping car with no driver needs nothing: Box2D does not move it.
    void beforeStep(PhysicsWorld& physics, float dt, std::span<const Driver> drivers = {});

    // Call it just after the physics step. It reads where each car went.
    // Box2D lists the bodies it moved (PhysicsWorld::movedBodies()), so
    // this only looks at the few awake cars, not at all of them. An
    // inactive car's body is off, so Box2D never moves it.
    // First it moves a car that sank into a wall's corner back out (see
    // kCarMaxSink).
    void afterStep(PhysicsWorld& physics);

    // Moves car `i` at once to `at`, turned to `heading`, with `velocity`.
    // The previous state is set too, so the renderer does not glide from the
    // old place. Like World::placePlayer(), it does not check for solids.
    void place(PhysicsWorld& physics, std::size_t i, Vec2 at, float heading, Vec2 velocity);

    // Adds every awake car to `bodies`, as a body that can push the player.
    // A sleeping car does not move, so it cannot push anyone.
    void addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const;

    // The index of every awake car: each car that Box2D moved in the last
    // step and that did not fall asleep, and each car that place() woke
    // since then. Every other car stands still. The pedestrians look out
    // for these (see World::stepMovers()).
    [[nodiscard]] std::span<const std::size_t> awakeCars() const { return awake_; }

    // True if a circle touches a car. Just touching counts.
    [[nodiscard]] bool touches(Vec2 center, float radius) const;

    // True if a turned box touches a car, such as the box of a new traffic
    // car. Just touching counts, and so does a box with a value that is not
    // finite.
    [[nodiscard]] bool touchesBox(const TurnedBox& box) const;

    // The box of every car that stands still (slower than kCarStopSpeed) with
    // its center at most `reach` meters from `center`. Officers on foot run
    // around them (see stepOfficer()).
    [[nodiscard]] std::vector<TurnedBox> standingNear(const PhysicsWorld& physics, Vec2 center,
                                                      float reach) const;

    // How deep a circle reaches into the cars, in meters: the most that any
    // car's box overlaps it. 0 if it touches no car. It takes any circle, so
    // it works for the player and for any other person.
    // NaN if the center or the radius is not finite, so a check written as
    // "not within the tolerance" reports it. A car whose place is not
    // finite is skipped here. World::checkInvariants() reports that car.
    [[nodiscard]] float overlapDepth(Vec2 center, float radius) const;

    // overlapDepth() for many circles of the same radius at once: entry k
    // of the result is overlapDepth(centers[k], radius). It makes one pass
    // over the cars, not one pass for each circle. A car far from all the
    // circles is skipped with one cheap test. The world checks all its
    // pedestrians with it.
    [[nodiscard]] std::vector<float> overlapDepths(std::span<const Vec2> centers,
                                                   float radius) const;

    // Which cars nearest() may find. It never finds an inactive car.
    enum class Find : std::uint8_t {
        AnyCar,     // every active car
        NoAiDriver, // only parked cars. An AI driver keeps each traffic car,
                    // and a police car is never free, not even an empty one
    };

    // The car whose box is closest to `point`, if that box is no more than
    // `range` meters away. A point inside a box is 0 m away. When two cars
    // are equally close, the one with the lower index wins, so the answer is
    // always the same. Returns std::nullopt if no car is in range, or if
    // `point` is not finite. `find` says which cars count.
    [[nodiscard]] std::optional<std::size_t> nearest(Vec2 point, float range,
                                                     Find find = Find::AnyCar) const;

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
    // speed into it at all. Between two cars, the slide along one must not
    // head into the other either. So the result is the velocity closest to
    // `velocity` that heads into no car too fast. A circle wedged between
    // cars, with no gap left, stops.
    //
    // `solids` are the solids next to the circle (PhysicsWorld::solidsNear()).
    // Box2D slides the circle along them, and that slide must not head into
    // a car either. So when a car is in reach, the velocity also heads into
    // no solid faster than it can close the gap. With no car in reach, the
    // velocity stays as it is, and Box2D alone stops the circle at solids.
    [[nodiscard]] Vec2 limitApproach(Vec2 center, float radius, Vec2 velocity, float dt,
                                     std::span<const NearSolid> solids = {}) const;

    // One person on foot for limitApproaches(): a pedestrian, or the player.
    struct Person {
        Vec2 center;
        float radius = 0.0F;
        // The velocity the person asks for. limitApproaches() slows it.
        Vec2 velocity;
        // The solids next to the person, as for limitApproach(). It may be
        // empty. The span only looks at the caller's list, so that list
        // must outlive the call.
        std::span<const NearSolid> solids;
    };

    // limitApproach() for many people at once. It changes each person's
    // velocity in place. Like overlapDepths(), it makes one pass over all
    // the cars, not one for each person. The world limits all its
    // pedestrians and the player on foot with it, in one call.
    //
    // It also keeps the people from pushing each other into a car (#237).
    // Box2D lets one circle push another. So a person who walks into the
    // back of someone at a car's side would push them, and the car, along.
    // A person who leans on a car stops the others the way a car does:
    // they may only close the gap to them. A person leans if they can reach
    // a car in this step, or a person who leans. So a line or a crowd of
    // people cannot push a car either. People may have different sizes, so
    // the player is one of them too (#239). The player cannot push a person
    // into a car, and a person cannot push the player into one.
    // "Reach" counts pushes too. A person who stands near a car, but not at
    // it, leans when someone who heads their way could push them into it.
    // A leaner counts like a car for a person's solids: with a leaner in
    // reach, a wall's slide must not head into the leaner too fast either.
    void limitApproaches(std::span<Person> people, float dt) const;

    // Call it just after afterStep(). It stops each car at the people in
    // `people`, at the places where the step left them. A car that ended the
    // step deeper than kPersonRestDepth in someone goes back along its path,
    // to the last place where it was not. It keeps its speed, as a car that
    // Box2D stops in a sweep does.
    //
    // Box2D sweeps each car too, but it misses one case (#294, #302). It
    // moves the people first, and then sweeps the cars against their new
    // places. Say a person starts the step 9 cm ahead of a car, and comes at
    // it. That is too far away for a contact, and at the end of the step
    // they touch the spot where the car started. So the sweep starts with an
    // overlap. Then Box2D gives up on it, and the car drives its whole step
    // into the person: 6 and 9 cm in those runs.
    //
    // A car never goes back farther than its place before the step. If it was
    // deep in someone there already, it only may not get deeper. So a car
    // that drives away from a person is never held. And a person who is
    // pressed into a car that does not move toward them still sinks in, and
    // World::checkInvariants() still reports it.
    void stopAtPeople(PhysicsWorld& physics, std::span<const Person> people);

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
        bool active = true;    // in the world (see active())
        CarRole role = CarRole::Parked;
        // Set by beforeStep() for a car with a driver in this step, so the
        // car does not also get the parking brake, and a second entry for
        // it is skipped.
        bool driven = false;
    };

    // Adds `count` cars that wait, turned off, at `restSpot`. Both pools use
    // it. `slots` is the pool's list of indices, and gets the new ones.
    void addPool(PhysicsWorld& physics, std::size_t count, Vec2 restSpot, CarRole role,
                 std::vector<std::size_t>& slots);

    // Reads a new car's place from its body and adds the car to the list.
    // add() and addPool() both end with it.
    void keep(const PhysicsWorld& physics, Car car);

    std::vector<Car> cars_;
    // The cars that Box2D moves in each step, by index. Most cars sleep, so
    // this list is short, and the work for each step stays small.
    std::vector<std::size_t> awake_;
    // The index of every traffic car (see trafficCars()).
    std::vector<std::size_t> traffic_;
    // The index of every police car (see policeCars()).
    std::vector<std::size_t> police_;
    // Finds a car from its body. Box2D numbers its bodies, and the map goes
    // from that number (b2BodyId::index1) to the car's index in cars_.
    std::unordered_map<std::int32_t, std::size_t> byBody_;
};

} // namespace haganav::core
