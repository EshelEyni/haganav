#pragma once

// The pedestrians of a city (#194): a fixed pool of kMaxPedestrians people.
// Each one is a Box2D circle with a brain (walker.hpp).
//
// People appear on the sidewalks in a ring around the camera, out of view,
// and leave once they are far away (spawn_ring.hpp). In each step the brain
// picks a velocity and Box2D moves the body. So people bump into walls,
// cars, the player and each other.
//
// The PhysicsWorld owns the bodies. Like Cars, this class keeps only their
// ids, so it gets the PhysicsWorld as a parameter whenever it needs a body.
//
// This is pure logic with no raylib.

#include "core/art/mulberry32.hpp"
#include "core/fixed_timestep.hpp"
#include "core/math.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp" // MovingBody
#include "core/spawn_ring.hpp"
#include "core/walk_cycle.hpp"

#include <box2d/box2d.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

// How many pedestrians can be in the city at once. The user chose 60 for
// milestone 5. Tune it in the playtest.
inline constexpr std::size_t kMaxPedestrians = 60;

// Mass per square meter of a pedestrian's circle, the same as the player's.
// A 0.3 m circle then weighs about 70 kg, and the bigger player about
// 160 kg. So the player can push a person aside.
inline constexpr float kPedestrianDensity = 250.0F; // kg per square meter

// Seeds the random numbers that pick where people appear and who they are.
inline constexpr std::uint32_t kPedestrianSeed = 3;

// At most this many people appear in one step. So a big refill is spread
// over a few steps, and no single step does all the work.
inline constexpr std::size_t kMaxSpawnsPerStep = 2;

// On the first step the pool fills up at once, as close as this to the
// camera. The sidewalks are then not empty at the start. It takes up to
// kFirstFillTries tries: a try can miss, and the rest fill in later steps.
inline constexpr float kFirstFillInner = 15.0F; // meters
inline constexpr std::size_t kFirstFillTries = 2 * kMaxPedestrians;

// A person appears only where a circle this big is clear of solids, cars,
// the player and the other people.
inline constexpr float kPedestrianSpawnClearance = 0.6F; // meters

// A person who gave up on getting back to the network (see kReturnReach)
// leaves once they are this far past the edge of the view.
inline constexpr float kGaveUpViewMargin = 5.0F; // meters

// --- What World::checkInvariants() allows --------------------------------------

// A person's controls may ask for kPedestrianRunSpeed plus this much. It is
// room for rounding.
inline constexpr float kPedestrianSpeedTolerance = 0.01F; // meters per second

// A person counts as "pushed" when Box2D moved them farther from the spot
// their controls aimed at than this speed allows in one step. A push from
// behind moves them faster. A wall or a standing player in the way moves
// them slower, or to the side. All three count. So does any car that the
// world's limit (see beforeStep()) keeps them out of.
inline constexpr float kPushedSpeed = 1.0F; // meters per second

// A push excuses a person for being off the sidewalk this long.
inline constexpr int kPushedMemorySteps = 2 * kSimHz;

// A person who walks, waits or crosses stays this close to the network. A
// person walks kKeepRight (0.4 m) off the line, so this leaves 0.4 m spare.
inline constexpr float kSidewalkReach = 0.8F; // meters

// No person may be farther than the despawn distance plus this from the
// center of the last spawn and despawn pass. A person can move a little in
// the step after that pass, and a car can throw them. 10 m is plenty.
inline constexpr float kDespawnSlack = 10.0F; // meters

class Pedestrians {
public:
    // A test the world passes in: true if a circle touches a solid, a car
    // or the player. A new person must keep clear of all of them.
    using Blocked = std::function<bool(Vec2 center, float radius)>;
    // Another test the world passes in. It slows the velocities that would
    // take a person into a car: a person cannot push a car. velocities[k]
    // belongs to the person at centers[k] (see Cars::limitApproaches()).
    using LimitMoves =
        std::function<void(std::span<const Vec2> centers, std::span<Vec2> velocities)>;

    // Adds one body for each of the kMaxPedestrians slots to `physics`. Every
    // slot starts inactive, with its body turned off at `restSpot`. Box2D
    // skips a body that is off, so a free slot costs nothing. Call it after
    // every static shape (see PhysicsWorld::addStaticBody()). People walk
    // on `network`. They appear on its sidewalk and corner links, never on
    // a crossing, which is in the road.
    Pedestrians(PhysicsWorld& physics, WalkNetwork network, Vec2 restSpot);

    // The size of the pool, active or not.
    [[nodiscard]] std::size_t count() const { return slots_.size(); }
    // How many people are in the world right now.
    [[nodiscard]] std::size_t activeCount() const;
    // True if the network has a sidewalk or corner link, so people can
    // appear somewhere.
    [[nodiscard]] bool hasSidewalks() const { return !spawnLines_.links.empty(); }

    // Pedestrian `i`, now and one step ago, so the renderer can interpolate.
    // `i` must be below count(). The functions use .at(), so a bigger index
    // throws std::out_of_range instead of reading memory it should not.
    // An inactive slot keeps the values of its last step.
    [[nodiscard]] bool active(std::size_t i) const { return slots_.at(i).active; }
    [[nodiscard]] Vec2 position(std::size_t i) const { return slots_.at(i).position; }
    [[nodiscard]] Vec2 previousPosition(std::size_t i) const {
        return slots_.at(i).previousPosition;
    }
    // Radians: 0 points east, pi/2 points north.
    [[nodiscard]] float facing(std::size_t i) const { return slots_.at(i).facing; }
    [[nodiscard]] float previousFacing(std::size_t i) const { return slots_.at(i).previousFacing; }
    // The legs and arms. The cycle moves with the distance the body really
    // moved, as the player's does. So a person who leans on a wall does not
    // walk on the spot.
    [[nodiscard]] WalkState walk(std::size_t i) const { return slots_.at(i).walk; }
    [[nodiscard]] WalkState previousWalk(std::size_t i) const { return slots_.at(i).previousWalk; }
    // How far the person has fallen: 0 standing, 1 lying (see downAmount()).
    [[nodiscard]] float down(std::size_t i) const { return downAmount(slots_.at(i).walker); }
    // A random number that picks the person's clothes (pedestrianColors()).
    [[nodiscard]] std::uint32_t look(std::size_t i) const { return slots_.at(i).look; }
    // What the brain is doing.
    [[nodiscard]] WalkerState state(std::size_t i) const { return slots_.at(i).walker.state; }
    // How fast the controls asked person `i` to move in the last step, in
    // meters per second.
    [[nodiscard]] float controlSpeed(std::size_t i) const;

    // Call it just before the physics step. It removes people who are too
    // far from `view.center`, adds new ones in the spawn ring, and gives
    // each active person the velocity their brain asks for, after `limit`
    // has slowed it.
    // On the first call the pool fills up at once, from kFirstFillInner
    // out. Later calls add at most kMaxSpawnsPerStep people.
    void beforeStep(PhysicsWorld& physics, SpawnView view, const Blocked& blocked,
                    const LimitMoves& limit, float dt);

    // Call it just after the physics step. It reads where each active body
    // went, moves the walk cycles on, and notes who was pushed.
    void afterStep(const PhysicsWorld& physics, float dt);

    // Moves active person `i` at once to `at` and stops them. Like
    // World::placePlayer(), it does not check for solids. The brain notices
    // in the next step that the person is off their place, and walks them
    // back. Tests use it. It does nothing for an inactive slot.
    void place(PhysicsWorld& physics, std::size_t i, Vec2 at);

    // Adds every active person to `bodies`, as a body that can push the
    // player.
    void addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const;

    // True if a circle touches an active person. Just touching counts.
    [[nodiscard]] bool touches(Vec2 center, float radius) const;

    // --- Checks for World::checkInvariants() ---

    // An active person's body must be on, and an inactive one's must be
    // off. Returns the broken rule for person `i`, or std::nullopt.
    [[nodiscard]] std::optional<std::string_view> bodyProblem(const PhysicsWorld& physics,
                                                              std::size_t i) const;
    // True if person `i` walks, waits or crosses, was not pushed in the
    // last kPushedMemorySteps steps, and is farther than kSidewalkReach from
    // the network.
    [[nodiscard]] bool leftSidewalk(std::size_t i) const;
    // True if person `i` is farther than the despawn distance plus
    // kDespawnSlack from the center of the last step's spawn ring.
    [[nodiscard]] bool pastDespawn(std::size_t i) const;

private:
    struct Slot {
        // The PhysicsWorld owns the body. This is only its id.
        b2BodyId body{};
        bool active = false;
        Walker walker;
        // This person's own random numbers, for the brain's choices.
        Mulberry32 rng{0};
        std::uint32_t look = 0;
        Vec2 position;
        Vec2 previousPosition;
        float facing = 0.0F;
        float previousFacing = 0.0F;
        WalkState walk;
        WalkState previousWalk;
        Vec2 control; // the velocity the brain asked for in the last step
        int pushedStepsLeft = 0;
    };

    // The lines where people may appear: every sidewalk and corner link.
    // Line k of the sampler is link links[k] of the network.
    struct SpawnLines {
        std::vector<std::size_t> links;
        SpawnSampler sampler;
    };
    [[nodiscard]] static SpawnLines findSpawnLines(const WalkNetwork& network);

    // Removes the people who are too far away, or who gave up and are out
    // of view.
    void despawn(PhysicsWorld& physics, const SpawnRing& ring, float viewRadius);
    // Adds people between `inner` and `outer` from the spawn center, into
    // free slots. It makes `tries` tries, or stops when the pool is full.
    // Each try adds at most one person.
    void spawn(PhysicsWorld& physics, float inner, float outer, const Blocked& blocked,
               std::size_t tries);
    // True if the person in `slot` stands still in Return, because no
    // network point is within kReturnReach.
    [[nodiscard]] bool gaveUp(const Slot& slot) const;

    WalkNetwork network_;
    SpawnLines spawnLines_;
    std::vector<Slot> slots_;
    // Picks where people appear and who they are.
    Mulberry32 rng_{kPedestrianSeed};
    bool filled_ = false; // true once the first step filled the pool
    // The center and ring of the last spawn and despawn pass.
    Vec2 spawnCenter_;
    SpawnRing ring_;
};

} // namespace haganav::core
