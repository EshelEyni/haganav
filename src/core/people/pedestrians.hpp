#pragma once

// The pedestrians of a city (#194): a fixed pool of kMaxPedestrians people.
// Each one is a Box2D circle with a brain (walker.hpp).
//
// People appear on the sidewalks in a ring around the camera, out of view,
// and leave once they are far away (spawn_ring.hpp). In each step the brain
// picks a velocity and Box2D moves the body. So people bump into walls,
// cars, the player and each other. People wait at crossings for the cars,
// step out of the way of a fast car or the running player, and a car that
// hits them fast knocks them down, or kills them (car_awareness.hpp). A person
// who hears a shot runs away, and a person with no health left dies (#343).
//
// The PhysicsWorld owns the bodies. Like Cars, this class keeps only their
// ids, so it gets the PhysicsWorld as a parameter whenever it needs a body.
//
// This is pure logic with no raylib.

#include "core/art/mulberry32.hpp"
#include "core/combat/health.hpp"
#include "core/fixed_timestep.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp" // MovingBody
#include "core/spawn_ring.hpp"
#include "core/walk_cycle.hpp"

#include <box2d/box2d.h>

#include <array>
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
// camera. The sidewalks are then not empty at the start. The same happens
// after refill(). It takes up to kFirstFillTries tries: a try can miss, and
// the rest fill in later steps.
inline constexpr float kFirstFillInner = 15.0F; // meters
inline constexpr std::size_t kFirstFillTries = 2 * kMaxPedestrians;

// A person appears only where a circle this big is clear of solids, cars,
// the player and the other people.
inline constexpr float kPedestrianSpawnClearance = 0.6F; // meters

// A person who gave up on getting back to the network (see kReturnReach)
// leaves once they are this far past the edge of the view.
inline constexpr float kGaveUpViewMargin = 5.0F; // meters

// People this close to the shooter hear a shot. So do people this close to
// the place where it hit something. All of them run away from the shooter.
inline constexpr float kShotHeardRange = 30.0F; // meters
inline constexpr float kHitHeardRange = 10.0F;  // meters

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

// After a knockdown, the same person cannot be knocked down again for this
// many steps (2 s).
// Today this limit never acts on its own. A knocked person lies down for
// kDownSeconds (3 s), longer than the limit, and a person who lies down
// cannot be knocked down again. The limit keeps the 2 s rule true if the
// time on the ground ever gets shorter than 2 s.
inline constexpr int kKnockCooldownSteps = 2 * kSimHz;

// A person who walks, waits or crosses stays this close to the network. A
// person walks kKeepRight (0.4 m) off the line, so this leaves 0.4 m spare.
inline constexpr float kSidewalkReach = 0.8F; // meters

// No person may be farther than the despawn distance plus this from the
// center of the last spawn and despawn pass. A person can move a little in
// the step after that pass, and a car can throw them. 10 m is plenty.
inline constexpr float kDespawnSlack = 10.0F; // meters

// No car may sink into a person by more than kCarOverlapTolerance. But the
// player's car can push a person into another car. A person is light, and
// Box2D lets a light body squeezed between two heavy cars sink into one of
// them: 29 cm in a test. The player started that pile-up, so it is not the
// other car's fault. AI cars get a similar excuse for a crash
// (kCrashExcuseSteps). For this long after the moving player's car touches a
// person, the other cars may sink into them. The player's car itself may not.
// It is a bullet, so it stops at the person's side.
// The time is short on purpose. The brain sets each person's velocity again
// in every step, so a person never flies on once the car lets go. In tests the
// deep sink ended at most one step after the last touch, so 0.5 s leaves
// plenty of room. A longer time would hide real faults. A person the car
// knocks down lies on the road for kDownSeconds (3 s). An AI car that presses
// them into a parked car then must still be reported.
inline constexpr int kPlayerHitExcuseSteps = kSimHz / 2;

class Pedestrians {
public:
    // A test the world passes in: true if a circle touches a solid, a car
    // or the player. A new person must keep clear of all of them.
    using Blocked = std::function<bool(Vec2 center, float radius)>;
    // Another test the world passes in. It slows the velocities that would
    // take a person into a car, or into someone who leans on a car: people
    // cannot push a car. velocities[k] belongs to the person at centers[k]
    // (see Cars::limitApproaches()). The world puts the player on foot into
    // the same limit, so nobody pushes a car through the player either.
    using LimitMoves =
        std::function<void(std::span<const Vec2> centers, std::span<Vec2> velocities)>;

    // What the people see of the cars and the player in one step (#198).
    struct Lookout {
        // Every car that moves in this step: its box now, and the velocity
        // it moves at.
        std::span<const CarView> cars;
        // The player on foot, as a threat. nullopt while the player drives:
        // the player's car is in `cars` then.
        std::optional<Threat> player;
        // True if an active car's box touches the box, moving or not. A car
        // left standing on a crossing blocks it. An empty test finds no car.
        std::function<bool(const TurnedBox&)> carTouches;
    };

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
    // True while the person runs from a shot (see kFleeSeconds).
    [[nodiscard]] bool flees(std::size_t i) const { return slots_.at(i).walker.fleeTimer > 0.0F; }
    // Each new person starts with full health. A wounded person does not heal.
    [[nodiscard]] const Health& health(std::size_t i) const { return slots_.at(i).health; }
    // Who person `i` is: 1 for the first person of the pool, then 2, and so on.
    // No two people ever share an id, but a slot is used again. So remember a
    // person by id, not by slot. A free slot gives 0, which means nobody.
    [[nodiscard]] std::uint32_t id(std::size_t i) const { return slots_.at(i).id; }
    // The index of the person with this body, active or not. std::nullopt
    // for any other body (a car, the player), and for a body of another
    // physics world. A shot asks it whom it hit.
    [[nodiscard]] std::optional<std::size_t> indexOf(b2BodyId body) const;
    // How fast the controls asked person `i` to move in the last step, in
    // meters per second.
    [[nodiscard]] float controlSpeed(std::size_t i) const;

    // Call it just before the physics step. It removes people who are too
    // far from `view.center`, adds new ones in the spawn ring, and gives
    // each active person the velocity their brain asks for, after `limit`
    // has slowed it.
    // The brain sees the threats near the person (threatsNear()). A person
    // who waits at a crossing sees it clear when no car touches its strip
    // (`lookout.carTouches`) and none is coming (carComing()). A person
    // that afterStep() found knocked down falls.
    // On the first call, and on the first one after refill(), the pool fills
    // up at once, from kFirstFillInner out. Other calls add at most
    // kMaxSpawnsPerStep people.
    void beforeStep(PhysicsWorld& physics, SpawnView view, const Blocked& blocked,
                    const LimitMoves& limit, const Lookout& lookout, float dt);

    // Makes the next beforeStep() fill the pool at once, as the very first one
    // did. The world calls it when the camera jumps to another part of the
    // city. New people may then appear in view, so use it only when the
    // player cannot see the street.
    void refill() { filled_ = false; }

    // Call it just after the physics step. It reads where each active body
    // went, moves the walk cycles on, and notes who was pushed.
    // It also checks each person against `cars`: their boxes after the
    // step, with the velocities they had in it. A car that hit a person
    // faster than kKnockSpeed (see hardestHit()) knocks them down, unless
    // they lie down already or fell less than kKnockCooldownSteps ago.
    // A hit faster than kCarKillSpeed takes all their health instead, also
    // from a person who lies down. It is no knockdown. The person stays in the
    // world, with no health left, until kill().
    // The person's own speed in that check is how fast they really moved
    // in the step before.
    void afterStep(const PhysicsWorld& physics, std::span<const CarView> cars, float dt);

    // The people whom the player's car knocked down in the last afterStep(),
    // by slot. The next afterStep() changes the list. Read it in the same step:
    // a person may die at its end, and their slot may then go to someone else.
    [[nodiscard]] std::span<const std::size_t> knockedByPlayer() const { return knockedByPlayer_; }

    // The car the player drives: where it is now, and its body.
    struct PlayerCar {
        TurnedBox box;
        b2BodyId body{};
    };
    // Call it just after afterStep(). `playerCar` is the car the player
    // drives, if it moved in this step. Pass std::nullopt on foot or for a
    // car that stood still. Each active person that the box touches, within
    // kKnockTouchMargin, gets kPlayerHitExcuseSteps. So does a person whom
    // the car pushed in the step, wherever they are now: a fast car can throw
    // them farther than that inside one step (#283). For everyone else, the
    // count runs down by one step.
    void notePlayerCar(const PhysicsWorld& physics, const std::optional<PlayerCar>& playerCar);
    // That rule for one person: how many steps of the excuse are left after
    // this one. `left` is how many there were, and the person with this body
    // stands at `at`. Officers use it too.
    [[nodiscard]] static int hitExcuseLeft(int left, const PhysicsWorld& physics, b2BodyId body,
                                           Vec2 at, const std::optional<PlayerCar>& playerCar);

    // Takes `damage` points of health from person `i` (see harm() in
    // health.hpp). A person with none left stays in the world until kill().
    // `by` is the cause. If this takes the last of their health, it is also the
    // cause of death. More harm in the same step never changes that.
    void harm(std::size_t i, float damage, HarmedBy by);
    // What took the last of person `i`'s health. Nobody while they live, and
    // for a free slot. So ask before kill().
    [[nodiscard]] HarmedBy killedBy(std::size_t i) const { return slots_.at(i).killedBy; }
    // Replaces the health of person `i`. The game never does this. Tests use
    // it to kill someone at once, or to break the health rule.
    void setHealth(std::size_t i, const Health& health) { slots_.at(i).health = health; }

    // Everyone near the shot hears it (see kShotHeardRange and
    // kHitHeardRange). `hit` is where the shot hit something, or
    // std::nullopt if it hit nothing. The brains hear of it in the next
    // step. They always run from the shooter, never from the place of the hit
    // (see WalkerSurroundings::danger).
    void hearShot(Vec2 shooter, std::optional<Vec2> hit);

    // Takes person `i` out of the world and frees the slot, as if they had
    // walked far away. A new person can appear in it, out of view. It does
    // nothing for an inactive slot.
    // Call it at the end of a step, once the traffic has seen everyone. The
    // traffic reads hitByPlayer(), and a free slot always gives false there.
    void kill(PhysicsWorld& physics, std::size_t i);
    // How many people have died since the pool was made.
    [[nodiscard]] std::uint64_t kills() const { return kills_; }
    // How many of them died of this cause.
    [[nodiscard]] std::uint64_t killsBy(HarmedBy cause) const {
        return killsBy_.at(static_cast<std::size_t>(cause));
    }
    [[nodiscard]] std::uint64_t killsByAiCars() const { return killsBy(HarmedBy::AiCar); }
    [[nodiscard]] std::uint64_t killsByPlayer() const { return killsBy(HarmedBy::Player); }

    // How many knockdowns there have been since the pool was made.
    [[nodiscard]] std::uint64_t knockdowns() const { return knockdowns_; }

    // Moves active person `i` at once to `at` and stops them. Like
    // World::placePlayer(), it does not check for solids. The brain notices
    // in the next step that the person is off their place, and walks them
    // back. Tests use it. It does nothing for an inactive slot.
    void place(PhysicsWorld& physics, std::size_t i, Vec2 at);

    // Where the body of every active person is now. The world asks right
    // after the physics step, before afterStep() has read the new places
    // (see World::stopCarsAtPeople()).
    [[nodiscard]] std::vector<Vec2> bodyPlaces(const PhysicsWorld& physics) const;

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
    // True if the moving player's car touched active person `i` in the last
    // kPlayerHitExcuseSteps steps (see notePlayerCar()). Then other cars
    // may sink into them, but the player's car still may not.
    [[nodiscard]] bool hitByPlayer(std::size_t i) const;

private:
    struct Slot {
        // The PhysicsWorld owns the body. This is only its id.
        b2BodyId body{};
        bool active = false;
        std::uint32_t id = 0; // see id()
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
        // The velocity the body really had in the step before the last one:
        // how far it moved, over the step's time. The knock check uses it.
        Vec2 motion;
        int pushedStepsLeft = 0;
        // A car knocked the person down in the last step. The brain hears
        // of it in the next one.
        bool knocked = false;
        int knockStepsLeft = 0; // until the next knockdown may happen
        // Steps left in which other cars may sink into the person, after
        // the moving player's car touched them (kPlayerHitExcuseSteps).
        int playerHitStepsLeft = 0;
        Health health;
        HarmedBy killedBy = HarmedBy::Nobody; // see killedBy()
        // The shooter's place, if the person heard a shot in the last step.
        // As with a knock, the brain hears of it in the next one.
        std::optional<Vec2> danger;
    };

    // The lines where people may appear: every sidewalk and corner link.
    // Line k of the sampler is link links[k] of the network.
    struct SpawnLines {
        std::vector<std::size_t> links;
        SpawnSampler sampler;
    };
    [[nodiscard]] static SpawnLines findSpawnLines(const WalkNetwork& network);

    // Takes health from the person in `slot`. The first cause of death stays.
    static void harmPerson(Slot& slot, float damage, HarmedBy by);
    // Forgets the last person in the slot: their id, and all that happened to
    // them. What the renderer reads (the place, the facing and so on) stays as
    // it is.
    static void forgetPerson(Slot& slot);
    // Takes the person in `slot` out of the world. The slot is then free.
    static void freeSlot(PhysicsWorld& physics, Slot& slot);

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
    // True if no car stands on crossing link `link` and none is coming. A
    // link that is not a crossing, or out of range, is clear.
    [[nodiscard]] bool crossingClear(std::size_t link, const Lookout& lookout) const;

    WalkNetwork network_;
    SpawnLines spawnLines_;
    std::vector<Slot> slots_;
    // Picks where people appear and who they are.
    Mulberry32 rng_{kPedestrianSeed};
    bool filled_ = false; // true once a step filled the pool (see refill())
    std::uint64_t knockdowns_ = 0;
    std::uint64_t kills_ = 0;
    // The deaths of each cause. The index is the HarmedBy value.
    std::array<std::uint64_t, kHarmedByCount> killsBy_{};
    std::uint32_t lastId_ = 0; // the id of the newest person
    std::vector<std::size_t> knockedByPlayer_;
    // The center and ring of the last spawn and despawn pass.
    Vec2 spawnCenter_;
    SpawnRing ring_;
};

} // namespace haganav::core
