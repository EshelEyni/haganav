#pragma once

#include "core/art/mulberry32.hpp"
#include "core/camera_rig.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/clinic.hpp"
#include "core/combat/fallen.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/people/pedestrians.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/police/officers.hpp"
#include "core/police/orders.hpp"
#include "core/police/trail.hpp"
#include "core/police/wanted.hpp"
#include "core/traffic/traffic.hpp"
#include "core/walk_cycle.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace haganav::core {

// A building in the test scene: a box standing on the ground.
struct Building {
    Vec2 center;      // meters
    Vec2 size;        // full width (east-west) and depth (north-south), meters
    float height = 0; // meters
    int paletteIndex = 0;
};

// Half the side of the square test area, in meters.
inline constexpr float kTestAreaHalfSize = 120.0F;

// Thickness of the walls just outside the test area, in meters.
// Physics and drawing both use it, so they always match.
inline constexpr float kTestWallThickness = 2.0F;

// Where the player starts in the test scene: the crossroads in the middle,
// with blocks on all four corners. A test proves it is clear of every box.
inline constexpr Vec2 kTestPlayerStart{0.0F, 0.0F};

// How far the player may sink into a solid before checkInvariants()
// complains, in meters.
// Box2D sweeps the player along its path when it walks or runs (see
// kPlayerSafetyFactor), so it stops about 5 mm into a wall. The deepest sink
// measured, on test walls and in a long Rosh HaAyin run, was about 6 mm.
// 5 cm leaves room for odd corners in a city. Before the sweep, a runner
// sank up to about 10 cm. Anything deeper than 5 cm means the player really
// got inside a solid.
// Cars use the same tolerance: their box, made this much smaller on every
// side, must not touch a solid (see World::checkInvariants()).
inline constexpr float kSolidOverlapTolerance = 0.05F;

// The gun's random numbers start from this seed. The gun has its own stream,
// so a shot that nobody hears never changes what the people or the traffic do.
inline constexpr std::uint32_t kWeaponSeed = 4;

// Dropped cash has its own random numbers too, for the same reason: a death
// never changes what the people, the traffic or the gun draw next.
inline constexpr std::uint32_t kCashSeed = 5;

// A shot leaves only when the player faces the aim to within this angle, in
// radians: about 11 degrees. So the gun never fires sideways.
inline constexpr float kFireFacingSlack = 0.2F;

// How long the player keeps facing the aim after the last shot: 0.5 s. The
// player can walk any way meanwhile.
inline constexpr int kAimHoldSteps = kSimHz / 2;

// How long the player remembers a quick click after the button is up: 0.5 s.
// The shot leaves as soon as the player faces the point. A half turn takes
// about 15 steps. It takes up to 29 when the player starts to run right after
// a click close by, because the way to the point then turns too. That is for a
// player who keeps running one way. One who also changes direction may need
// longer, and then the click is forgotten.
inline constexpr int kClickMemorySteps = kSimHz / 2;

// How many steps a shot stays in World::shots(). The renderer draws it then.
inline constexpr int kShotShownSteps = 3;

// A dead person goes once they lie this far past the edge of the view. The
// drawn figure is about 2.3 m long, so it is all out of view by then.
inline constexpr float kFallenViewMargin = 5.0F; // meters

// How much of a shot's path may lie inside a solid before checkInvariants()
// complains, in meters. Box2D stops the shot and the CollisionMap measures
// it, and the two round a little differently. Box2D also leaves out
// triangles that are too thin for it. Every garden wall is thicker than this.
inline constexpr float kShotSolidTolerance = 0.1F;
static_assert(kShotSolidTolerance < kWallThickness,
              "a shot through a garden wall must break the rule");

// How long the player lies on the ground once their health runs out: 3 s.
inline constexpr int kPlayerDownSteps = 3 * kSimHz;

// How long an arrested player stands there before they wake up at the police
// station: 2 s.
inline constexpr int kArrestedSteps = 2 * kSimHz;

// The player is out of the game for a while: they lie on the ground, or they
// are under arrest. One value holds both cases, so they can never be both.
struct PlayerOut {
    WakeKind goesTo = WakeKind::Clinic; // a clinic: they lie. A station: under arrest.
    int steps = 0;                      // for how many steps by now
};

// How long a player who goes to this kind of place is out.
[[nodiscard]] constexpr int maxStepsOut(WakeKind goesTo) {
    return goesTo == WakeKind::Clinic ? kPlayerDownSteps : kArrestedSteps;
}

// What happened when the player last woke up at a clinic or a police station.
struct WakeVisit {
    WakeKind kind = WakeKind::Clinic;
    Vec2 at;                // where the player woke up
    int fee = 0;            // what the clinic took, or the fine, in shekels
    std::uint64_t tick = 0; // World::tick() before the step of the move
    // True if the spot was clear of solids, cars and people. The world looks
    // at the start of the step, before anything moves. checkInvariants()
    // reports a spot that was not.
    bool clear = true;
};

// After a car hurt the player on foot, no car hurts them again for 1 s. One
// hit often touches the player in several steps, and it must count once.
inline constexpr int kPlayerHitCooldownSteps = kSimHz;

// What a shot hit.
enum class ShotTarget : std::uint8_t {
    Nothing, // it flew its whole range
    Solid,   // a building, a wall, a trunk, a pole or the city edge, or the test crate
    Car,
    Person,
};

// One shot of the gun. It is a straight line, and it arrives in the same step.
struct Shot {
    Vec2 from; // the player's center
    Vec2 to;   // where it stopped
    ShotTarget target = ShotTarget::Nothing;
    int age = 0; // steps since it was fired, 0 to kShotShownSteps - 1
};

// What a weapon spot said to the last press of the buy key there.
struct BuyReport {
    BuyAnswer answer = BuyAnswer::Bought;
    std::uint64_t tick = 0; // World::tick() before the step of the press
};

// How long ago PoliceOrders::aim is: 15 steps (0.25 s). Guns aim where the
// player was then, so a player who keeps moving is harder to hit.
inline constexpr std::size_t kAimDelaySteps = kSimHz / 4;

// A person who is calling the police, now and one step ago.
struct Caller {
    Vec2 position;
    Vec2 previousPosition;
    float facing = 0.0F; // radians
    float previousFacing = 0.0F;
    // How far a car knocked them down: 0 standing, 1 lying flat. People also
    // call from the ground.
    float down = 0.0F;
};

// The whole game state. It runs in one of two modes:
// - Test scene: some box buildings, walls, a few parked cars, and one
//   bouncing physics crate.
// - City: a loaded city map with its parked cars (placeParkedCars()), its
//   AI traffic (Traffic) and its pedestrians (Pedestrians). The player can
//   walk the whole map.
// In both, the player walks on foot and can get into any parked car with E.
// The camera follows the player, or the car the player drives. Both also
// hold a pool of kMaxTrafficCars traffic cars, all inactive at the start.
// In a city, the traffic turns them on and drives them. A city also holds
// kMaxPoliceCars police cars, and kMaxOfficers officers to sit in them. They
// are inactive, and nothing turns them on yet.
class World {
public:
    // The test scene.
    World();

    // A city. `props` are the garden walls, plants and lamps placed on this
    // map (placeCityProps). Their walls, trunks and poles become solid. Leave
    // `props` out for a city of buildings only, as many tests do. The world
    // copies what it needs and keeps no reference to `map` or `props`.
    explicit World(const CityMap& map, const CityProps& props = {});

    // Advances the world by exactly one fixed simulation step:
    // A player who lay down for kPlayerDownSteps first wakes up at a clinic, and
    // one who was under arrest for kArrestedSteps at a police station.
    // E then gets the player in or out of a car. Then the input sets the
    // velocity of the player on foot, or drives the player's car. In a
    // city, AI cars and pedestrians far from the camera leave, new ones
    // appear, each AI car's agent drives it, and each person's brain picks
    // a velocity. Then physics moves everything. At the end of the step the
    // player turns and fires, the dead leave the street and drop cash, the
    // player picks up what lies near and may buy something, the law looks at
    // what the player did, and the camera glides toward the player.
    // While the player drives, the camera looks a little ahead of the car
    // and rises as it speeds up (see "The driving camera" in camera_rig.hpp).
    // In free camera the move input pans the camera. The player gets no move
    // and no drive input then, and E, B, V and the gun do nothing.
    // While the player is out (see playerOut()), only the camera's controls work.
    void update(const InputState& input);

    [[nodiscard]] std::uint64_t tick() const { return tick_; }
    // Test scene buildings. Empty in city mode (the renderer draws the map).
    [[nodiscard]] std::span<const Building> buildings() const { return buildings_; }

    // The rectangle the camera may move in, in meters.
    [[nodiscard]] Vec2 areaMin() const { return areaMin_; }
    [[nodiscard]] Vec2 areaMax() const { return areaMax_; }

    // Camera state now and one step ago, so the renderer can interpolate.
    [[nodiscard]] Vec2 cameraFocus() const { return cameraFocus_; }
    [[nodiscard]] Vec2 previousCameraFocus() const { return previousCameraFocus_; }
    [[nodiscard]] float cameraDistance() const { return cameraDistance_; }
    [[nodiscard]] float previousCameraDistance() const { return previousCameraDistance_; }
    // The distance the mouse wheel picked. While the player drives, the
    // camera rises above it with the car's speed (speedZoomDistance()).
    // On foot and in free camera, the camera glides back down to it.
    [[nodiscard]] float cameraBaseDistance() const { return cameraBaseDistance_; }

    // Moves the camera to look at the ground point `focus` from `distance`
    // meters away. The camera looks straight down, so the distance is also
    // its height. The focus stays inside the area and the distance stays
    // inside the zoom limits. The move is instant: the previous state is set
    // too, so the renderer does not glide from the old place.
    // The distance also becomes the base distance, and the zoom forgets any
    // speed it showed. A driving player's camera then rises from there again.
    // --look-at and --camera-height use it before the first step.
    // On the next step the camera glides back to the player, unless the free
    // camera is on.
    void placeCamera(Vec2 focus, float distance);

    // The free camera is a debug mode. It stops following the player, and the
    // move input pans it instead. The player stands still. Zoom still works.
    // --look-at turns it on, so a screenshot shows the place the agent asked
    // for, wherever the player is. In play, F3 switches it on and off.
    void setFreeCamera(bool on) { freeCamera_ = on; }
    [[nodiscard]] bool freeCamera() const { return freeCamera_; }

    // The player, now and one step ago, so the renderer can interpolate.
    // Position is in meters. Facing is in radians: 0 points east, pi/2
    // points north (see turnToward() in player.hpp). While the player
    // drives, these are the car's center and heading. So the camera, the
    // street plate and the minimap follow the car with no change of their own.
    [[nodiscard]] Vec2 playerPosition() const { return playerPosition_; }
    [[nodiscard]] Vec2 previousPlayerPosition() const { return previousPlayerPosition_; }
    [[nodiscard]] float playerFacing() const { return playerFacing_; }
    [[nodiscard]] float previousPlayerFacing() const { return previousPlayerFacing_; }
    // The player's walk cycle, now and one step ago (see walk_cycle.hpp).
    // It stays in the neutral pose while the player drives.
    [[nodiscard]] WalkState playerWalk() const { return playerWalk_; }
    [[nodiscard]] WalkState previousPlayerWalk() const { return previousPlayerWalk_; }

    // Moves the player at once to `at`, standing still on foot. A player in
    // a car leaves it, and the car stays where it is. The previous state is
    // set too, so the renderer does not glide from the old place. A camera
    // that follows the player jumps along.
    // It does not check for solids. --player-at goes through
    // placeStartPlayer() in spawn.hpp, which finds a free spot first.
    void placePlayer(Vec2 at);

    // True if a circle touches a solid: a building, a garden wall, a trunk,
    // a pole or the city edge in a city, a box or the walls in the test scene. Just touching
    // counts, and so does a center that is not finite (see CollisionMap::overlaps()).
    // Cars do not count here. touchesCar() asks about them.
    [[nodiscard]] bool touchesSolid(Vec2 center, float radius) const;

    // The question for a car's box: does it touch a solid that stops a car?
    // In a city that is a building, a garden wall or the city edge. Trunks
    // and poles do not count, because a car drives through them (see
    // SolidFilter in collision_map.hpp). In the test scene it is a box or the
    // walls. Just touching counts, and so does a box with a value that is
    // not finite.
    [[nodiscard]] bool carTouchesSolid(const TurnedBox& box) const;

    // True if a circle touches a car. Just touching counts. Start spots and,
    // later, the spot where the player gets out of a car must be clear of
    // cars too.
    [[nodiscard]] bool touchesCar(Vec2 center, float radius) const {
        return cars_.touches(center, radius);
    }

    // The cars, now and one step ago, so the renderer can interpolate.
    // Heading is in radians, like the player's facing: 0 points east, pi/2
    // points north. `i` must be below carCount(). A bigger index throws
    // std::out_of_range.
    [[nodiscard]] std::size_t carCount() const { return cars_.count(); }
    [[nodiscard]] Vec2 carPosition(std::size_t i) const { return cars_.position(i); }
    [[nodiscard]] Vec2 previousCarPosition(std::size_t i) const {
        return cars_.previousPosition(i);
    }
    [[nodiscard]] float carHeading(std::size_t i) const { return cars_.heading(i); }
    [[nodiscard]] float previousCarHeading(std::size_t i) const { return cars_.previousHeading(i); }
    // A random number that picks the car's color.
    [[nodiscard]] std::uint32_t carLook(std::size_t i) const { return cars_.look(i); }
    // True if car `i` takes part in the world (see Cars::active()). Only
    // active cars are drawn. Parked cars are always active.
    [[nodiscard]] bool carActive(std::size_t i) const { return cars_.active(i); }
    // True if Box2D moves car `i` in each step. A parked car sleeps until
    // something touches it. Tests use it.
    [[nodiscard]] bool carAwake(std::size_t i) const { return physics_.awake(cars_.body(i)); }
    // What car `i` is for (see CarRole). First come the parked cars. Then
    // come the kMaxTrafficCars slots of the traffic pool, and in a city the
    // kMaxPoliceCars slots of the police pool. "Not traffic" does not mean
    // "parked": ask carIsParked().
    [[nodiscard]] bool carIsParked(std::size_t i) const { return cars_.isParked(i); }
    [[nodiscard]] bool carIsTraffic(std::size_t i) const { return cars_.isTraffic(i); }
    [[nodiscard]] bool carIsPolice(std::size_t i) const { return cars_.isPolice(i); }
    // How many of the cars are parked cars, without both pools.
    [[nodiscard]] std::size_t parkedCarCount() const { return cars_.parkedCount(); }
    // The id of car `i`'s body. Tests use it to check that the police cars
    // are the last bodies (see Cars::addPolicePool()).
    [[nodiscard]] b2BodyId carBody(std::size_t i) const { return cars_.body(i); }

    // The car the player sits in, or std::nullopt on foot.
    // E next to a car with no driver gets the player in (see kEnterRange in
    // cars.hpp). That steals the car. An active traffic car always has its
    // AI driver, so E ignores it. E ignores every police car too. E in a car
    // slower than kMaxExitSpeed gets the player out, beside the driver's door
    // if that spot is free.
    [[nodiscard]] std::optional<std::size_t> playerCar() const { return playerCar_; }

    // Moves car `i` at once to `at`, turned to `heading`, and gives it
    // `velocity`. Like placePlayer(), it does not check for solids. Tests use
    // it to put a car in a wall or to throw it.
    void placeCar(std::size_t i, Vec2 at, float heading, Vec2 velocity = {});

    // Turns traffic or police car `i` on, standing still at `at`, or off
    // again (see Cars::activate() and Cars::deactivate()). Neither does
    // anything for a parked car. Like placeCar(), activateCar() does not
    // check for solids.
    // In a city the traffic turns its own pool cars on and off by itself. A
    // car turned on here has no AI driver, so it stands still with its
    // parking brake on. A traffic car still leaves once it is far from the
    // camera. A police car stays until deactivateCar().
    void activateCar(std::size_t i, Vec2 at, float heading, std::uint32_t look);
    void deactivateCar(std::size_t i);

    // Turns car `i`'s body on or off, and leaves the car's active flag as
    // it is. The game never does this. Tests use it to break the rule that
    // the two agree (see Cars::bodyProblem()).
    void setCarBodyOn(std::size_t i, bool on);

    // How many police cars are in the world now.
    [[nodiscard]] std::size_t activePoliceCount() const;

    // The police officers (see Officers). Only a city has them. An officer is
    // active while they are on foot in the street.
    [[nodiscard]] const std::optional<Officers>& officers() const { return officers_; }
    [[nodiscard]] std::size_t activeOfficerCount() const {
        return officers_ ? officers_->activeCount() : 0;
    }
    // Puts the officer of slot `slot` on the street at `at` (see
    // Officers::place()). Like placePlayer(), it does not check for solids.
    // Nobody gets out of a car yet, so only tests use it.
    void placeOfficer(std::size_t slot, Vec2 at);
    // Break an officer: turn the body on or off, give the controls any velocity,
    // or replace the health. The game never does this. Tests use them for the
    // checks. All four throw std::out_of_range in the test scene, and for a bad
    // slot.
    void setOfficerBodyOn(std::size_t slot, bool on);
    void setOfficerControl(std::size_t slot, Vec2 velocity);
    void setOfficerHealth(std::size_t slot, const Health& health);
    // How many officers have died, whoever killed them. kills() counts them too.
    [[nodiscard]] std::uint64_t officersKilled() const {
        return officers_ ? officers_->kills() : 0;
    }

    // The AI traffic. Only a city has it (see Traffic).
    // How many traffic cars are in the world now.
    [[nodiscard]] std::size_t activeTrafficCount() const;
    // True if the city has a usable lane, so AI cars can appear somewhere.
    // The test scene has none.
    [[nodiscard]] bool hasTrafficLanes() const { return traffic_ && traffic_->hasLanes(); }
    // True if car `i` is an AI car whose agent gave up (see
    // TrafficAgent::stranded). It holds still until it drives back onto its
    // lane (detour.hpp), or until it is out of view.
    [[nodiscard]] bool trafficStranded(std::size_t i) const {
        return traffic_ && traffic_->stranded(i);
    }
    // True if car `i` is an AI car on a detour (detour.hpp): around a car
    // that stands still for good, or back onto its lane.
    [[nodiscard]] bool trafficOnDetour(std::size_t i) const {
        return traffic_ && traffic_->onDetour(i);
    }
    // True if car `i` is an AI car that waited in a knot in the last step,
    // or that gives way in one now (see kKnotWaitSteps in traffic.hpp).
    [[nodiscard]] bool trafficInKnot(std::size_t i) const {
        return traffic_ && traffic_->inKnot(i);
    }
    [[nodiscard]] bool trafficYielding(std::size_t i) const {
        return traffic_ && traffic_->yielding(i);
    }
    // Puts an AI car with its agent on lane `edge`, `station` meters along
    // it, at rest (see Traffic::startCar()). Like placeCar(), it does not
    // check for solids or other cars. Tests use it to set up a junction.
    // It gives the car's index, or std::nullopt with no traffic, a full
    // pool, or a lane the car cannot follow.
    std::optional<std::size_t> startTrafficCar(std::size_t edge, float station, std::uint32_t seed);
    // How many steps ended with two AI cars touching, excused or not (see
    // Traffic::contactSteps()). Always 0 in the test scene.
    [[nodiscard]] std::uint64_t trafficContactSteps() const {
        return traffic_ ? traffic_->contactSteps() : 0;
    }
    // How many times the junction watchdog let an AI car in (see
    // junctions.hpp). Always 0 in the test scene.
    [[nodiscard]] std::uint64_t junctionTimeouts() const {
        return traffic_ ? traffic_->junctionTimeouts() : 0;
    }

    // The pedestrians, now and one step ago, so the renderer can
    // interpolate (see Pedestrians). Only a city has them: the pool holds
    // kMaxPedestrians slots there, and none in the test scene. Only active
    // ones take part in the world. `i` must be below pedestrianCount(). A
    // bigger index throws std::out_of_range.
    [[nodiscard]] std::size_t pedestrianCount() const {
        return pedestrians_ ? pedestrians_->count() : 0;
    }
    [[nodiscard]] std::size_t activePedestrianCount() const {
        return pedestrians_ ? pedestrians_->activeCount() : 0;
    }
    [[nodiscard]] bool pedestrianActive(std::size_t i) const { return people().active(i); }
    [[nodiscard]] Vec2 pedestrianPosition(std::size_t i) const { return people().position(i); }
    [[nodiscard]] Vec2 previousPedestrianPosition(std::size_t i) const {
        return people().previousPosition(i);
    }
    [[nodiscard]] float pedestrianFacing(std::size_t i) const { return people().facing(i); }
    [[nodiscard]] float previousPedestrianFacing(std::size_t i) const {
        return people().previousFacing(i);
    }
    [[nodiscard]] WalkState pedestrianWalk(std::size_t i) const { return people().walk(i); }
    [[nodiscard]] WalkState previousPedestrianWalk(std::size_t i) const {
        return people().previousWalk(i);
    }
    // 0 standing, 1 lying (see downAmount() in walker.hpp).
    [[nodiscard]] float pedestrianDown(std::size_t i) const { return people().down(i); }
    // A random number that picks the person's clothes (pedestrianColors()).
    [[nodiscard]] std::uint32_t pedestrianLook(std::size_t i) const { return people().look(i); }
    // What the person's brain is doing. Tests use it.
    [[nodiscard]] WalkerState pedestrianState(std::size_t i) const { return people().state(i); }
    // True if the city has sidewalks where pedestrians can appear. The test
    // scene has none.
    [[nodiscard]] bool hasSidewalks() const { return pedestrians_ && pedestrians_->hasSidewalks(); }
    // How many times a car has knocked a pedestrian or an officer down (see
    // Pedestrians::afterStep()). Always 0 in the test scene.
    [[nodiscard]] std::uint64_t knockdowns() const {
        return (pedestrians_ ? pedestrians_->knockdowns() : 0) +
               (officers_ ? officers_->knockdowns() : 0);
    }

    // Each person starts with full health. A bullet takes kBulletDamage. A
    // car that hits them faster than kCarKillSpeed takes all of it, whoever
    // drives it. Someone with none left dies at the end of the step (see
    // fallen()).
    [[nodiscard]] const Health& pedestrianHealth(std::size_t i) const { return people().health(i); }
    // True while the person runs away from a shot.
    [[nodiscard]] bool pedestrianFlees(std::size_t i) const { return people().flees(i); }
    // The dead people who still lie on the street, oldest first. They have no
    // body in the physics world, so nothing bumps into them.
    [[nodiscard]] std::span<const FallenPerson> fallen() const { return fallen_.all(); }
    // How many shots hit a person, and how many people have died. Officers are
    // people too. One person can be hit several times. Always 0 in the test
    // scene.
    [[nodiscard]] std::uint64_t peopleHit() const { return peopleHit_; }
    [[nodiscard]] std::uint64_t kills() const {
        return (pedestrians_ ? pedestrians_->kills() : 0) + officersKilled();
    }
    // How many of them an AI car killed. Such a death breaks no rule. An AI
    // car that somebody shoved into a person counts too.
    [[nodiscard]] std::uint64_t killsByAiCars() const { return killsBy(HarmedBy::AiCar); }
    // How many of them the player killed, with a bullet or with the car they
    // drive. A parked car that they shoved into a person does not count.
    [[nodiscard]] std::uint64_t killsByPlayer() const { return killsBy(HarmedBy::Player); }
    // How many of them died of this cause (see HarmedBy).
    [[nodiscard]] std::uint64_t killsBy(HarmedBy cause) const {
        return (pedestrians_ ? pedestrians_->killsBy(cause) : 0) +
               (officers_ ? officers_->killsBy(cause) : 0);
    }

    // The player's money (see cash.hpp). The player starts with kStartCash.
    [[nodiscard]] const Wallet& wallet() const { return wallet_; }
    [[nodiscard]] int cash() const { return wallet_.cash; } // shekels in hand
    // The cash on the ground, oldest first. Each dead person drops some next
    // to their feet (see cashSpot()), whoever killed them. On foot, the player
    // picks up every drop within kCashReach, in free camera too. In a car, or
    // while they are out (see playerOut()), they pick up nothing.
    [[nodiscard]] std::span<const CashDrop> cashDrops() const { return cashDrops_.all(); }
    // Puts `amount` shekels on the ground. Like placePlayer(), it does not
    // check for solids. Tests use it to put cash anywhere.
    void dropCash(Vec2 at, int amount) { cashDrops_.add(at, amount); }
    // Replaces the whole wallet. The game never does this. Tests use it to
    // lose money.
    void setWallet(const Wallet& wallet) { wallet_ = wallet; }

    // The marked spots where the player buys the gun and ammo (see
    // weapon_spots.hpp). They never change. The test scene has none.
    [[nodiscard]] std::span<const Vec2> weaponSpots() const { return weaponSpots_; }
    // True if the player is on foot, at most kBuyReach from a spot. Then the
    // buy key buys one thing (see buyGunOrAmmo()), and the armor key buys
    // armor (see buyArmor()).
    [[nodiscard]] bool atWeaponSpot() const;
    // The answer to the last press of the buy key at a spot, or std::nullopt
    // before the first one. A press anywhere else changes nothing. The HUD
    // can compare its tick with tick() to see how old it is.
    [[nodiscard]] const std::optional<BuyReport>& lastBuy() const { return lastBuy_; }

    // Replaces the health of pedestrian `i` (see Pedestrians::setHealth()).
    // With 0 points they die at the end of the next step. Only tests use it.
    void setPedestrianHealth(std::size_t i, const Health& health);

    // Moves active pedestrian `i` at once to `at`, standing still. Like
    // placePlayer(), it does not check for solids. The person then walks
    // back to the sidewalk. Tests use it.
    void placePedestrian(std::size_t i, Vec2 at);

    // How much faster than a run a recent push lets the player move, in
    // meters per second. 0 when nothing pushed the player in the last
    // kPushMemorySteps steps. checkInvariants() allows this extra speed.
    [[nodiscard]] float playerPushAllowance() const { return pushMemory_.speed; }

    // The player's health (see health.hpp). A car that hits the player on
    // foot faster than kKnockSpeed takes carHitDamage(), and a hard crash in a
    // car takes crashDamage(). Armor takes the damage first. Nothing else hurts
    // the player. After kHealWaitSteps with no harm it grows back slowly.
    [[nodiscard]] const Health& playerHealth() const { return playerHealth_; }
    // The player's armor (see armor.hpp). It never grows back. The player
    // wakes up at a clinic or a police station without any.
    [[nodiscard]] const Armor& armor() const { return armor_; }
    // Replaces the armor. The game never does this. Tests use it.
    void setArmor(const Armor& armor) { armor_ = armor; }
    // The only way to hurt the player, whatever the cause is. The armor takes
    // the damage first (see harmThroughArmor()). With no health left, the
    // player starts to lie down. It does nothing to a player who is out (see
    // playerOut()). So a second cause in the same step cannot start those 3 s
    // again, and nobody can hurt a player who is under arrest.
    void harmPlayer(float damage);
    // True while the player lies on the ground, because no health is left. It
    // lasts kPlayerDownSteps steps. At the start of the next step, the player
    // wakes up at a clinic (see lastWakeVisit()). On foot their body stays
    // in the world, so cars still stop for it and still push it. In a car,
    // both pedals are down, so the car stops.
    [[nodiscard]] bool playerDown() const {
        return playerOut_ && playerOut_->goesTo == WakeKind::Clinic;
    }
    // For how many steps the player has been down. std::nullopt while they are
    // up, and also under arrest.
    [[nodiscard]] std::optional<int> playerDownSteps() const {
        if (!playerOut_ || playerOut_->goesTo != WakeKind::Clinic) {
            return std::nullopt;
        }
        return playerOut_->steps;
    }
    // Arrests the player, here and now. They stand still for kArrestedSteps
    // steps, and a car brakes. Nothing hurts them meanwhile. At the start of the
    // next step, they wake up at a police station (see lastWakeVisit()). It does
    // nothing to a player who lies down or is under arrest already.
    void arrestPlayer();
    // True while the player is under arrest.
    [[nodiscard]] bool playerArrested() const {
        return playerOut_ && playerOut_->goesTo == WakeKind::Station;
    }
    // Both cases in one: where the player goes next, and for how many steps they
    // have been out. std::nullopt in normal play.
    [[nodiscard]] const std::optional<PlayerOut>& playerOut() const { return playerOut_; }
    // True if the keys move the player or the car. In free camera they move
    // the camera instead, and a player who is out can do nothing.
    [[nodiscard]] bool playerHasControl() const { return !freeCamera_ && !playerOut_; }
    // Replaces the player's health, or how long they have been out. The game
    // never does this. With 0 points, the player falls at the end of the next
    // step. Tests use them.
    void setPlayerHealth(const Health& health) { playerHealth_ = health; }
    void setPlayerOut(const std::optional<PlayerOut>& out) { playerOut_ = out; }
    void setPlayerDownSteps(std::optional<int> steps) {
        playerOut_.reset();
        if (steps) {
            playerOut_ = PlayerOut{.goesTo = WakeKind::Clinic, .steps = *steps};
        }
    }

    // Where the player can wake up (see clinic.hpp). There is always at least
    // one spot. They never change.
    [[nodiscard]] std::span<const Vec2> clinicSpots() const { return clinicSpots_; }
    [[nodiscard]] std::span<const Vec2> stationSpots() const { return stationSpots_; }
    // The last time the player woke up at a clinic or a police station, or
    // std::nullopt before the first one. The player is then on foot at the
    // closest place of that kind. The gun, all ammo, the armor and the wanted
    // level are gone. A car the player sat in stays where it stopped.
    // - A clinic gives full health, and takes clinicFee() of the cash.
    // - A station leaves the health as it is, and takes arrestFine().
    // The HUD can compare its tick with tick() to see how old it is.
    [[nodiscard]] const std::optional<WakeVisit>& lastWakeVisit() const { return lastWakeVisit_; }
    // How many times the player has woken up at a clinic, and at a station.
    [[nodiscard]] std::uint64_t clinicVisits() const { return clinicVisits_; }
    [[nodiscard]] std::uint64_t arrests() const { return arrests_; }

    // The player's gun (see weapon.hpp). The player starts without one.
    // On foot, with the gun in hand and `fire` on, the player turns to the
    // aim point and shoots. With no aim point, or one inside the player's own
    // circle, the player shoots the way they face, and still turns the way
    // they walk. A quick click still counts for kClickMemorySteps steps after
    // the button is up. There are no shots in a car or in free camera.
    [[nodiscard]] const Weapon& weapon() const { return weapon_; }
    // Gives the player the gun, and `ammo` shots on top of what they have.
    void giveWeapon(int ammo) { core::giveWeapon(weapon_, ammo); }
    // Replaces the gun's whole state. The game never does this. Tests use it
    // to break the gun's rules.
    void setWeapon(const Weapon& state) { weapon_ = state; }

    // The newest shots, oldest first. Each one stays for kShotShownSteps steps.
    [[nodiscard]] std::span<const Shot> shots() const { return shots_; }
    // How many shots the player has fired since the world began.
    [[nodiscard]] std::uint64_t shotsFired() const { return shotsFired_; }

    // True if a shot from `from` would get to `to`. A person whose circle
    // holds `to` is the target, so they are not in the way. Anything else
    // is: a solid, a car, or another person. The range of the gun does not
    // matter here. False for a point that is not finite.
    [[nodiscard]] bool lineIsFree(Vec2 from, Vec2 to) const;

    // What the player did in the last step that is a crime (see CrimeKind), in
    // the order it was written down. A player who is out commits no crime,
    // whatever their car still rolls into.
    // - StealCar: they got into a car they never drove before.
    // - HurtPerson: their car knocked a person down, or a bullet hit a person
    //   who had full health.
    // - HitCar: they drove into another car (see kCarBlowSpeed). A police car
    //   counts only while nobody looks for the player.
    // - Shooting: every shot.
    // - KillPerson: a person died whom the player killed (see killsByPlayer()).
    // - HurtOfficer, KillOfficer: the same two for a police officer.
    [[nodiscard]] std::span<const Crime> crimes() const { return crimes_; }
    // All the crimes since the world began. It keeps its own count, for the
    // checks (see crime_log.hpp).
    [[nodiscard]] const CrimeLog& crimeLog() const { return crimeLog_; }
    // Replaces the log. The game never does this. Tests use it to break the
    // rules about crimes.
    void setCrimeLog(const CrimeLog& log) { crimeLog_ = log; }

    // What the police know, and how long the player has been hiding (see
    // wanted.hpp). A crime counts once the police see it, or once a person who
    // saw it has called them. The chase ends when the player hid for long
    // enough, or wakes up at a clinic or a station.
    [[nodiscard]] const Wanted& wanted() const { return wanted_; }
    // Starts a search at the player's place, with the points of this level. It
    // replaces a chase that runs already. A level of 0 or less does nothing.
    void startWanted(int level);
    // The calls that wait (see Calls).
    [[nodiscard]] const Calls& calls() const { return calls_; }
    // Replace both. The game never does this. Tests use them.
    void setWanted(const Wanted& wanted) { wanted_ = wanted; }
    void setCalls(const Calls& calls) { calls_ = calls; }
    // Everyone who is on the phone to the police now, each of them once. A
    // caller who left the world is not in it, but their call still lands.
    [[nodiscard]] std::vector<Caller> callers() const;
    // What the police cars and the officers will act on in the next step.
    // Empty while the player is out, so nobody goes on after them.
    [[nodiscard]] const PoliceOrders& policeOrders() const { return orders_; }
    // The player's way on foot while the police know where they are. It is
    // empty once the chase is over.
    [[nodiscard]] const Trail& trail() const { return trail_; }
    // How many chases ended because the player hid for long enough.
    [[nodiscard]] std::uint64_t chasesEscaped() const { return chasesEscaped_; }
    // True if some police see `point` from at most `cap` meters away. Always
    // false: there are no police in the streets yet (#423).
    [[nodiscard]] bool policeSee(Vec2 point, float cap) const;

    // The physics crate exists only in the test scene.
    [[nodiscard]] std::optional<Vec2> cratePosition() const;
    [[nodiscard]] Vec2 previousCratePosition() const { return previousCratePosition_; }
    [[nodiscard]] static constexpr Vec2 crateHalfSize() { return {1.0F, 1.0F}; }

    // Moves the crate at once to `at` and sets its velocity. Like
    // placePlayer(), it does not check for solids. Tests use it to throw the
    // crate at the player. Does nothing in a city, which has no crate.
    void placeCrate(Vec2 at, Vec2 velocity);

    // What is solid in the city: buildings, walls, trunks, poles and the city
    // edge. Empty in the test scene, whose boxes live only in the physics world.
    [[nodiscard]] const std::optional<CollisionMap>& solids() const { return solids_; }
    // The city's physics shapes. All zero in the test scene.
    [[nodiscard]] const CityColliders& colliders() const { return colliders_; }

    // Returns a list of broken rules. An empty list means the world is healthy.
    [[nodiscard]] std::vector<std::string> checkInvariants() const;

private:
    // Adds the player's body at `start` and points the camera at it.
    // Both constructors call it last, after every static shape, as
    // PhysicsWorld::addStaticBody() asks.
    void addPlayer(Vec2 start);

    // Every body that moves and can push the player, now: the test scene
    // crate, every awake car, every active pedestrian and every officer on foot.
    [[nodiscard]] std::vector<MovingBody> movingBodies() const;

    // The city's pedestrians. The test scene has none, so there it throws
    // std::out_of_range, as a bad index does.
    [[nodiscard]] const Pedestrians& people() const;

    // The city's officers, to change one from outside. The test scene has none,
    // so there it throws std::out_of_range.
    [[nodiscard]] Officers& officersInCity();

    // The box of the car the player drives, or std::nullopt on foot.
    [[nodiscard]] std::optional<TurnedBox> playerCarBox() const;

    // The same car, but only if it moved faster than kCarStopSpeed in
    // the last step. A car that stood still pushed nobody. A person pressed
    // against it was pushed by something else, such as an AI car, and that
    // must still be reported (see kPlayerHitExcuseSteps). So only this car
    // gives a person the excuse.
    [[nodiscard]] std::optional<Pedestrians::PlayerCar> movingPlayerCar() const;

    // True if `p` is inside the area. NaN fails every comparison, so a
    // broken point is never inside.
    [[nodiscard]] bool insideArea(Vec2 p) const;

    // Adds the car invariants to `broken` (see checkInvariants()).
    void checkCars(std::vector<std::string>& broken) const;

    // Adds the AI traffic invariants to `broken` (see checkInvariants()).
    void checkTraffic(std::vector<std::string>& broken) const;

    // Adds the pedestrian invariants to `broken` (see checkInvariants()).
    void checkPedestrians(std::vector<std::string>& broken) const;

    // The same for the officers on foot.
    void checkOfficers(std::vector<std::string>& broken) const;

    // A person on the street, for checkCarsSinkInto(): the number of their
    // slot, and whether the player's car just hit them.
    struct PersonOnStreet {
        std::size_t slot = 0;
        Vec2 at;
        bool hitByPlayer = false;
    };
    // Reports every one of `people` whom a car sinks into, with the excuse of
    // kPlayerHitExcuseSteps. `who` is their name in the message.
    void checkCarsSinkInto(std::string_view who, std::span<const PersonOnStreet> people,
                           std::vector<std::string>& broken) const;

    // Adds the gun's invariants to `broken` (see checkInvariants()).
    void checkGun(std::vector<std::string>& broken) const;

    // Adds the money's invariants to `broken` (see checkInvariants()).
    void checkCash(std::vector<std::string>& broken) const;

    // Adds the invariants of the player's health and armor to `broken` (see
    // checkInvariants()).
    void checkPlayerHealth(std::vector<std::string>& broken) const;

    // Adds the invariants of the player's crimes to `broken` (see
    // checkInvariants()).
    void checkCrimes(std::vector<std::string>& broken) const;
    // The same for the calls, the wanted level and the search.
    void checkWanted(std::vector<std::string>& broken) const;

    // Add the player's invariants to `broken`, on foot or in car `car`.
    void checkPlayerOnFoot(std::vector<std::string>& broken) const;
    void checkPlayerInCar(std::size_t car, std::vector<std::string>& broken) const;

    // Gets the player into the car nearest to them, if one is within
    // kEnterRange. The player's body leaves the physics world while they
    // drive. Does nothing if no car is near.
    void getIn();

    // Gets the player out of car `car`, if it is slow enough and a spot
    // beside it is free (see findExitSpot()). Otherwise the player stays in.
    void getOut(std::size_t car);

    // True if a player who stands at `p` would have less than kSpawnMargin of
    // room to a solid, a car or a person.
    [[nodiscard]] bool spotTaken(Vec2 p) const;
    // True if a circle touches a pedestrian or an officer.
    [[nodiscard]] bool touchesPerson(Vec2 center, float radius) const;

    // Where the player can get out of car `i`: beside the driver's door,
    // else beside the other front door, else the free spot closest to the
    // driver's door. "Free" means not spotTaken(). std::nullopt if nothing
    // is free.
    [[nodiscard]] std::optional<Vec2> findExitSpot(std::size_t i) const;

    // Puts the player on foot at `at`, standing still: the body comes back
    // into the physics world, and the previous state is set too. It does
    // not move the camera.
    void standPlayer(Vec2 at);

    // The clinic or station closest to the player, or the closest free spot next
    // to it if something stands there. It is free as spotTaken() says. If nothing
    // is free, it is the place's own spot.
    [[nodiscard]] Vec2 findWakeSpot(WakeKind kind) const;

    // Moves the player, whose time out is over, to a clinic or a station (see
    // lastWakeVisit()). It runs at the start of a step. So the camera, the
    // traffic and the people all see the new place in the same step.
    void wakeUp(WakeKind kind);

    // One step of everything that moves, around the physics step. This is
    // the one place that steps physics:
    // 1. Before it, every mover gets its velocity: the player on foot (from
    //    `walk` and `run`) or the player's car (from `drive`), the AI cars,
    //    every other car, the officers and the pedestrians. The pedestrians
    //    see the cars with the velocities they just got.
    // 2. Box2D moves them all at once.
    // 3. After it, each one reads where it went. The pedestrians check if
    //    a car knocked one of them down or killed one. A dead person stays
    //    until removeDead(), so the traffic still sees them. At the end,
    //    hurtPlayer() looks at what hit the player.
    void stepMovers(Vec2 walk, bool run, DriveInput drive);

    // Right after the physics step: stops each car at everyone on foot, where
    // Box2D missed them (see Cars::stopAtPeople()).
    void stopCarsAtPeople();

    // The AI traffic, before the physics step: AI cars leave and appear
    // around the camera focus, and each one's agent adds its input to
    // `drivers`. Does nothing in the test scene.
    void driveTraffic(std::vector<Cars::Driver>& drivers);

    // Everyone the traffic must look out for, now (see TrafficSurroundings).
    [[nodiscard]] TrafficSurroundings trafficSurroundings() const;

    // The cars in `moving` as the pedestrians see them: each one's box now,
    // and its velocity and turn rate.
    [[nodiscard]] std::vector<CarView> viewCars(std::span<const std::size_t> moving) const;

    // The officers on foot, before the physics step: each one's brain sets
    // their velocity. limitPeople() may then slow it. Does nothing in the test
    // scene.
    void moveOfficers();

    // The pedestrians, before the physics step: people leave and appear
    // around the camera focus, and each one's brain sets their velocity.
    // `cars` are the cars that move in this step. Does nothing in the test
    // scene.
    void movePedestrians(std::span<const CarView> cars);

    // The limit that keeps people on foot from pushing a car, for one step
    // (Cars::limitApproaches()). The pedestrians call it once their brains
    // have chosen. It slows velocities[k], for the person at centers[k].
    // The player on foot takes part too (#239), and so do the officers. So it
    // may also slow the velocities that controlPlayer() and moveOfficers()
    // gave their bodies.
    void limitPeople(std::span<const Vec2> centers, std::span<Vec2> velocities);

    // The player on foot, before the physics step: the controls set the
    // body's velocity. In a city, limitPeople() may slow that velocity
    // again, once the pedestrians have chosen theirs. The facing comes later,
    // in turnAndFire().
    void controlPlayer(Vec2 walk, bool run);

    // The player on foot, after the physics step: the position, the push
    // memory and the walk cycle catch up. `pushBefore` is the fastest body
    // that could push the player, found just before the step.
    void walkPlayer(float pushBefore);

    // The player in car `car`, after the physics step: the player's
    // position and facing follow the car.
    void ridePlayer(std::size_t car);

    // The last part of a step, once everything has moved: the player on foot
    // turns to the aim, or else the way they walk. Then the gun fires, if it
    // can. It lives in world_combat.cpp, as every function about the gun.
    void turnAndFire(const InputState& input);

    // Fires one shot from the player's center along `direction` (length 1).
    // It only looks along the line. So it moves nothing and wakes nothing.
    // A person in the way gets hurt, and everyone near hears the shot.
    void fireShot(Vec2 direction);

    // One step of the player's health, once everything has moved: it heals,
    // the cars hurt it, and the player may fall. For a player who is out, it
    // only counts the steps.
    // `cars` are the cars that moved in this step, as the pedestrians see
    // them. `velocityBefore` is how fast the player went before the hit. On
    // foot, it is the velocity from the last step. In a car, it is the car's
    // velocity just before the physics step, when the pedals, the tires and
    // the drag have done their part. So whatever Box2D changed after that is
    // the crash.
    //
    // The crash is the length of that change, not how much the speed fell
    // (#348). Both were measured with real cars. A car that hits a wall
    // straight at 30 m/s slides off sideways at 2.2 m/s: the speed falls by
    // 27.8, but the velocity changes by 30.1. At 45 degrees the car keeps
    // 11.3 m/s along the wall, so the speed falls by 18.7 and the velocity
    // changes by 27.2. A car that grazes the wall at 75 degrees changes by
    // only 4.1, which is free. A crash is over in one step. In 19,000 random
    // crashes, fewer than 2 in 100 had a second hard hit, such as the rear
    // that swings into the wall. That one counts on its own.
    // This also hurts a driver whose car is rammed from behind and gets faster.
    void hurtPlayer(std::span<const CarView> cars, Vec2 velocityBefore);

    // Writes down a crime of the player, here and now, in both crimes_ and
    // crimeLog_. It does nothing while the player is out. This function
    // and all the ones about the law below live in world_police.cpp.
    void noteCrime(CrimeKind kind);
    // The player got into car `car`. It is a crime once for each car.
    void noteStolenCar(std::size_t car);
    // After the physics step: one crime for each person or officer whom the
    // player's car just knocked down.
    void noteKnockdowns();
    // After the physics step: a crime if the player's car just drove into
    // another car. `velocityBefore` is as for hurtPlayer(). A wall is no car,
    // so driving into one is no crime.
    void noteCarBlow(Vec2 velocityBefore);

    // The law's part of a step. It runs once everything else has happened:
    // 1. The calls whose time is over land.
    // 2. Each crime of this step: the police see it, or people call, or
    //    nobody saw it (see judgeCrime()).
    // 3. The chase, or the search, goes on for one step.
    // 4. The trail grows, and the police get their orders for the next step.
    // While the player is out, it only takes back the orders.
    void enforceLaw();
    // Everyone who can see the player at `at` (see kWitnessSight).
    [[nodiscard]] std::vector<Witness> witnessesOf(Vec2 at) const;
    // The parts 3 and 4 of enforceLaw(). `lastNews` is Wanted::lastSeenTick from
    // before this step.
    void stepChase(std::uint64_t lastNews);
    void growTrail();
    [[nodiscard]] PoliceOrders makeOrders() const;
    // The police forget the player: no chase, no calls, no trail, no orders,
    // and no officer on the street. For a player who wakes up somewhere else.
    void clearWanted();

    // After the last thing in a step that can hurt anyone: each person with
    // no health left leaves the street, lies in fallen_ instead, and drops
    // cash. The dead and the cash from before get one step older. It must
    // run after stepMovers(), because the traffic still has to see everyone
    // who was there in the step. A person whom the player's car threw into an
    // AI car gives that car an excuse, also if they die of it (see
    // kPlayerHitExcuseSteps).
    void removeDead();

    // The player on their feet takes the cash that lies near. It runs after
    // removeDead(), so cash that drops at the player's feet is taken at once.
    void pickUpCash();

    // The player on foot at a weapon spot pressed the buy key. It runs after
    // pickUpCash(), so cash from this step can pay.
    void buyAtSpot();
    // The same for the armor key.
    void buyArmorAtSpot();

    std::vector<Building> buildings_;
    PhysicsWorld physics_;
    std::optional<b2BodyId> crate_;
    // The World keeps only the id. The PhysicsWorld owns the body itself and
    // destroys it with the Box2D world.
    b2BodyId player_{};
    Vec2 playerPosition_;
    Vec2 previousPlayerPosition_;
    float playerFacing_ = 0.0F; // east
    float previousPlayerFacing_ = 0.0F;
    WalkState playerWalk_;
    WalkState previousPlayerWalk_;
    // The speed the controls gave the player in the last step, in meters
    // per second. It is the result of approachVelocity(), before physics.
    float playerControlSpeed_ = 0.0F;
    PushMemory pushMemory_;
    Health playerHealth_;
    Armor armor_;
    std::optional<PlayerOut> playerOut_;
    int playerHitCooldown_ = 0; // steps until a car can hurt the player on foot again
    Weapon weapon_;
    Mulberry32 weaponRandom_{kWeaponSeed};
    // The direction to the last aim point, and for how many more steps the
    // player keeps facing it. Empty after shots with no aim point.
    std::optional<Vec2> lastAim_;
    int aimHoldLeft_ = 0;
    // A click that has not fired yet, because the player still turns or the
    // gun still waits: its aim point, and for how many more steps it counts.
    std::optional<Vec2> clickPoint_;
    int clickLeft_ = 0;
    // True once the button that is down now has fired a shot.
    bool pressFired_ = false;
    std::vector<Shot> shots_;
    std::uint64_t shotsFired_ = 0;
    std::uint64_t peopleHit_ = 0;
    Fallen fallen_;
    Wallet wallet_;
    CashDrops cashDrops_;
    Mulberry32 cashRandom_{kCashSeed};
    std::vector<Vec2> weaponSpots_;
    std::optional<BuyReport> lastBuy_;
    std::vector<Vec2> clinicSpots_{kTestPlayerStart};  // a city replaces it
    std::vector<Vec2> stationSpots_{kTestPlayerStart}; // the same
    std::optional<WakeVisit> lastWakeVisit_;
    std::uint64_t clinicVisits_ = 0;
    std::uint64_t arrests_ = 0;
    std::vector<Crime> crimes_; // of the last step (see crimes())
    CrimeLog crimeLog_;
    std::vector<std::size_t> takenCars_; // every car the player has driven, by index
    Wanted wanted_;
    Calls calls_;
    RepeatTimes repeats_;
    Trail trail_;
    PoliceOrders orders_;
    // Where the player was in each of the last steps. The place of step t lies
    // in slot t % size, so each new place takes the slot of the oldest one.
    std::array<Vec2, kAimDelaySteps + 1> recentPlaces_{};
    std::uint64_t chasesEscaped_ = 0;
    // How long this search has run since the last news of the player, without
    // the steps in which no police could come. World counts it on its own, so a
    // fault in Wanted's clocks shows up (see checkWanted()).
    int searchSteps_ = 0;
    // The step of the last shot, and how many steps before it the shot
    // before was. checkInvariants() checks the gap. World counts it on its
    // own, so a fault in the Weapon's own countdown shows up too.
    std::uint64_t lastShotTick_ = 0;
    std::optional<std::uint64_t> lastShotGap_; // empty until the second shot
    bool freeCamera_ = false;
    bool trailGrows_ = false; // true if the last step added to trail_
    std::optional<CollisionMap> solids_;
    CityColliders colliders_;
    Cars cars_;
    // The car the player drives. Its body is in cars_, so this is only its
    // index there.
    std::optional<std::size_t> playerCar_;
    // Only a city has AI traffic, pedestrians and officers. The test scene
    // leaves all three empty.
    std::optional<Traffic> traffic_;
    std::optional<Pedestrians> pedestrians_;
    std::optional<Officers> officers_;
    Vec2 areaMin_{-kTestAreaHalfSize, -kTestAreaHalfSize};
    Vec2 areaMax_{kTestAreaHalfSize, kTestAreaHalfSize};
    std::uint64_t tick_ = 0;
    Vec2 cameraFocus_;
    Vec2 previousCameraFocus_;
    float cameraDistance_ = kCameraStartDistance;
    float previousCameraDistance_ = kCameraStartDistance;
    float cameraBaseDistance_ = kCameraStartDistance;
    // The car speed the zoom shows, in meters per second. It trails the
    // real speed (followZoomSpeed()), so the zoom glides. It is 0 on foot,
    // once the glide down has ended.
    float zoomSpeed_ = 0.0F;
    Vec2 previousCratePosition_;
};

// What placeStartCamera() had to change. A field is set only when its option
// was given and the world moved it to stay inside the area or zoom limits.
// It then holds the value the camera really uses.
struct StartCameraClamps {
    std::optional<Vec2> focus;   // used instead of --look-at
    std::optional<float> height; // used instead of --camera-height
};

// Applies --look-at and --camera-height to a new world. An option that is
// not given keeps the world's own start. main() prints a note for each
// clamped value, so the user knows the camera is not where they asked.
StartCameraClamps placeStartCamera(World& world, std::optional<Vec2> lookAt,
                                   std::optional<float> height);

// The hand-made test scene for milestone 1.
[[nodiscard]] std::vector<Building> makeTestScene();

// The parked cars of the test scene, at fixed spots in its streets. The
// first one stands a few meters from kTestPlayerStart, so tests can walk the
// player into it.
[[nodiscard]] std::vector<ParkedCar> makeTestCars();

// Checks a loaded city map for data the game cannot use: missing credit
// text, non-finite points, points outside the bounds, flat buildings.
// Returns a list of problems. An empty list means the map is fine.
[[nodiscard]] std::vector<std::string> checkMapInvariants(const CityMap& map);

} // namespace haganav::core
