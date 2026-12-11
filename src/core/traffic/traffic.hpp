#pragma once

// The AI traffic of a city (#195). It drives the cars of the traffic pool
// (Cars::addTrafficPool()) along the city's lanes.
//
// AI cars appear on the lanes in a ring around the camera, out of view, and
// leave once they are far away (spawn_ring.hpp). Each car on the streets has
// a traffic agent (agent.hpp): it follows its route through the junctions,
// and gives the car its pedals and its wheel in every step. Box2D then
// moves the car, as it moves the player's car.
//
// Each car keeps a safe gap to what is ahead of it: other cars, the player
// and the pedestrians (gap.hpp). At junctions the cars take turns by
// give-way rules (junctions.hpp).
//
// Cars owns the cars and the PhysicsWorld owns their bodies. This class
// keeps only the AI part of each car, so it gets both as parameters.
//
// This is pure logic with no raylib.

#include "core/art/mulberry32.hpp"
#include "core/cars.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/junctions.hpp"
#include "core/traffic/routes.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

// Seeds the random numbers that pick where AI cars appear, their colors,
// and their agents' seeds.
inline constexpr std::uint32_t kTrafficSeed = 2;

// --- Where a new car may appear ---------------------------------------------------

// A new car appears at least this far from every road graph node. A lane
// path stops up to kMaxJunctionSetback (12 m) before a node. So the new car
// always stands on its lane's path, and never in a junction.
inline constexpr float kTrafficNodeClearance = 12.0F; // meters

// No other AI car, and not the player's car, may be this close to the spot.
// A new car starts at rest. One that appeared right in front of a moving
// car would make it brake hard.
inline constexpr float kTrafficSpawnCarGap = 10.0F; // meters, center to center

// No pedestrian may stand this close to the spot, and the player must be
// farther away than kTrafficSpawnPlayerGap. Both are measured from the new
// car's center.
inline constexpr float kTrafficSpawnPersonGap = 4.0F;  // meters
inline constexpr float kTrafficSpawnPlayerGap = 15.0F; // meters

// The new car's box, grown by this much, must touch no car at all. The
// gap above only looks at moving cars. This also keeps a new car off a
// parked car, or off a car the player left in the road. The lanes keep
// clear of the parked cars, but on a narrow street only by a few tens of
// centimeters, so the box grows only a little to the sides.
inline constexpr Vec2 kTrafficSpawnBoxMargin{1.0F, 0.1F}; // meters: at each end, at each side

// On the first step the pool fills up at once, as close as this to the
// camera. The streets are then not empty at the start. A try can miss, so
// it allows two tries for each car. Later steps add at most one car.
inline constexpr float kTrafficFirstFillInner = 15.0F; // meters
inline constexpr std::size_t kTrafficFirstFillTries = 2 * kMaxTrafficCars;

// A stranded car (see agent.hpp) holds still in the road, and so does a
// blocked one (see gap.hpp). It leaves once it is this far past the edge of
// the view, so nobody sees it vanish.
inline constexpr float kStrandedViewMargin = 10.0F; // meters

// --- What World::checkInvariants() allows ---------------------------------------

// No AI car may be farther than the despawn distance plus this from the
// center of the last spawn and despawn pass. A car can drive on a little
// in the step after that pass, and a crash can throw it.
inline constexpr float kTrafficDespawnSlack = 30.0F; // meters

// An AI car that is not stranded must stay this close to its lane. A car
// that goes past it while something touches it, or in the
// kTrafficContactMemorySteps steps after a touch, is excused until it is
// back on its lane. It slows down to steer back, so that can take longer
// than the touch memory. A car that drifts off on its own is a bug.
// The memory only counts down while the car moves. A car that waits in a
// queue can be pushed off its line, and it only drifts out once it drives.
inline constexpr float kMaxLaneError = 1.5F; // meters
inline constexpr int kTrafficContactMemorySteps = 2 * kSimHz;

// Two AI cars crash when their boxes touch (World::checkInvariants()). Box2D
// lets two shapes in contact rest up to its "linear slop" apart: 5 mm. So
// boxes this close count as touching: twice the slop. It must not be much
// more. Two cars that pass each other on a narrow street can come within a
// few centimeters with no touch, and that is no crash.
inline constexpr float kTrafficTouchMargin = 0.01F; // meters

// A crash that the player starts is not the AI's fault. An AI car is
// excused for this long after the player on foot, the player's car, or
// another excused AI car touches it. So the excuse spreads down a pile-up.
//
// A pedestrian whom the player's car just hit counts as the player here
// (TrafficPerson::hitByPlayer). People on foot cannot push a car: the limit
// (Cars::limitApproaches()) stops a person, a line or a crowd (#237), and
// the player on foot too (#239). But the player's car can squeeze a person
// into an AI car and shove it along, and never touch the AI car itself. In
// a test, the player's car hit a person at a waiting AI car's rear bumper
// at 5 to 20 m/s, with the gas held down. It shoved the AI car 3.8 to 5.1 m,
// into the car ahead.
// Only the person's touch shows that the player started it.
// A touch from any other person excuses nothing. That person cannot move
// the car, so an excuse would only hide a real crash: a person brushes a
// waiting car, and a moment later it drives into another one (#245).
inline constexpr int kCrashExcuseSteps = 3 * kSimHz;

// The edges where AI cars may appear: the usable edges (Routes::usable())
// in the largest group of lanes where a car can drive from any lane to any
// other. Graph books call such a group "strongly connected". A car that
// starts outside it may drive into it, or into a small loop of its own. But
// it never comes back, so the traffic would slowly drain away from the
// rest of the city. The list is in edge order.
[[nodiscard]] std::vector<std::size_t> spawnEdges(const Routes& routes);

// --- What the traffic sees around it ----------------------------------------------

// A person the traffic must look out for: the player or a pedestrian.
struct TrafficPerson {
    Vec2 position;
    Vec2 velocity; // meters per second
    float radius = 0.0F;
    // True for a pedestrian whom the moving player's car touched in the
    // last kPlayerHitExcuseSteps steps (Pedestrians::hitByPlayer()). The
    // player may have thrown them into an AI car (see kCrashExcuseSteps).
    bool hitByPlayer = false;
};

// Everyone who is not an AI car, in one step. The world fills it in before
// the traffic step, for the spawn checks and the gap keeping. It fills it in
// again after the physics step, for the crash check.
struct TrafficSurroundings {
    // The player. While the player drives, its position and velocity are
    // the car's.
    TrafficPerson player;
    // The car the player drives, or std::nullopt on foot.
    std::optional<std::size_t> playerCar;
    // Every active pedestrian.
    std::vector<TrafficPerson> pedestrians;
};

class Traffic {
public:
    // A test the world passes in: true if a car's box touches a solid that
    // stops a car (World::carTouchesSolid()). A new car must not.
    using SolidTest = std::function<bool(const TurnedBox& box)>;

    // Builds the city's lanes (buildLanes()), which keep clear of `parked`,
    // and the routes over them (Routes). AI cars appear on the lanes of
    // spawnEdges(). `pool` lists the car index of every traffic slot
    // (Cars::trafficCars()). The traffic copies what it needs, so the map
    // and the lists may go away afterward.
    Traffic(const CityMap& map, std::span<const ParkedCar> parked,
            std::span<const std::size_t> pool);

    // True if the city has a lane in spawnEdges(), so AI cars can appear
    // somewhere.
    [[nodiscard]] bool hasLanes() const { return !spawnLines_.edges.empty(); }

    [[nodiscard]] const Routes& routes() const { return routes_; }

    // Call it just before the physics step, before Cars::beforeStep().
    // - It removes each AI car farther than the despawn distance from
    //   `view.center`, and each stranded or blocked one that is out of view.
    // - It adds new cars in the spawn ring (see the spawn rules above). On
    //   the first call the pool fills up at once, from
    //   kTrafficFirstFillInner out. Later calls add at most one car.
    // - Each AI car's agent picks its pedals and wheel. Its stop distance
    //   keeps kStandstillGap to the nearest thing ahead (gap.hpp). The input
    //   goes on the end of `drivers`, for Cars::beforeStep().
    // A pool car that something else turned on has no agent: it gets no
    // driver, but it still leaves when it is far away. One that something
    // else turned off loses its agent.
    void beforeStep(PhysicsWorld& physics, Cars& cars, SpawnView view,
                    const TrafficSurroundings& around, const SolidTest& touchesSolid,
                    std::vector<Cars::Driver>& drivers);

    // Call it just after the physics step. It notes which AI cars touch
    // something (PhysicsWorld::touchesAnything()), and which ones that
    // excuses for being off their lane (see kMaxLaneError). It also finds
    // the AI cars that touch each other, and which of them crashed (see
    // crashes()). `around` holds everyone as the step left them. While the
    // player drives, `around.playerCar` is the car, and `around.player` is
    // not used.
    void afterStep(const PhysicsWorld& physics, const Cars& cars,
                   const TrafficSurroundings& around);

    // Puts an AI car on `edge`, `station` meters along its lane from the
    // lane's first point, facing along it, at rest. Its agent's routes come
    // from `seed`, which also picks its color. It takes the first free slot
    // of the pool. Like World::placeCar(), it does not check for solids or
    // other cars. Tests use it to set up a junction. It gives the car's
    // index, or std::nullopt when the pool is full, or the edge has no lane
    // path to follow.
    std::optional<std::size_t> startCar(PhysicsWorld& physics, Cars& cars, std::size_t edge,
                                        float station, std::uint32_t seed);

    // The junction zones (junctions.hpp).
    [[nodiscard]] const JunctionZones& zones() const { return zones_; }

    // Each pair of AI cars that crashed in the last step: their boxes touch
    // (kTrafficTouchMargin), neither is stranded, and no crash excuse covers
    // either of them (kCrashExcuseSteps). Each pair is (lower index, higher
    // index), in order.
    [[nodiscard]] std::span<const std::pair<std::size_t, std::size_t>> crashes() const {
        return crashes_;
    }
    // How many steps ended with two AI cars touching, excused or not.
    [[nodiscard]] std::uint64_t contactSteps() const { return contactSteps_; }
    // How many times the junction watchdog let a car in (junctions.hpp).
    [[nodiscard]] std::uint64_t junctionTimeouts() const { return junctionTimeouts_; }

    // --- Questions about car `car`, an index into Cars ---
    // Each one is false for a car that is not an AI car on the streets now.

    // True if the car's agent gave up (see TrafficAgent::stranded).
    [[nodiscard]] bool stranded(std::size_t car) const;
    // True if the car is not stranded, is more than kMaxLaneError off its
    // lane, and no touch excuses it (see kMaxLaneError).
    [[nodiscard]] bool leftLane(std::size_t car) const;
    // True if the car is active and farther than the despawn distance plus
    // kTrafficDespawnSlack from the center of the last spawn pass.
    [[nodiscard]] bool pastDespawn(const Cars& cars, std::size_t car) const;

private:
    // One slot of the pool.
    struct Slot {
        std::size_t car = 0; // the index in Cars
        // The AI driver, while the car is on the streets.
        std::optional<TrafficAgent> agent;
        // Steps of driving left until a touch is too long ago to excuse the
        // car for going off its lane (see kMaxLaneError).
        int contactStepsLeft = 0;
        // True while the car is off its lane because of a touch.
        bool offLaneExcused = false;
        // How long the car has stood behind the same obstacle (gap.hpp).
        StandingWait wait;
        // Its pass through the next group of junction zones (junctions.hpp).
        JunctionPass pass;
        // Steps left until a crash is its own fault again (kCrashExcuseSteps).
        int crashExcuseSteps = 0;
    };

    // What drive() works out for one car before the junction rules judge it.
    struct CarStep {
        std::vector<float> stations; // the agent's path stations
        // The junction zones on its way (zonesAhead()). The first `group`
        // of them are its group (groupSize()).
        std::vector<ZonePass> zones;
        std::size_t group = 0;
        float toLine = 0.0F; // from the front bumper to the stop line, meters
        float rear = 0.0F;   // the rear bumper, meters along the path
        float speed = 0.0F;  // forward, never below zero
        // What leaves no room on its way through the group (rule 2).
        std::optional<Vec2> wayBlocker;
        bool held = false;       // the junction rules stop it at its stop line
        bool byWatchdog = false; // a zone let it in only by the watchdog

        [[nodiscard]] std::span<const ZonePass> groupZones() const {
            return std::span(zones).first(group);
        }
    };

    // The lines where cars may appear: the lane of each edge of
    // spawnEdges(). Line k of the sampler is the lane of edge edges[k].
    struct SpawnLines {
        std::vector<std::size_t> edges;
        SpawnSampler sampler;
    };
    [[nodiscard]] static SpawnLines findSpawnLines(const Routes& routes);

    // The graph nodes, filed in grid cells, so a spot only checks the nodes
    // near it. Each cell lists every node within kTrafficNodeClearance of it.
    using NodeCell = std::vector<Vec2>;
    [[nodiscard]] static GridIndex<NodeCell> nodeGrid(std::span<const Vec2> nodes);

    // Removes the cars that are too far away, or stranded and out of view.
    void despawn(PhysicsWorld& physics, Cars& cars, float viewRadius);
    // Adds cars between `inner` and the ring's outer edge, into free slots.
    // It makes `tries` tries, or stops when the pool is full. Each try adds
    // at most one car.
    void spawn(PhysicsWorld& physics, Cars& cars, const TrafficSurroundings& around,
               const SolidTest& touchesSolid, float inner, std::size_t tries);
    // Each AI car's agent picks its input for this step.
    void drive(const PhysicsWorld& physics, const Cars& cars, const TrafficSurroundings& around,
               std::vector<Cars::Driver>& drivers);
    // Fills in carSteps_[s] for each slot s with an agent that is not
    // stranded, and moves its junction pass on.
    void seeJunctions(const PhysicsWorld& physics, const Cars& cars);
    // Judges each zone with the junction rules. It sets CarStep::held, and
    // commits the cars that go. A car goes only if every zone of its group
    // lets it in.
    void judgeJunctions(const PhysicsWorld& physics, const Cars& cars,
                        const TrafficSurroundings& around);
    // The first car or person that leaves no room on the car's way through
    // its group of zones (rule 2 in junctions.hpp): its center, or
    // std::nullopt if the way is clear.
    [[nodiscard]] std::optional<Vec2> wayBlocker(const Slot& slot, const PhysicsWorld& physics,
                                                 const Cars& cars,
                                                 const TrafficSurroundings& around,
                                                 const CarStep& car);
    // Finds the AI cars that touch, spreads the crash excuses, and lists
    // the crashes (see afterStep()).
    void noteCrashes(const Cars& cars, const TrafficSurroundings& around);
    // The nearest thing in the corridor ahead of the car in `slot`, which
    // has an agent. `position` and `now` are the car's.
    [[nodiscard]] std::optional<Obstacle> nearestAhead(const Slot& slot, const Cars& cars,
                                                       const TrafficSurroundings& around,
                                                       Vec2 position, const CarMotion& now);

    // True if `p` is closer than kTrafficNodeClearance to a graph node.
    [[nodiscard]] bool nearNode(Vec2 p) const;
    // True if a moving car (an AI car or the player's) is closer than
    // kTrafficSpawnCarGap to `p`, or a person is too close (see above).
    [[nodiscard]] bool crowded(const Cars& cars, const TrafficSurroundings& around, Vec2 p) const;

    // The slot of car `car`, or nullptr for a car that is not in the pool.
    [[nodiscard]] const Slot* slotOf(std::size_t car) const;

    Routes routes_;
    JunctionZones zones_;
    SpawnLines spawnLines_;
    GridIndex<NodeCell> nodes_;
    // Every active car, by place, for the gap keeping.
    CarGrid carGrid_;
    // The cars near one corridor. It is kept between calls, so the search
    // does not allocate a new list for every car in every step.
    std::vector<std::size_t> nearbyCars_;
    std::vector<Slot> slots_; // in car order, as Cars::trafficCars()
    // One for each slot. seeJunctions() fills it anew in each step, and
    // judgeJunctions() and drive() read it.
    std::vector<CarStep> carSteps_;
    std::uint64_t step_ = 0; // how many times drive() ran: the clock of rule 4
    std::vector<std::pair<std::size_t, std::size_t>> crashes_;
    std::uint64_t contactSteps_ = 0;
    std::uint64_t junctionTimeouts_ = 0;
    // Picks where cars appear, their colors and their agents' seeds.
    Mulberry32 rng_{kTrafficSeed};
    bool filled_ = false; // true once the first step filled the pool
    // The center and ring of the last spawn and despawn pass.
    Vec2 spawnCenter_;
    SpawnRing ring_;
};

} // namespace haganav::core
