#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/detour.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/traffic.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

// The police cars in the traffic (#414): patrols, and cars that a chase
// drives ("chasers"). Nothing in the World starts them yet. So these tests
// run the traffic on its own, with only the cars each test needs.

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kCarLength = 2.0F * kCarHalfSize.x;
constexpr float kTouching = 0.004F; // Box2D lets two boxes at rest be this far apart

// Two streets that cross at (0, 0), inside a square ring road. Each street
// runs kArm meters from the middle to the ring. The bounds reach far past
// them, so a test can put a car far away.
constexpr float kArm = 200.0F;
constexpr float kCityHalf = 1000.0F;
// The streets are narrow, so a car that stands askew blocks both lanes.
constexpr float kStreetWidth = 4.8F;
constexpr float kLaneRight = kStreetWidth / 4.0F; // from the center line to a lane

// The nodes, and the two edges the tests start cars on.
enum Node : std::size_t { kMiddle, kEast, kNorth, kWest, kSouth, kNe, kNw, kSw, kSe };
constexpr std::size_t kFromWest = 0; // the lane from the west to the middle
constexpr std::size_t kToWest = 1;   // the same street, the other way
constexpr std::size_t kFromSouth = 4;

CityMap crossCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    map.graph.nodes = {{0.0F, 0.0F}, {kArm, 0.0F},  {0.0F, kArm},   {-kArm, 0.0F}, {0.0F, -kArm},
                       {kArm, kArm}, {-kArm, kArm}, {-kArm, -kArm}, {kArm, -kArm}};
    const auto street = [&map](const std::vector<std::size_t>& nodes) {
        Road road;
        road.kind = "residential";
        road.drivable = true;
        road.width = kStreetWidth;
        for (const std::size_t n : nodes) {
            road.points.push_back(map.graph.nodes[n]);
        }
        const std::size_t index = map.roads.size();
        for (std::size_t k = 0; k + 1 < nodes.size(); ++k) {
            const float length = lengthOf(sub(road.points[k + 1], road.points[k]));
            map.graph.edges.push_back({nodes[k], nodes[k + 1], length, index});
            map.graph.edges.push_back({nodes[k + 1], nodes[k], length, index});
        }
        map.roads.push_back(std::move(road));
    };
    street({kWest, kMiddle, kEast});
    street({kSouth, kMiddle, kNorth});
    street({kEast, kNe, kNorth, kNw, kWest, kSw, kSouth, kSe, kEast});
    return map;
}

Vec2 facingOf(float heading) {
    return {std::cos(heading), std::sin(heading)};
}

// The traffic with its cars, and no World around it. The player stands far
// away. `aiCars` is the size of the traffic pool. A test that starts them all
// leaves no free slot, so no other car ever appears.
struct Scene {
    static constexpr std::size_t kLooseCars = 3;
    static constexpr std::size_t kPolice = 2;

    PhysicsWorld physics;
    Cars cars;
    std::optional<Traffic> traffic;
    TrafficSurroundings around;
    // What the drivers of the chasers do in the next step.
    std::vector<Cars::Driver> chase;
    Vec2 center;

    explicit Scene(std::size_t aiCars) {
        const CityMap map = crossCity();
        // Cars that nobody drives. They wait far from every street.
        std::vector<ParkedCar> loose(kLooseCars);
        for (std::size_t k = 0; k < loose.size(); ++k) {
            loose[k].center = {600.0F + (20.0F * static_cast<float>(k)), 600.0F};
        }
        cars.add(physics, loose);
        cars.addTrafficPool(physics, aiCars, map.city.boundsMin);
        traffic.emplace(map, std::vector<ParkedCar>{}, cars.trafficCars());
        cars.addPolicePool(physics, kPolice, map.city.boundsMin);
        traffic->addPoliceSlots(cars.policeCars());
        around.player = {.position = {800.0F, 800.0F}, .radius = kPlayerRadius};
    }

    [[nodiscard]] std::size_t police(std::size_t k) const { return cars.policeCars()[k]; }

    // One step, in the order of World::stepMovers().
    void step() {
        constexpr float kCameraDistance = 200.0F; // the ring reaches the whole city
        std::vector<Cars::Driver> drivers;
        traffic->beforeStep(
            physics, cars, SpawnView{center, kCameraDistance}, around,
            [](const TurnedBox&) { return false; }, drivers);
        drivers.insert(drivers.end(), chase.begin(), chase.end());
        cars.beforeStep(physics, static_cast<float>(kSimStepSeconds), drivers);
        physics.step(static_cast<float>(kSimStepSeconds));
        cars.afterStep(physics);
        traffic->afterStep(physics, cars, around);
    }

    std::size_t startAi(std::size_t edge, float station, std::uint32_t seed = 1) {
        const std::optional<std::size_t> car =
            traffic->startCar(physics, cars, edge, station, seed);
        REQUIRE(car);
        return *car;
    }
    std::size_t startPatrol(std::size_t edge, float station, std::uint32_t seed = 1) {
        REQUIRE(traffic->startPatrol(physics, cars, police(0), edge, station, seed));
        return police(0);
    }
    // From now on, a chase drives police car `car`, and does this with it.
    void drive(std::size_t car, DriveInput input) {
        around.chasers = {car};
        chase = {{.car = car, .input = input}};
    }
    // Puts car `car` `gap` meters behind car `ahead`, facing the same way.
    void placeBehind(std::size_t car, std::size_t ahead, float gap, float speed = 0.0F) {
        const Vec2 forward = facingOf(cars.heading(ahead));
        cars.place(physics, car, sub(cars.position(ahead), scaled(forward, kCarLength + gap)),
                   cars.heading(ahead), scaled(forward, speed));
    }

    [[nodiscard]] TurnedBox box(std::size_t car, float margin = 0.0F) const {
        return {cars.position(car),
                {kCarHalfSize.x + margin, kCarHalfSize.y + margin},
                cars.heading(car)};
    }
    // True if two cars touch, as the crash check counts a touch.
    [[nodiscard]] bool touch(std::size_t a, std::size_t b) const {
        constexpr float kHalf = kTrafficTouchMargin / 2.0F;
        return boxTouchesBox(box(a, kHalf), box(b, kHalf));
    }
    [[nodiscard]] bool crashed(std::size_t a, std::size_t b) const {
        return std::ranges::find(traffic->crashes(), std::pair{std::min(a, b), std::max(a, b)}) !=
               traffic->crashes().end();
    }
    [[nodiscard]] float speed(std::size_t car) const { return cars.speed(physics, car); }
};

constexpr DriveInput kGas{.throttle = 1.0F};
constexpr DriveInput kStop{.throttle = 1.0F, .brake = 1.0F}; // both pedals: it holds still

// One step after which the AI car `car` is fine: no crash, and on its lane.
void stepClean(Scene& scene, std::size_t car) {
    scene.step();
    REQUIRE(scene.traffic->crashes().empty());
    REQUIRE_FALSE(scene.traffic->leftLane(car));
    REQUIRE_FALSE(scene.traffic->stranded(car));
}

} // namespace

// --- The slots --------------------------------------------------------------------

TEST_CASE("the traffic never starts a car of its own in a police slot") {
    Scene scene(2);
    // Five seconds is time for many tries to add a car. Only the two traffic
    // cars come.
    for (int i = 0; i < 5 * kSimHz; ++i) {
        scene.step();
        for (const std::size_t car : scene.cars.policeCars()) {
            REQUIRE_FALSE(scene.cars.active(car));
        }
    }
    CHECK(std::ranges::all_of(scene.cars.trafficCars(),
                              [&](std::size_t car) { return scene.cars.active(car); }));
    // The pool is full, and startCar() does not use a police slot either.
    CHECK_FALSE(scene.traffic->startCar(scene.physics, scene.cars, kFromWest, 50.0F, 1));
}

TEST_CASE("startPatrol starts the police car it is asked for, and no other car") {
    Scene scene(1);
    const auto start = [&scene](std::size_t car, std::size_t edge) {
        return scene.traffic->startPatrol(scene.physics, scene.cars, car, edge, 50.0F, 1);
    };
    CHECK_FALSE(start(0, kFromWest));                           // a car that nobody drives
    CHECK_FALSE(start(scene.cars.trafficCars()[0], kFromWest)); // a traffic car
    CHECK_FALSE(start(scene.cars.count(), kFromWest));          // no car at all
    CHECK_FALSE(start(scene.police(1), 100000));                // no such edge
    CHECK_FALSE(scene.cars.active(scene.police(1)));
    CHECK(start(scene.police(1), kFromWest));
    CHECK(scene.cars.active(scene.police(1)));
    CHECK_FALSE(scene.cars.active(scene.police(0)));
    // It is on the streets now. So it cannot start again somewhere else.
    const Vec2 at = scene.cars.position(scene.police(1));
    CHECK_FALSE(start(scene.police(1), kFromSouth));
    CHECK(scene.cars.position(scene.police(1)).x == at.x);
    // A second call with the same cars adds nothing, and breaks nothing.
    scene.traffic->addPoliceSlots(scene.cars.policeCars());
    CHECK(start(scene.police(0), kFromSouth));
}

TEST_CASE("a patrol drives its lane, and the checks for AI cars hold for it") {
    Scene scene(0);
    const std::size_t patrol = scene.startPatrol(kFromWest, 50.0F);
    const Vec2 start = scene.cars.position(patrol);
    for (int i = 0; i < 5 * kSimHz; ++i) {
        stepClean(scene, patrol);
    }
    CHECK(scene.cars.position(patrol).x > start.x + 20.0F);
    CHECK(std::abs(scene.cars.position(patrol).y - start.y) < 0.1F);

    // 1.8 m off its lane with nothing to blame: reported, as for any AI car.
    const Vec2 at = scene.cars.position(patrol);
    scene.cars.place(scene.physics, patrol, {at.x, at.y + 1.8F}, 0.0F, {});
    scene.step();
    CHECK(scene.traffic->leftLane(patrol));
    // A released car has no lane.
    scene.traffic->release(patrol);
    CHECK_FALSE(scene.traffic->leftLane(patrol));
    scene.step();
    CHECK_FALSE(scene.traffic->leftLane(patrol));
}

TEST_CASE("far from the camera a patrol leaves, and a released police car stays") {
    Scene scene(0);
    const std::size_t patrol = scene.startPatrol(kFromWest, 50.0F);
    scene.step();
    REQUIRE(scene.cars.active(patrol));
    bool released = false;
    SUBCASE("a patrol") {
    }
    SUBCASE("a released car") {
        scene.traffic->release(patrol);
        released = true;
    }
    scene.center = {900.0F, -900.0F};
    scene.step();
    CHECK(scene.cars.active(patrol) == released);
}

TEST_CASE("release leaves a traffic car alone") {
    Scene scene(1);
    const std::size_t car = scene.startAi(kFromWest, 50.0F);
    const Vec2 start = scene.cars.position(car);
    scene.step();
    scene.traffic->release(car);
    for (int i = 0; i < 3 * kSimHz; ++i) {
        stepClean(scene, car);
    }
    CHECK(scene.cars.position(car).x > start.x + 5.0F); // its agent still drives it
}

// --- Letting a car go at a bad moment ---------------------------------------------

TEST_CASE("a patrol is released in the middle of a junction, and the car that waits goes on") {
    Scene scene(1);
    // Both come up to the junction. The patrol is closer, so it goes first.
    // With this seed it turns left, across the other car's way.
    const std::size_t patrol = scene.startPatrol(kFromWest, 155.0F, 4);
    const std::size_t car = scene.startAi(kFromSouth, 145.0F);
    for (int i = 0; scene.cars.position(patrol).x < -2.0F; ++i) {
        REQUIRE(i < 15 * kSimHz);
        stepClean(scene, car);
    }
    scene.traffic->release(patrol);
    // The chase stops it right there for 3 s. The other car waits.
    scene.drive(patrol, kStop);
    for (int i = 0; i < 3 * kSimHz; ++i) {
        stepClean(scene, car);
        REQUIRE_FALSE(scene.touch(patrol, car));
        REQUIRE_FALSE(scene.traffic->onDetour(car));
    }
    REQUIRE(scene.speed(patrol) < 0.1F);
    REQUIRE(scene.speed(car) < 0.1F);
    CHECK(scene.cars.position(car).y < -kCarHalfSize.x);
    // Then the chase drives it off, and the junction is free again.
    scene.drive(patrol, kGas);
    int steps = 0;
    while (lengthOf(scene.cars.position(car)) < 15.0F || scene.cars.position(car).y < -10.0F) {
        REQUIRE(++steps < 10 * kSimHz);
        stepClean(scene, car);
        REQUIRE_FALSE(scene.touch(patrol, car));
    }
}

TEST_CASE("a patrol is released on a detour, and the car that comes the other way goes on") {
    Scene scene(1);
    const std::size_t patrol = scene.startPatrol(kFromWest, 60.0F);
    const std::size_t still = 0;
    const Vec2 start = scene.cars.position(patrol);
    // A car that nobody drives stands in the patrol's lane, 25 m ahead.
    scene.cars.place(scene.physics, still, {start.x + 25.0F, start.y}, 0.0F, {});
    // The other car waits at first, far down the other lane.
    const std::size_t car = scene.startAi(kToWest, 40.0F);
    const Vec2 waits = scene.cars.position(car);
    const float turned = scene.cars.heading(car);
    // The patrol pulls out until it is well into the other lane.
    for (int i = 0; scene.cars.position(patrol).y < start.y + 1.2F; ++i) {
        REQUIRE(i < 30 * kSimHz);
        scene.cars.place(scene.physics, car, waits, turned, {});
        stepClean(scene, patrol);
    }
    REQUIRE(scene.traffic->onDetour(patrol));

    scene.traffic->release(patrol);
    CHECK_FALSE(scene.traffic->onDetour(patrol));
    // The chase takes it away at once, off the street. Only the place it
    // meant to drive through is left, and nobody holds that now.
    scene.drive(patrol, kStop);
    scene.cars.place(scene.physics, patrol, {start.x, 60.0F}, 0.0F, {});
    float slowest = 100.0F;
    int steps = 0;
    while (scene.cars.position(car).x > start.x) {
        REQUIRE(++steps < 30 * kSimHz);
        stepClean(scene, car);
        if (steps > 4 * kSimHz) {
            slowest = std::min(slowest, scene.speed(car));
        }
    }
    CHECK(slowest > 5.0F); // it never stopped for the old detour
}

TEST_CASE("a patrol is released in a knot, and the other car goes on") {
    Scene scene(1);
    // The AI car's nose points 25 degrees to the left. So its corner is in
    // the other lane. The patrol stands there, 7.5 m ahead, and faces it.
    // Each one waits for the other, until one of them backs up.
    const std::size_t car = scene.startAi(kFromWest, 60.0F);
    const Vec2 at = scene.cars.position(car);
    // The lane to the west starts at x = 0, so this is close to its place.
    const std::size_t patrol = scene.startPatrol(kToWest, -(at.x + 7.5F));
    scene.cars.place(scene.physics, car, at, 25.0F * kPi / 180.0F, {});
    scene.cars.place(scene.physics, patrol, {at.x + 7.5F, at.y + (2.0F * kLaneRight)}, kPi, {});
    bool patrolYields = false;
    SUBCASE("the AI car gives way to the patrol") {
    }
    SUBCASE("the patrol gives way") {
        // A car right behind the AI car leaves it no room to back up.
        scene.placeBehind(0, car, 0.3F);
        patrolYields = true;
    }
    const std::size_t yields = patrolYields ? patrol : car;
    for (int i = 0; !scene.traffic->yielding(yields); ++i) {
        REQUIRE(i < 10 * kSimHz);
        stepClean(scene, car);
    }
    scene.traffic->release(patrol);
    CHECK_FALSE(scene.traffic->yielding(patrol));
    CHECK_FALSE(scene.traffic->inKnot(patrol));
    // The chase backs it away from there, down its lane.
    scene.drive(patrol, DriveInput{.brake = 1.0F});
    int steps = 0;
    while (scene.cars.position(car).x < at.x + 15.0F) {
        REQUIRE(++steps < 20 * kSimHz);
        stepClean(scene, car);
        REQUIRE_FALSE(scene.touch(patrol, car));
    }
}

// --- What a chaser's touch excuses --------------------------------------------------

namespace {

// Two AI cars that stand nose to tail in the lane from the west, so close
// that they touch: `back` and `front`.
struct Pair {
    std::size_t back = 0;
    std::size_t front = 0;
};
Pair touchingPair(Scene& scene) {
    return {.back = scene.startAi(kFromWest, 60.0F, 1),
            .front = scene.startAi(kFromWest, 60.0F + kCarLength + kTouching, 2)};
}

} // namespace

TEST_CASE("a moving chaser excuses the AI cars it touches, a standing one and a patrol do not") {
    Scene scene(2);
    const Pair pair = touchingPair(scene);
    const std::size_t police = scene.startPatrol(kFromWest, 60.0F - kCarLength - 1.0F);
    bool excused = false;
    bool patrol = false;
    SUBCASE("a moving chaser") {
        scene.traffic->release(police);
        scene.drive(police, kGas);
        scene.placeBehind(police, pair.back, 0.002F, 1.0F);
        excused = true;
    }
    SUBCASE("a chaser that stands still") {
        scene.traffic->release(police);
        scene.drive(police, kStop);
        scene.placeBehind(police, pair.back, 0.002F);
    }
    SUBCASE("a moving patrol") {
        scene.placeBehind(police, pair.back, 0.002F, 3.0F);
        patrol = true;
    }
    SUBCASE("a moving patrol, listed as a chaser by mistake") {
        scene.around.chasers = {police};
        scene.placeBehind(police, pair.back, 0.002F, 3.0F);
        patrol = true;
    }
    SUBCASE("a released car that moves, but that no chase drives") {
        scene.traffic->release(police);
        scene.placeBehind(police, pair.back, 0.002F, 1.0F);
    }
    scene.step();
    REQUIRE(scene.touch(police, pair.back));
    REQUIRE(scene.touch(pair.back, pair.front));
    CHECK(scene.crashed(pair.back, pair.front) == !excused);
    // A crash with the police car itself counts only for a patrol.
    CHECK(scene.crashed(police, pair.back) == patrol);
}

TEST_CASE("a chaser that another chaser pushed excuses nothing once it stands") {
    // A car that nobody drives counts as the pushing car for 0.5 s (see
    // kPlayerPushExcuseSteps). Somebody drives a chaser, so it gets no such
    // mark.
    Scene scene(2);
    const Pair pair = touchingPair(scene);
    // A car that nobody drives, 1 m ahead of the two, keeps them there.
    scene.cars.place(scene.physics, 0,
                     add(scene.cars.position(pair.front), {kCarLength + 1.0F, 0.0F}), 0.0F, {});
    const std::size_t pushed = scene.startPatrol(kFromWest, 20.0F);
    scene.traffic->release(pushed);
    const std::size_t pusher = scene.police(1);
    REQUIRE(scene.traffic->startPatrol(scene.physics, scene.cars, pusher, kFromWest, 10.0F, 1));
    scene.traffic->release(pusher);
    scene.drive(pushed, kStop);
    scene.around.chasers.push_back(pusher);
    scene.placeBehind(pusher, pushed, 0.002F, 2.0F);
    scene.step();
    REQUIRE(scene.touch(pusher, pushed));
    // One step later, the pushed car stands behind two AI cars that touch.
    scene.cars.deactivate(scene.physics, pusher);
    scene.placeBehind(pushed, pair.back, 0.002F);
    scene.step();
    REQUIRE(scene.touch(pushed, pair.back));
    REQUIRE(scene.touch(pair.back, pair.front));
    CHECK(scene.crashed(pair.back, pair.front));
}

TEST_CASE("the excuse from a chaser's touch runs out after 3 s") {
    Scene scene(2);
    // Two AI cars wait 1 m apart behind a car that nobody drives. A chaser
    // rolls into the back one, and is gone after that step.
    const std::size_t back = scene.startAi(kFromWest, 60.0F, 1);
    const std::size_t front = scene.startAi(kFromWest, 60.0F + kCarLength + 1.0F, 2);
    scene.cars.place(scene.physics, 0,
                     add(scene.cars.position(front), {kCarLength + kStandstillGap, 0.0F}), 0.0F,
                     {});
    const std::size_t chaser = scene.startPatrol(kFromWest, 20.0F);
    scene.traffic->release(chaser);
    scene.drive(chaser, kGas);
    scene.placeBehind(chaser, back, 0.002F, 1.0F);
    scene.step();
    REQUIRE(scene.touch(chaser, back));
    scene.cars.deactivate(scene.physics, chaser);
    scene.around.chasers.clear();
    scene.chase.clear();

    // The excuse holds in the step of the touch and in the 179 after it.
    int steps = 0;
    SUBCASE("in its last step") {
        steps = kCrashExcuseSteps - 1;
    }
    SUBCASE("one step later") {
        steps = kCrashExcuseSteps;
    }
    for (int i = 1; i < steps; ++i) {
        scene.step();
        REQUIRE_FALSE(scene.touch(back, front));
    }
    // Now they touch, for the first time.
    scene.placeBehind(back, front, kTouching);
    scene.step();
    REQUIRE(scene.touch(back, front));
    REQUIRE_FALSE(scene.traffic->stranded(back));
    CHECK(scene.crashed(back, front) == (steps == kCrashExcuseSteps));
}

TEST_CASE("a chaser shoves a parked car into an AI car, into the next: no crash") {
    // The case of #258, with a police car in the place of the player's car.
    for (const float hit : {13.0F, 25.0F}) {
        for (const bool chased : {true, false}) {
            CAPTURE(hit);
            CAPTURE(chased);
            Scene scene(2);
            // Two AI cars wait in the lane, behind a car that nobody drives.
            const std::size_t back = scene.startAi(kFromWest, 60.0F, 1);
            const std::size_t front =
                scene.startAi(kFromWest, 60.0F + kCarLength + kStandstillGap, 2);
            const std::size_t wall = 0;
            const std::size_t pushed = 1;
            scene.cars.place(scene.physics, wall,
                             add(scene.cars.position(front), {kCarLength + kStandstillGap, 0.0F}),
                             0.0F, {});
            const std::size_t chaser = scene.startPatrol(kFromWest, 20.0F);
            scene.traffic->release(chaser);
            for (int i = 0; i < kSimHz; ++i) {
                stepClean(scene, back);
            }
            // The parked car stands 1 m behind them. The police car comes
            // from behind, with the gas held down for 3 s.
            scene.placeBehind(pushed, back, 1.0F);
            scene.placeBehind(chaser, pushed, 0.3F, hit);
            scene.drive(chaser, kGas);
            if (!chased) {
                scene.around.chasers.clear(); // no chase: just a car that hits another one
            }
            const std::uint64_t contactsBefore = scene.traffic->contactSteps();
            bool reported = false;
            for (int i = 0; i < 3 * kSimHz; ++i) {
                scene.step();
                reported = reported || scene.crashed(back, front);
                // It never touches an AI car itself.
                REQUIRE_FALSE(scene.touch(chaser, back));
            }
            REQUIRE(scene.traffic->contactSteps() > contactsBefore);
            CHECK(reported == !chased);
        }
    }
}

// --- A chaser that stands for a moment ----------------------------------------------

TEST_CASE("an AI car waits behind a chaser that stands, and does not drive around it") {
    Scene scene(1);
    const std::size_t car = scene.startAi(kFromWest, 40.0F);
    const std::size_t chaser = scene.startPatrol(kFromWest, 80.0F);
    scene.traffic->release(chaser);
    scene.drive(chaser, kStop);
    const auto detours = [&](int seconds) {
        for (int i = 0; i < seconds * kSimHz; ++i) {
            stepClean(scene, car);
            if (scene.traffic->onDetour(car)) {
                return true;
            }
        }
        return false;
    };
    CHECK_FALSE(detours(20));
    CHECK(scene.speed(car) < 0.1F); // it got there, and waits
    // The chase lets the car go, and nobody drives it. Then it is a still
    // car like any other.
    scene.around.chasers.clear();
    scene.chase.clear();
    CHECK(detours(5));
}

TEST_CASE("an AI car off its line waits for a chaser that its corner would hit") {
    Scene scene(1);
    // The AI car stands 0.9 m left of its line, its nose 20 degrees to the
    // left. The police car stands in the other lane, where that corner
    // swings (see kStartSweepOutside).
    const std::size_t car = scene.startAi(kFromWest, 60.0F);
    const Vec2 line = scene.cars.position(car);
    const Vec2 at{line.x, line.y + 0.9F};
    scene.cars.place(scene.physics, car, at, 20.0F * kPi / 180.0F, {});
    const std::size_t police = scene.startPatrol(kToWest, 20.0F);
    scene.traffic->release(police);
    scene.cars.place(scene.physics, police, {line.x + 5.5F, line.y + (2.0F * kLaneRight)}, kPi, {});
    bool waits = false;
    SUBCASE("a chase drives it") {
        scene.drive(police, kStop);
        waits = true;
    }
    SUBCASE("nobody drives it, so it would never move away") {
    }
    for (int i = 0; i < 3 * kSimHz; ++i) {
        scene.step();
    }
    CHECK((lengthOf(sub(scene.cars.position(car), at)) < 0.3F) == waits);
}
