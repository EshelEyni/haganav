// A car that hits a wall fast, at an angle, while it turns (#287). The tests
// drive one car with Cars and PhysicsWorld, with no city around it.
#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/parked_cars.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

constexpr float radians(float degrees) {
    return degrees * std::numbers::pi_v<float> / 180.0F;
}

// Boxes that never move.
using Walls = std::vector<TurnedBox>;

// Every scene has its wall south of y = 0, so the throws below go south.
// One long flat wall.
const Walls kLongWall{{.center = {0.0F, -5.0F}, .halfSize = {100.0F, 5.0F}}};
// The corner of a building, at the origin.
const Walls kCorner{{.center = {10.0F, -5.0F}, .halfSize = {10.0F, 5.0F}}};
// Two walls that meet at the origin: one south, and one east.
const Walls kTwoWalls{{.center = {-45.0F, -5.0F}, .halfSize = {55.0F, 5.0F}},
                      {.center = {5.0F, 20.0F}, .halfSize = {5.0F, 30.0F}}};
// A gate between two buildings, 3 m wide: two corners, one on each side.
const Walls kGate{{.center = {10.0F, -5.0F}, .halfSize = {10.0F, 5.0F}},
                  {.center = {-13.0F, -5.0F}, .halfSize = {10.0F, 5.0F}}};

// Two walls that lean toward each other. The gap between them gets narrower
// to the south, so a car that drives in gets jammed.
Walls makeFunnel(float leanDegrees) {
    const Vec2 half{5.0F, 12.0F};
    const float lean = radians(leanDegrees);
    return {{.center = {6.4F, 0.0F}, .halfSize = half, .heading = -lean},
            {.center = {-6.4F, 0.0F}, .halfSize = half, .heading = lean}};
}

void addWalls(PhysicsWorld& physics, const Walls& walls) {
    const b2BodyId solids = physics.addStaticBody();
    for (const TurnedBox& wall : walls) {
        const Vec2 along{std::cos(wall.heading), std::sin(wall.heading)};
        const Vec2 across{-along.y, along.x};
        const auto corner = [&](float x, float y) {
            return Vec2{wall.center.x + (along.x * x) + (across.x * y),
                        wall.center.y + (along.y * x) + (across.y * y)};
        };
        const Vec2 half = wall.halfSize;
        REQUIRE(physics.addPolygonShape(
            solids, std::array{corner(-half.x, -half.y), corner(half.x, -half.y),
                               corner(half.x, half.y), corner(-half.x, half.y)}));
    }
}

// How a car starts: thrown like this, it slides and turns.
struct Throw {
    Vec2 at;
    float heading = 0.0F; // radians
    Vec2 velocity;
    float turnRate = 0.0F; // radians per second
};

// True if the car's box, made `smaller` meters smaller on every side,
// touches a wall.
bool insideWall(const Walls& walls, Vec2 at, float heading, float smaller) {
    const TurnedBox inner{.center = at,
                          .halfSize = {kCarHalfSize.x - smaller, kCarHalfSize.y - smaller},
                          .heading = heading};
    return std::ranges::any_of(
        walls, [&inner](const TurnedBox& wall) { return boxTouchesBox(inner, wall); });
}

// One car among walls, driven the way World drives it.
class Scene {
public:
    Scene(const Walls& walls, const Throw& start) {
        addWalls(physics_, walls);
        cars_.add(physics_, std::vector{ParkedCar{.center = start.at, .heading = 0.0F, .look = 0}});
        cars_.place(physics_, 0, start.at, start.heading, start.velocity);
        physics_.setAngularVelocity(cars_.body(0), start.turnRate);
    }

    void step(DriveInput input) {
        const std::array drivers{Cars::Driver{.car = 0, .input = input}};
        cars_.beforeStep(physics_, kStep, drivers);
        physics_.step(kStep);
        cars_.afterStep(physics_);
    }

    [[nodiscard]] Vec2 position() const { return cars_.position(0); }
    [[nodiscard]] Vec2 previousPosition() const { return cars_.previousPosition(0); }
    [[nodiscard]] float heading() const { return cars_.heading(0); }
    [[nodiscard]] float speed() const { return cars_.speed(physics_, 0); }
    [[nodiscard]] float turnRate() const { return physics_.angularVelocity(cars_.body(0)); }

private:
    PhysicsWorld physics_;
    Cars cars_;
};

// The same car with plain Box2D: nothing moves it out of a wall. The tests
// compare the game's car with this one.
class PlainScene {
public:
    PlainScene(const Walls& walls, const Throw& start) {
        addWalls(physics_, walls);
        // The same steps as in Scene, so both cars start with the same bits.
        body_ = physics_.addCarBody(start.at, 0.0F, kCarHalfSize, kCarDensity, false);
        physics_.setSafetyFactor(body_, kCarSafetyFactor);
        physics_.setBullet(body_, true);
        physics_.teleport(body_, start.at, start.heading);
        physics_.setVelocity(body_, start.velocity);
        physics_.setAngularVelocity(body_, start.turnRate);
    }

    void step(DriveInput input) {
        const CarMotion now{.velocity = physics_.velocity(body_),
                            .heading = physics_.heading(body_),
                            .turnRate = physics_.angularVelocity(body_),
                            .rearSlip = rearSlip_};
        const CarMotion next = stepCarMotion(now, input, true, kStep);
        rearSlip_ = next.rearSlip;
        physics_.setVelocity(body_, next.velocity);
        physics_.setAngularVelocity(body_, next.turnRate);
        physics_.step(kStep);
    }

    [[nodiscard]] Vec2 position() const { return physics_.position(body_); }
    [[nodiscard]] float heading() const { return physics_.heading(body_); }
    [[nodiscard]] float turnRate() const { return physics_.angularVelocity(body_); }
    [[nodiscard]] float speed() const {
        const Vec2 v = physics_.velocity(body_);
        return std::hypot(v.x, v.y);
    }

private:
    PhysicsWorld physics_;
    b2BodyId body_{};
    float rearSlip_ = 0.0F;
};

// The energy of a car that moves and spins, per kilogram: v^2 / 2 plus
// k * w^2 / 2. For a box, k is (length^2 + width^2) / 12. The speed alone may
// grow in a hit, because a wall can turn spin into speed.
float energy(float speed, float turnRate) {
    constexpr float kSpin =
        ((kCarHalfSize.x * kCarHalfSize.x) + (kCarHalfSize.y * kCarHalfSize.y)) / 3.0F;
    return ((speed * speed) + (kSpin * turnRate * turnRate)) / 2.0F;
}

// The throws for one scene: near 25 m/s, with many angles and turn rates.
// They all head south, for a point near the origin, and start clear of every
// wall.
std::vector<Throw> makeThrows(const Walls& walls) {
    std::vector<Throw> throws;
    for (const float speed : {20.0F, 25.0F, kCarTopSpeed}) {
        for (const float way : {-15.0F, -40.0F, -65.0F, -85.0F, -120.0F}) {
            for (const float slide : {0.0F, 30.0F, 90.0F, 150.0F, -45.0F}) {
                for (const float turnRate : {-9.0F, -3.0F, 0.0F, 3.0F, 9.0F}) {
                    for (const float aim : {-1.0F, -0.4F, 0.2F}) {
                        const Vec2 velocity{speed * std::cos(radians(way)),
                                            speed * std::sin(radians(way))};
                        // 0.15 s before the car's center gets to a point
                        // 2.5 m north of the wall.
                        const Vec2 at{aim - (0.15F * velocity.x), 2.5F - (0.15F * velocity.y)};
                        const Throw start{.at = at,
                                          .heading = radians(way + slide),
                                          .velocity = velocity,
                                          .turnRate = turnRate};
                        if (!insideWall(walls, at, start.heading, 0.0F)) {
                            throws.push_back(start);
                        }
                    }
                }
            }
        }
    }
    return throws;
}

} // namespace

TEST_CASE("a fast car that turns as it hits a wall never sinks in, and is never thrown off") {
    struct Named {
        std::string name;
        const Walls* walls; // not owned
    };
    for (const auto& [name, walls] :
         {Named{"long wall", &kLongWall}, Named{"corner of a building", &kCorner},
          Named{"two walls that meet", &kTwoWalls}, Named{"gate", &kGate}}) {
        CAPTURE(name);
        const std::vector<Throw> throws = makeThrows(*walls);
        REQUIRE(throws.size() > 500);
        int sunkTooDeep = 0;
        int leftSunk = 0;
        int tooFast = 0;
        for (const Throw& start : throws) {
            Scene scene(*walls, start);
            const DriveInput input{.throttle = 1.0F, .steer = start.turnRate < 0.0F ? 1.0F : -1.0F};
            for (int i = 0; i < kSimHz; ++i) {
                scene.step(input);
                const Vec2 at = scene.position();
                // The rule that World::checkInvariants() checks.
                sunkTooDeep +=
                    insideWall(*walls, at, scene.heading(), kSolidOverlapTolerance) ? 1 : 0;
                // The stricter promise of kCarMaxSink, with 1 mm for rounding.
                leftSunk += insideWall(*walls, at, scene.heading(), kCarMaxSink + 0.001F) ? 1 : 0;
                tooFast += carFasterThanTopSpeed(scene.previousPosition(), at) ? 1 : 0;
            }
        }
        CHECK(sunkTooDeep == 0);
        CHECK(leftSunk == 0);
        CHECK(tooFast == 0);
    }
}

TEST_CASE("a car away from the corner of a wall drives just as plain Box2D moves it") {
    // Bit for bit the same: the help must not touch a car that needs none.
    struct Drive {
        std::string name;
        Throw start;
    };
    // The parts of a drive, 1 s each: gas, a hard turn, a drift with the
    // handbrake, grip again, the brake.
    constexpr std::array<DriveInput, 5> kParts{{
        {.throttle = 1.0F},
        {.throttle = 1.0F, .steer = 1.0F},
        {.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F},
        {.throttle = 1.0F, .steer = -1.0F},
        {.brake = 1.0F},
    }};
    for (const auto& [name, start] :
         {Drive{.name = "open ground", .start = {.at = {0.0F, 200.0F}, .velocity = {25.0F, 0.0F}}},
          // Into the wall at 10 degrees. The car scrapes along it. The hard
          // right turn then presses it against the wall.
          Drive{.name = "along a wall",
                .start = {.at = {-90.0F, 3.0F},
                          .heading = radians(-10.0F),
                          .velocity = {25.0F * std::cos(radians(10.0F)),
                                       -25.0F * std::sin(radians(10.0F))}}}}) {
        CAPTURE(name);
        Scene game(kLongWall, start);
        PlainScene plain(kLongWall, start);
        int different = 0;
        for (const DriveInput& input : kParts) {
            for (int i = 0; i < kSimHz; ++i) {
                game.step(input);
                plain.step(input);
                const bool same =
                    game.position().x == plain.position().x &&
                    game.position().y == plain.position().y && game.heading() == plain.heading() &&
                    game.speed() == plain.speed() && game.turnRate() == plain.turnRate();
                different += same ? 0 : 1;
            }
        }
        CHECK(different == 0);
    }
}

TEST_CASE("a car that clips a wall's corner drives on, and gets no speed from it") {
    // Compare with plain Box2D. There the car sinks in, but it also drives
    // on. The help changes the car's place by centimeters. It must not hold
    // the car at the wall, and it must not speed it up.
    float gameSum = 0.0F;
    float plainSum = 0.0F;
    // The most energy that one step added, per kilogram, in (m/s) squared.
    float gameGain = 0.0F;
    float plainGain = 0.0F;
    int count = 0;
    for (const Throw& start : makeThrows(kCorner)) {
        Scene game(kCorner, start);
        PlainScene plain(kCorner, start);
        // No pedals, so only the hit and the tires change the speed.
        const auto helped = [&game, &plain] {
            return game.position().x != plain.position().x ||
                   game.position().y != plain.position().y;
        };
        float gameBefore = energy(game.speed(), game.turnRate());
        float plainBefore = energy(plain.speed(), plain.turnRate());
        for (int i = 0; i < kSimHz; ++i) {
            game.step({});
            plain.step({});
            const float gameNow = energy(game.speed(), game.turnRate());
            const float plainNow = energy(plain.speed(), plain.turnRate());
            gameGain = std::max(gameGain, gameNow - gameBefore);
            plainGain = std::max(plainGain, plainNow - plainBefore);
            gameBefore = gameNow;
            plainBefore = plainNow;
        }
        if (!helped()) {
            continue; // the car never sank in, so both cars did the same
        }
        gameSum += std::hypot(game.position().x - start.at.x, game.position().y - start.at.y);
        plainSum += std::hypot(plain.position().x - start.at.x, plain.position().y - start.at.y);
        ++count;
    }
    REQUIRE(count > 20);
    MESSAGE(count << " throws got help. Mean way in 1 s: game "
                  << gameSum / static_cast<float>(count) << " m, plain Box2D "
                  << plainSum / static_cast<float>(count)
                  << " m. Most energy gained in a step: game " << gameGain << ", plain Box2D "
                  << plainGain);
    CHECK(gameSum == doctest::Approx(plainSum).epsilon(0.02));
    CHECK(gameGain < plainGain + 0.1F);
}

TEST_CASE("a car jammed between two walls stands still, and backs out as in plain Box2D") {
    // Each wall pushes the car into the other one. So the help moves it to
    // and fro by millimeters inside one step. After the step, the car must
    // be where it was, or it would shake on the screen.
    // In the 20 degree gap, the car can back out. In the 10 degree gap, the
    // walls' friction holds it, with the help and without it.
    for (const float lean : {10.0F, 20.0F}) {
        CAPTURE(lean);
        const Walls funnel = makeFunnel(lean);
        const Throw start{
            .at = {0.0F, 18.0F}, .heading = radians(-90.0F), .velocity = {0.0F, -28.0F}};
        Scene game(funnel, start);
        PlainScene plain(funnel, start);
        int sunkTooDeep = 0;
        for (int i = 0; i < 4 * kSimHz; ++i) {
            game.step({.throttle = 1.0F});
            plain.step({.throttle = 1.0F});
            sunkTooDeep +=
                insideWall(funnel, game.position(), game.heading(), kSolidOverlapTolerance) ? 1 : 0;
        }
        CHECK(sunkTooDeep == 0);
        CHECK(game.position().y != plain.position().y); // it did get help
        float shake = 0.0F;
        for (int i = 0; i < kSimHz; ++i) {
            game.step({.throttle = 1.0F});
            plain.step({.throttle = 1.0F});
            const Vec2 from = game.previousPosition();
            const Vec2 to = game.position();
            shake = std::max(shake, std::hypot(to.x - from.x, to.y - from.y));
        }
        CHECK(shake < 0.001F); // less than 1 mm in a step
        // The brake pedal drives backward, out of the gap.
        for (int i = 0; i < 2 * kSimHz; ++i) {
            game.step({.brake = 1.0F});
            plain.step({.brake = 1.0F});
        }
        CHECK(game.position().y > plain.position().y - 0.5F);
    }
}

TEST_CASE("a parked car that a fast car rams into a wall ends up beside it, not in it") {
    // The fast car hits the parked car away from the wall, and squeezes it
    // into the wall. That can press it more than 40 cm in, in one step. So
    // this test fails with kCarMaxPushOut at 0.1, and at 0.3.
    struct Parked {
        std::string name;
        Vec2 at;
        float heading = 0.0F;
        float aim = 0.0F; // how far east of the parked car's center it is hit
    };
    const std::array parkedCars{
        // Its tail is 6 mm from the wall. The fast car hits its nose.
        Parked{.name = "tail at the wall", .at = {0.5F, 2.25F}, .heading = radians(87.0F)},
        // Its side is 2 mm from the wall. The fast car hits it near one end.
        Parked{.name = "along the wall", .at = {0.5F, 0.902F}, .aim = 1.8F}};
    // The thin wall is as thick as a garden wall. The push must not put the
    // car on its far side.
    const Walls thinWall{{.center = {10.0F, -0.15F}, .halfSize = {10.0F, 0.15F}}};
    constexpr std::size_t kParkedCar = 0;
    constexpr std::size_t kFastCar = 1;
    for (const Walls& walls : {kCorner, thinWall}) {
        for (const Parked& parked : parkedCars) {
            CAPTURE(parked.name);
            REQUIRE_FALSE(insideWall(walls, parked.at, parked.heading, 0.0F));
            for (const float way : {-120.0F, -110.0F, -100.0F, -90.0F, -80.0F, -70.0F}) {
                CAPTURE(way);
                const Vec2 velocity{kCarTopSpeed * std::cos(radians(way)),
                                    kCarTopSpeed * std::sin(radians(way))};
                const Vec2 from{parked.at.x + parked.aim - (0.25F * velocity.x),
                                parked.at.y - (0.25F * velocity.y)};
                PhysicsWorld physics;
                addWalls(physics, walls);
                Cars cars;
                cars.add(physics,
                         std::vector{
                             ParkedCar{.center = parked.at, .heading = parked.heading, .look = 0},
                             ParkedCar{.center = from, .heading = radians(way), .look = 0}});
                cars.place(physics, kFastCar, from, radians(way), velocity);
                const std::array drivers{
                    Cars::Driver{.car = kFastCar, .input = {.throttle = 1.0F}}};
                int sunkTooDeep = 0;
                int tooFast = 0;
                int farSide = 0;
                for (int i = 0; i < kSimHz; ++i) {
                    cars.beforeStep(physics, kStep, drivers);
                    physics.step(kStep);
                    cars.afterStep(physics);
                    for (const std::size_t car : {kParkedCar, kFastCar}) {
                        const Vec2 at = cars.position(car);
                        sunkTooDeep +=
                            insideWall(walls, at, cars.heading(car), kSolidOverlapTolerance) ? 1
                                                                                             : 0;
                        tooFast += carFasterThanTopSpeed(cars.previousPosition(car), at) ? 1 : 0;
                        // A car may drive around the wall's end, at x = 0.
                        farSide += at.x > 0.0F && at.y < 0.0F ? 1 : 0;
                    }
                }
                CHECK(sunkTooDeep == 0);
                CHECK(tooFast == 0);
                CHECK(farSide == 0);
                CHECK(cars.position(kParkedCar).x != parked.at.x); // it was hit
            }
        }
    }
}

TEST_CASE("a car between a building's corner and the player sinks into neither") {
    // Two moves come after each physics step. The first puts the car back out
    // of the corner, and that can put it into the player on its other side.
    // The second then stops it at the player. This test fails if either one
    // is missing, and also if they run in the wrong order.
    constexpr std::size_t kCar = 1; // a parked car of the test scene
    // The north-west corner of block 5 of the test scene. The block spans
    // x -36..-9 and y -32..-13.
    constexpr Vec2 kAt{-36.0F, -13.0F};
    const Walls block{{.center = {-22.5F, -22.5F}, .halfSize = {13.5F, 9.5F}}};
    constexpr Vec2 kFarAway{0.0F, 45.9F};
    constexpr int kSteps = 40;
    // Where the player stands beside the car, in meters: how far ahead of its
    // center (x), and the gap to its side (y).
    constexpr std::array<Vec2, 6> kSpots{
        {{1.8F, 0.0F}, {1.8F, 0.01F}, {1.8F, 0.02F}, {2.1F, 0.0F}, {2.1F, 0.01F}, {2.1F, 0.02F}}};
    // A little more than Box2D and the two moves leave: 2.3 cm at most. In
    // the wrong order, the car gets up to 3.7 cm into the player.
    constexpr float kPersonLimit = kPersonRestDepth + 0.008F;

    int runs = 0;
    int nearBoth = 0;
    int inWall = 0;
    int inPlayer = 0;
    int broken = 0;
    for (int way = -95; way <= -55; way += 5) {
        for (const float aim : {-1.0F, -0.7F, -0.4F, -0.1F, 0.2F}) {
            // Thrown at the corner at top speed, with the tail out by 30 degrees.
            const float angle = radians(static_cast<float>(way));
            const Vec2 velocity{kCarTopSpeed * std::cos(angle), kCarTopSpeed * std::sin(angle)};
            const Vec2 from{kAt.x + aim - (0.15F * velocity.x),
                            kAt.y + 2.5F - (0.15F * velocity.y)};
            const float heading = angle - radians(30.0F);
            const auto startCar = [&](World& world) {
                world.placeCar(kCar, from, heading, velocity);
            };
            // First a run with the player far away. Where is the car when it
            // is at the corner?
            std::vector<TurnedBox> atCorner;
            {
                World world;
                world.placePlayer(kFarAway);
                startCar(world);
                for (int i = 0; i < kSteps && atCorner.size() < 4; ++i) {
                    world.update({});
                    const Vec2 at = world.carPosition(kCar);
                    const float turned = world.carHeading(kCar);
                    if (insideWall(block, at, turned, -0.01F)) {
                        atCorner.push_back({at, kCarHalfSize, turned});
                    }
                }
            }
            // Then the same throws, with the player beside the car's front at
            // each of those places, on the side away from the corner.
            for (std::size_t n = 0; n < atCorner.size() * kSpots.size(); ++n) {
                const TurnedBox& car = atCorner[n / kSpots.size()];
                const Vec2 spot = kSpots.at(n % kSpots.size());
                const Vec2 forward{std::cos(car.heading), std::sin(car.heading)};
                const Vec2 right{forward.y, -forward.x};
                const float out = kCarHalfSize.y + kPlayerRadius + spot.y;
                const Vec2 beside{car.center.x + (forward.x * spot.x) + (right.x * out),
                                  car.center.y + (forward.y * spot.x) + (right.y * out)};
                World world;
                world.placePlayer(beside);
                startCar(world);
                if (!world.checkInvariants().empty()) {
                    continue; // the player would start in the block or in the car
                }
                ++runs;
                bool touchedWall = false;
                bool touchedPlayer = false;
                for (int i = 0; i < kSteps; ++i) {
                    world.update({});
                    const TurnedBox box{world.carPosition(kCar), kCarHalfSize,
                                        world.carHeading(kCar)};
                    const float depth =
                        kPlayerRadius - signedDistanceToBox(world.playerPosition(), box);
                    touchedPlayer = touchedPlayer || depth > 0.0F;
                    touchedWall = touchedWall || insideWall(block, box.center, box.heading, 0.0F);
                    inPlayer += depth > kPersonLimit ? 1 : 0;
                    inWall +=
                        insideWall(block, box.center, box.heading, kCarMaxSink + 0.005F) ? 1 : 0;
                    broken += world.checkInvariants().empty() ? 0 : 1;
                }
                nearBoth += touchedWall && touchedPlayer ? 1 : 0;
            }
        }
    }
    MESSAGE(runs << " runs, and in " << nearBoth << " the car touched the wall and the player");
    CHECK(nearBoth > 20);
    CHECK(inWall == 0);
    CHECK(inPlayer == 0);
    CHECK(broken == 0);
}
