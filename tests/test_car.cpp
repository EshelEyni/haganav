#include "core/car.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// 100 km/h in meters per second.
constexpr float kHundredKmh = 100.0F / 3.6F;

constexpr DriveInput kGas{.throttle = 1.0F, .brake = 0.0F, .steer = 0.0F};
constexpr DriveInput kBrake{.throttle = 0.0F, .brake = 1.0F, .steer = 0.0F};
constexpr DriveInput kNoInput{};

// A car on open ground. The test moves it the way Box2D would: it sets the
// velocity and turn rate from stepCarMotion(), then moves and turns the car
// by them for one step.
struct TestCar {
    CarMotion motion;
    Vec2 position;

    void step(DriveInput input, bool hasDriver = true) {
        motion = stepCarMotion(motion, input, hasDriver, kStep);
        position.x += motion.velocity.x * kStep;
        position.y += motion.velocity.y * kStep;
        motion.heading += motion.turnRate * kStep;
    }

    [[nodiscard]] float forward() const { return forwardSpeed(motion.velocity, motion.heading); }
    [[nodiscard]] float sideways() const { return sidewaysSpeed(motion.velocity, motion.heading); }
};

// A car facing east, moving forward at `speed`.
TestCar carAt(float speed) {
    TestCar car;
    car.motion.velocity = {speed, 0.0F};
    return car;
}

int stepsFor(float seconds) {
    return static_cast<int>(std::lround(seconds / kStep));
}

bool allFinite(const CarMotion& m) {
    return isFinite(m.velocity) && std::isfinite(m.heading) && std::isfinite(m.turnRate);
}

} // namespace

// --- forwardSpeed, sidewaysSpeed, maxSteerAngle ------------------------------

TEST_CASE("forwardSpeed and sidewaysSpeed split the velocity by the heading") {
    // Facing north (pi/2). Driving north is all forward.
    CHECK(forwardSpeed({0.0F, 3.0F}, kPi / 2.0F) == doctest::Approx(3.0F));
    CHECK(sidewaysSpeed({0.0F, 3.0F}, kPi / 2.0F) == doctest::Approx(0.0F).epsilon(1e-6));
    // Facing north, moving west is a slide to the car's left: positive.
    CHECK(forwardSpeed({-2.0F, 0.0F}, kPi / 2.0F) == doctest::Approx(0.0F).epsilon(1e-6));
    CHECK(sidewaysSpeed({-2.0F, 0.0F}, kPi / 2.0F) == doctest::Approx(2.0F));
    // Facing east, moving west is backward.
    CHECK(forwardSpeed({-4.0F, 0.0F}, 0.0F) == doctest::Approx(-4.0F));
}

TEST_CASE("maxSteerAngle is full at rest and shrinks with speed either way") {
    CHECK(maxSteerAngle(0.0F) == doctest::Approx(kCarMaxSteerAngle));
    CHECK(maxSteerAngle(kCarSteerFadeSpeed) == doctest::Approx(kCarMaxSteerAngle / 2.0F));
    CHECK(maxSteerAngle(kCarTopSpeed) < maxSteerAngle(10.0F));
    CHECK(maxSteerAngle(-kCarReverseSpeed) == doctest::Approx(maxSteerAngle(kCarReverseSpeed)));
}

// --- Engine -------------------------------------------------------------------

TEST_CASE("full throttle from rest gets near top speed and never passes it") {
    TestCar car;
    float fastest = 0.0F;
    int stepsTo100 = -1;
    for (int i = 0; i < stepsFor(20.0F); ++i) {
        car.step(kGas);
        fastest = std::max(fastest, car.forward());
        if (stepsTo100 < 0 && car.forward() >= kHundredKmh) {
            stepsTo100 = i + 1;
        }
    }
    CHECK(fastest <= kCarTopSpeed);
    CHECK(car.forward() > 0.98F * kCarTopSpeed);
    // The engine push and the 0 to 100 km/h target agree, within 10%.
    REQUIRE(stepsTo100 > 0);
    CHECK(static_cast<float>(stepsTo100) * kStep ==
          doctest::Approx(kCarZeroTo100Seconds).epsilon(0.1));
}

TEST_CASE("the engine pulls a car that a crash threw past top speed back down") {
    TestCar car = carAt(kCarTopSpeed + 5.0F);
    car.step(kGas);
    CHECK(car.forward() < kCarTopSpeed + 5.0F);
    CHECK(car.forward() >= kCarTopSpeed);
}

TEST_CASE("with no pedal the car coasts and slowly stops") {
    TestCar car = carAt(10.0F);
    car.step(kNoInput);
    CHECK(car.forward() == doctest::Approx(10.0F - (kCarCoastDeceleration * kStep)));
    for (int i = 0; i < stepsFor(10.0F); ++i) {
        car.step(kNoInput);
    }
    CHECK(car.forward() == 0.0F);
}

// --- Brake and reverse --------------------------------------------------------

TEST_CASE("braking from top speed stops in about the brake distance") {
    TestCar car = carAt(kCarTopSpeed);
    int steps = 0;
    while (car.forward() > 0.0F && steps < stepsFor(10.0F)) {
        car.step(kBrake);
        ++steps;
    }
    // v^2 / (2a): the distance a steady deceleration needs to stop.
    const float expected = kCarTopSpeed * kCarTopSpeed / (2.0F * kCarBrakeDeceleration);
    CHECK(car.position.x == doctest::Approx(expected).epsilon(0.05));
}

TEST_CASE("holding brake from rest drives backward, never faster than reverse speed") {
    TestCar car;
    float fastestBack = 0.0F;
    for (int i = 0; i < stepsFor(10.0F); ++i) {
        car.step(kBrake);
        fastestBack = std::min(fastestBack, car.forward());
    }
    CHECK(fastestBack >= -kCarReverseSpeed);
    CHECK(car.forward() < -0.95F * kCarReverseSpeed);
    CHECK(car.position.x < 0.0F);
}

TEST_CASE("throttle while rolling backward brakes first, then drives forward") {
    TestCar car = carAt(-5.0F);
    car.step(kGas);
    CHECK(car.forward() == doctest::Approx(-5.0F + (kCarBrakeDeceleration * kStep)));
    for (int i = 0; i < stepsFor(2.0F); ++i) {
        car.step(kGas);
    }
    CHECK(car.forward() > 1.0F);
}

TEST_CASE("both pedals at once: the brake wins and the car stays stopped") {
    const DriveInput both{.throttle = 1.0F, .brake = 1.0F, .steer = 0.0F};

    TestCar rolling = carAt(10.0F);
    rolling.step(both);
    CHECK(rolling.forward() == doctest::Approx(10.0F - (kCarBrakeDeceleration * kStep)));

    TestCar parked;
    for (int i = 0; i < stepsFor(2.0F); ++i) {
        parked.step(both);
    }
    CHECK(parked.forward() == 0.0F);
    CHECK(parked.position.x == 0.0F);

    TestCar backing = carAt(-5.0F);
    for (int i = 0; i < stepsFor(2.0F); ++i) {
        backing.step(both);
    }
    CHECK(backing.forward() == 0.0F);
}

// --- Steering -----------------------------------------------------------------

TEST_CASE("steering right turns clockwise forward and counter-clockwise in reverse") {
    const DriveInput right{.throttle = 0.0F, .brake = 0.0F, .steer = 1.0F};

    TestCar forward = carAt(5.0F);
    forward.step(right);
    CHECK(forward.motion.turnRate < 0.0F);
    CHECK(forward.motion.heading < 0.0F);

    TestCar reverse = carAt(-5.0F);
    reverse.step(right);
    CHECK(reverse.motion.turnRate > 0.0F);
    CHECK(reverse.motion.heading > 0.0F);

    // A stopped car does not turn on the spot.
    TestCar stopped;
    stopped.step(right);
    CHECK(stopped.motion.turnRate == 0.0F);
}

TEST_CASE("a slow full-lock turn barely slides") {
    const DriveInput right{.throttle = 0.0F, .brake = 0.0F, .steer = 1.0F};
    TestCar car = carAt(5.0F);
    float biggestSlide = 0.0F;
    for (int i = 0; i < stepsFor(2.0F); ++i) {
        car.step(right);
        biggestSlide = std::max(biggestSlide, std::abs(car.sideways()));
    }
    CHECK(biggestSlide < 0.1F);
    CHECK(car.motion.heading < -1.0F); // it really turned
}

TEST_CASE("a fast full-lock turn slides, the slide stays bounded and fades when straight") {
    const DriveInput gasRight{.throttle = 1.0F, .brake = 0.0F, .steer = 1.0F};
    TestCar car = carAt(kCarTopSpeed);
    float biggestSlide = 0.0F;
    for (int i = 0; i < stepsFor(3.0F); ++i) {
        car.step(gasRight);
        biggestSlide = std::max(biggestSlide, std::abs(car.sideways()));
    }
    CHECK(biggestSlide > 1.0F);                 // it slides
    CHECK(biggestSlide < 0.2F * kCarTopSpeed);  // but under about 11 degrees
    CHECK(car.forward() > 0.8F * kCarTopSpeed); // no spin-out
    // And it still turned. The real heading is about -1.0 (58 degrees).
    // The bound leaves room, so a small change to the model does not fail it.
    CHECK(car.motion.heading < -0.75F);

    // Straighten the wheel. Grip and slide recovery end the slide quickly.
    for (int i = 0; i < stepsFor(0.5F); ++i) {
        car.step(kGas);
    }
    CHECK(std::abs(car.sideways()) < 0.05F);
}

TEST_CASE("a spin from a side hit fades at the yaw grip rate") {
    // A car drives straight east with the wheel straight. A hit on its side
    // has just set it spinning. Box2D gives the spin to the body, and the
    // game reads it back as the turn rate.
    TestCar car = carAt(10.0F);
    car.motion.turnRate = 3.0F;
    car.step(kNoInput);
    // The tires take away only kCarYawGrip per second, so most of the spin
    // is still there one step later. It is not thrown away.
    CHECK(car.motion.turnRate == doctest::Approx(3.0F - (kCarYawGrip * kStep)));
    CHECK(car.motion.turnRate > 2.5F);

    // A moment later the tires have stopped the spin.
    for (int i = 0; i < stepsFor(2.0F); ++i) {
        car.step(kNoInput);
    }
    CHECK(std::abs(car.motion.turnRate) < 0.1F);
}

TEST_CASE("grip removes a sideways slide at the grip rate") {
    TestCar car;
    car.motion.velocity = {0.0F, 5.0F}; // facing east, sliding north (left)
    car.step(kNoInput);
    CHECK(car.sideways() == doctest::Approx(5.0F - (kCarGrip * kStep)));
}

// --- No driver ----------------------------------------------------------------

TEST_CASE("a car with no driver resists pushes with the parking brake") {
    // A slow drift stops within one step.
    TestCar drift;
    drift.motion.velocity = {0.5F * kCarParkingBrake * kStep, 0.0F};
    drift.step(kNoInput, false);
    CHECK(drift.motion.velocity.x == 0.0F);
    CHECK(drift.motion.velocity.y == 0.0F);

    // A fast push slows by the parking brake rate, in any direction.
    TestCar pushed;
    pushed.motion.velocity = {3.0F, 4.0F}; // 5 m/s
    pushed.step(kNoInput, false);
    const float speed = std::hypot(pushed.motion.velocity.x, pushed.motion.velocity.y);
    CHECK(speed == doctest::Approx(5.0F - (kCarParkingBrake * kStep)));

    // A spin slows too.
    TestCar spinning;
    spinning.motion.turnRate = 2.0F;
    spinning.step(kNoInput, false);
    CHECK(spinning.motion.turnRate == doctest::Approx(2.0F - (kCarParkedSpinBrake * kStep)));

    // The pedals and the wheel do nothing.
    TestCar parked;
    parked.step({.throttle = 1.0F, .brake = 0.0F, .steer = 1.0F}, false);
    CHECK(parked.motion.velocity.x == 0.0F);
    CHECK(parked.motion.turnRate == 0.0F);
}

// --- Bad numbers and determinism ----------------------------------------------

TEST_CASE("NaN or infinite input gives a finite result") {
    const CarMotion moving{.velocity = {10.0F, 2.0F}, .heading = 0.3F, .turnRate = 0.1F};
    CHECK(allFinite(
        stepCarMotion(moving, {.throttle = kNaN, .brake = kNaN, .steer = kNaN}, true, kStep)));
    CHECK(allFinite(
        stepCarMotion(moving, {.throttle = kInf, .brake = -kInf, .steer = kInf}, true, kStep)));
    CHECK(allFinite(stepCarMotion(moving, kGas, true, kNaN)));
    CHECK(allFinite(stepCarMotion(moving, kGas, true, kInf)));
    CHECK(allFinite(stepCarMotion(moving, kGas, true, -1.0F)));
}

TEST_CASE("a motion with NaN gives a stopped car") {
    const CarMotion badVelocity{.velocity = {kNaN, 1.0F}, .heading = 0.3F, .turnRate = 0.0F};
    const CarMotion badHeading{.velocity = {1.0F, 1.0F}, .heading = kNaN, .turnRate = 0.0F};
    const CarMotion badTurn{.velocity = {1.0F, 1.0F}, .heading = 0.3F, .turnRate = kInf};
    for (const CarMotion& bad : {badVelocity, badHeading, badTurn}) {
        for (const bool driver : {true, false}) {
            const CarMotion next = stepCarMotion(bad, kGas, driver, kStep);
            CHECK(allFinite(next));
            CHECK(next.velocity.x == 0.0F);
            CHECK(next.velocity.y == 0.0F);
            CHECK(next.turnRate == 0.0F);
        }
    }
    // A huge velocity that overflows on the way also stops the car.
    const float huge = std::numeric_limits<float>::max();
    const CarMotion tooFast{.velocity = {huge, huge}, .heading = 0.7F, .turnRate = 0.0F};
    CHECK(allFinite(stepCarMotion(tooFast, kGas, true, kStep)));
}

TEST_CASE("two runs of the same inputs give exactly the same results") {
    auto drive = [] {
        TestCar car;
        for (int i = 0; i < 600; ++i) {
            // A fixed mix of gas, brake, both, and steering.
            const DriveInput input{.throttle = (i % 200) < 120 ? 1.0F : 0.0F,
                                   .brake = (i % 200) >= 100 ? 1.0F : 0.0F,
                                   .steer = (i % 90) < 45 ? 1.0F : -0.5F};
            car.step(input, i < 550);
        }
        return car;
    };
    const TestCar first = drive();
    const TestCar second = drive();
    CHECK(first.motion.velocity.x == second.motion.velocity.x);
    CHECK(first.motion.velocity.y == second.motion.velocity.y);
    CHECK(first.motion.heading == second.motion.heading);
    CHECK(first.motion.turnRate == second.motion.turnRate);
    CHECK(first.position.x == second.position.x);
    CHECK(first.position.y == second.position.y);
}
