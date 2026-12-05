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
    return isFinite(m.velocity) && std::isfinite(m.heading) && std::isfinite(m.turnRate) &&
           std::isfinite(m.rearSlip);
}

float speedOf(const TestCar& car) {
    return std::hypot(car.motion.velocity.x, car.motion.velocity.y);
}

// What happens when a car at 20 m/s turns hard right until it faces south:
// a quarter turn from east. The pedals stay off.
struct QuarterTurn {
    int steps = -1;            // steps until it faces south, or -1 if it never does
    float biggestSlide = 0.0F; // the largest sideways speed on the way, in m/s
};

QuarterTurn quarterTurn(DriveInput input) {
    TestCar car = carAt(20.0F);
    QuarterTurn result;
    for (int i = 1; i <= stepsFor(5.0F); ++i) {
        car.step(input);
        result.biggestSlide = std::max(result.biggestSlide, std::abs(car.sideways()));
        if (car.motion.heading <= -kPi / 2.0F) {
            result.steps = i;
            break;
        }
    }
    return result;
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

// --- Handbrake ----------------------------------------------------------------

TEST_CASE("the handbrake turns a fast car a quarter turn far faster, and it slides") {
    const QuarterTurn normal = quarterTurn({.steer = 1.0F});
    const QuarterTurn drift = quarterTurn({.steer = 1.0F, .handbrake = 1.0F});
    MESSAGE("quarter turn at 20 m/s: ", normal.steps, " steps, slide ", normal.biggestSlide,
            " m/s; with the handbrake: ", drift.steps, " steps, slide ", drift.biggestSlide,
            " m/s");
    REQUIRE(normal.steps > 0);
    REQUIRE(drift.steps > 0);
    // About 166 steps (2.8 s) against 48 steps (0.8 s).
    CHECK(drift.steps * 2 < normal.steps);
    // A normal turn slides about 2.3 m/s. The handbrake turn slides about
    // 15 m/s: the car goes sideways more than it goes forward.
    CHECK(normal.biggestSlide < 3.0F);
    CHECK(drift.biggestSlide > 4.0F * normal.biggestSlide);
}

TEST_CASE("after the handbrake is let go, the grip comes back and the slide fades over time") {
    TestCar car = carAt(20.0F);
    for (int i = 0; i < stepsFor(0.4F); ++i) {
        car.step({.steer = 1.0F, .handbrake = 1.0F});
    }
    CHECK(car.motion.rearSlip == 1.0F);
    const float slideAtRelease = std::abs(car.sideways());
    REQUIRE(slideAtRelease > 5.0F);

    // Let go of everything. One step later the rear is still almost as
    // loose, and the slide is still there.
    car.step(kNoInput);
    CHECK(car.motion.rearSlip == doctest::Approx(1.0F - (kStep / kCarGripReturnSeconds)));
    CHECK(std::abs(car.sideways()) > 0.9F * slideAtRelease);

    // The rear grips fully again after kCarGripReturnSeconds.
    int steps = 1;
    while (car.motion.rearSlip > 0.0F && steps < 100) {
        car.step(kNoInput);
        ++steps;
    }
    // Float rounding may need one more step.
    CHECK(steps >= stepsFor(kCarGripReturnSeconds));
    CHECK(steps <= stepsFor(kCarGripReturnSeconds) + 1);

    // The slide fades over many steps, not in one.
    while (std::abs(car.sideways()) > 0.5F && steps < 600) {
        car.step(kNoInput);
        ++steps;
    }
    MESSAGE("a ", slideAtRelease, " m/s slide fades below 0.5 m/s in ", steps, " steps");
    CHECK(steps > stepsFor(0.5F));
    CHECK(steps < stepsFor(3.0F));
}

TEST_CASE("the handbrake with straight wheels slows the car less than the brake, never reversing") {
    TestCar handbrake = carAt(20.0F);
    TestCar brake = carAt(20.0F);
    TestCar coast = carAt(20.0F);
    for (int i = 0; i < stepsFor(1.0F); ++i) {
        handbrake.step({.handbrake = 1.0F});
        brake.step(kBrake);
        coast.step(kNoInput);
    }
    CHECK(handbrake.forward() < coast.forward());
    CHECK(handbrake.forward() > brake.forward());
    CHECK(handbrake.forward() ==
          doctest::Approx(20.0F - kCarHandbrakeDeceleration - kCarCoastDeceleration));
    CHECK(handbrake.motion.heading == 0.0F); // straight wheels: no turn
    CHECK(handbrake.sideways() == 0.0F);

    // Hold it, and the brake pedal too, for a long time. The car stops and
    // stays stopped. It never rolls backward.
    float slowest = handbrake.forward();
    for (int i = 0; i < stepsFor(10.0F); ++i) {
        handbrake.step({.brake = 1.0F, .handbrake = 1.0F});
        slowest = std::min(slowest, handbrake.forward());
    }
    CHECK(slowest == 0.0F);
    CHECK(speedOf(handbrake) == 0.0F);
}

TEST_CASE("a stopped car with the handbrake pulled stays put, even with the gas") {
    TestCar car;
    for (int i = 0; i < stepsFor(3.0F); ++i) {
        car.step({.throttle = 1.0F, .steer = 1.0F, .handbrake = 1.0F});
    }
    CHECK(car.position.x == 0.0F);
    CHECK(car.position.y == 0.0F);
    CHECK(car.motion.heading == 0.0F);

    // Let go of the handbrake, and the gas drives the car away.
    for (int i = 0; i < stepsFor(1.0F); ++i) {
        car.step(kGas);
    }
    CHECK(car.forward() > 5.0F);
}

TEST_CASE("the handbrake does not stop the engine") {
    // At 5 m/s the engine pushes harder than the handbrake drags. So the
    // car still speeds up, only more slowly than with the gas alone.
    TestCar car = carAt(5.0F);
    TestCar gasOnly = carAt(5.0F);
    for (int i = 0; i < stepsFor(1.0F); ++i) {
        car.step({.throttle = 1.0F, .handbrake = 1.0F});
        gasOnly.step(kGas);
    }
    CHECK(car.forward() > 7.0F);
    CHECK(car.forward() < gasOnly.forward());
}

TEST_CASE("a car with no driver ignores the handbrake") {
    TestCar pulled = carAt(5.0F);
    TestCar free = carAt(5.0F);
    for (int i = 0; i < 10; ++i) {
        pulled.step({.steer = 1.0F, .handbrake = 1.0F}, false);
        free.step(kNoInput, false);
    }
    CHECK(pulled.motion.velocity.x == free.motion.velocity.x);
    CHECK(pulled.motion.velocity.y == free.motion.velocity.y);
    CHECK(pulled.motion.turnRate == free.motion.turnRate);
    CHECK(pulled.motion.rearSlip == 0.0F);
}

TEST_CASE("drifting never pushes the car past top speed") {
    // Gas all the time, with the wheel and the handbrake switched on and
    // off at different rhythms, from several speeds.
    float fastest = 0.0F;
    for (const float start : {10.0F, 20.0F, kCarTopSpeed}) {
        for (const int steerSteps : {15, 40, 90}) {
            for (const int handbrakeSteps : {10, 25, 60}) {
                TestCar car = carAt(start);
                for (int i = 0; i < stepsFor(15.0F); ++i) {
                    const bool right = (i / steerSteps) % 2 == 0;
                    const bool pulled = (i / handbrakeSteps) % 3 == 0;
                    car.step({.throttle = 1.0F,
                              .steer = right ? 1.0F : -1.0F,
                              .handbrake = pulled ? 1.0F : 0.0F});
                    fastest = std::max(fastest, speedOf(car));
                }
            }
        }
    }
    // The cap scales the velocity to exactly top speed. Float rounding
    // can leave it a hair over, far less than a millimeter per second.
    CHECK(fastest <= kCarTopSpeed + 0.001F);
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
    const DriveInput badHandbrake{.throttle = 1.0F, .steer = 1.0F, .handbrake = kNaN};
    CHECK(allFinite(stepCarMotion(moving, badHandbrake, true, kStep)));
    // A NaN handbrake counts as let go.
    CHECK(stepCarMotion(moving, badHandbrake, true, kStep).rearSlip == 0.0F);
}

TEST_CASE("a rear slip that is NaN or out of range is made safe") {
    CarMotion moving{.velocity = {10.0F, 2.0F}, .heading = 0.3F, .turnRate = 0.1F};
    for (const float bad : {kNaN, kInf, -kInf, 5.0F, -2.0F}) {
        CAPTURE(bad);
        moving.rearSlip = bad;
        const CarMotion next = stepCarMotion(moving, kGas, true, kStep);
        CHECK(allFinite(next));
        CHECK(next.rearSlip >= 0.0F);
        CHECK(next.rearSlip <= 1.0F);
    }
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
                                   .steer = (i % 90) < 45 ? 1.0F : -0.5F,
                                   .handbrake = (i % 70) < 20 ? 1.0F : 0.0F};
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
    CHECK(first.motion.rearSlip == second.motion.rearSlip);
    CHECK(first.position.x == second.position.x);
    CHECK(first.position.y == second.position.y);
}
