#include "core/input.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <limits>

using haganav::core::clampDrive;
using haganav::core::clampMove;
using haganav::core::DriveInput;
using haganav::core::InputBuffer;
using haganav::core::InputState;
using haganav::core::Vec2;

namespace {

float length(Vec2 v) {
    return std::sqrt((v.x * v.x) + (v.y * v.y));
}

} // namespace

TEST_CASE("a new input does nothing") {
    const InputState input;
    CHECK(input.move.x == 0.0F);
    CHECK(input.move.y == 0.0F);
    CHECK_FALSE(input.run);
    CHECK(input.zoom == 0.0F);
    CHECK_FALSE(input.toggleFreeCamera);
    CHECK(input.drive.throttle == 0.0F);
    CHECK(input.drive.brake == 0.0F);
    CHECK(input.drive.steer == 0.0F);
    CHECK_FALSE(input.enterExit);
    CHECK_FALSE(input.fire);
    CHECK_FALSE(input.aimPoint);
    CHECK_FALSE(input.buy);
    CHECK_FALSE(input.buyArmor);
}

TEST_CASE("the input buffer gives a held control to every step") {
    InputBuffer buffer;
    InputState frame;
    frame.move = {1.0F, 0.0F};
    frame.run = true;
    frame.drive.throttle = 1.0F;
    frame.fire = true;
    frame.aimPoint = Vec2{3.0F, 4.0F};
    buffer.addFrame(frame);
    for (int step = 0; step < 3; ++step) {
        const InputState input = buffer.takeStep();
        CHECK(input.move.x == 1.0F);
        CHECK(input.run);
        CHECK(input.drive.throttle == 1.0F);
        CHECK(input.fire);
        REQUIRE(input.aimPoint);
        CHECK(input.aimPoint->x == 3.0F);
        CHECK(input.aimPoint->y == 4.0F);
    }

    // All let go: the next step already sees nothing.
    buffer.addFrame(InputState{});
    const InputState after = buffer.takeStep();
    CHECK(after.move.x == 0.0F);
    CHECK_FALSE(after.run);
    CHECK(after.drive.throttle == 0.0F);
    CHECK_FALSE(after.fire);
    CHECK_FALSE(after.aimPoint);
}

TEST_CASE("a press between two steps waits, and then acts in one step only") {
    InputBuffer buffer;
    InputState press;
    press.buy = true;
    press.buyArmor = true;
    press.enterExit = true;
    press.toggleFreeCamera = true;
    press.zoom = 1.0F;
    buffer.addFrame(press);
    // Two more frames with no step. The wheel turns once more.
    InputState wheel;
    wheel.zoom = 2.0F;
    buffer.addFrame(wheel);
    buffer.addFrame(InputState{});

    const InputState first = buffer.takeStep();
    CHECK(first.buy);
    CHECK(first.buyArmor);
    CHECK(first.enterExit);
    CHECK(first.toggleFreeCamera);
    CHECK(first.zoom == 3.0F);

    const InputState second = buffer.takeStep();
    CHECK_FALSE(second.buy);
    CHECK_FALSE(second.buyArmor);
    CHECK_FALSE(second.enterExit);
    CHECK_FALSE(second.toggleFreeCamera);
    CHECK(second.zoom == 0.0F);
}

TEST_CASE("two quick presses: F3 cancels out, B, V and E ask once") {
    InputBuffer buffer;
    InputState press;
    press.buy = true;
    press.buyArmor = true;
    press.enterExit = true;
    press.toggleFreeCamera = true;
    buffer.addFrame(press);
    buffer.addFrame(press);
    const InputState first = buffer.takeStep();
    CHECK(first.buy);
    CHECK(first.buyArmor);
    CHECK(first.enterExit);
    CHECK_FALSE(first.toggleFreeCamera);
    const InputState second = buffer.takeStep();
    CHECK_FALSE(second.buy);
    CHECK_FALSE(second.buyArmor);
}

TEST_CASE("a quick click between two steps fires once, where it was aimed") {
    InputBuffer buffer;
    InputState click;
    click.fire = true;
    click.aimPoint = Vec2{7.0F, -2.0F};
    buffer.addFrame(click);
    buffer.addFrame(InputState{}); // the button is up again, and still no step ran

    const InputState first = buffer.takeStep();
    CHECK(first.fire);
    REQUIRE(first.aimPoint);
    CHECK(first.aimPoint->x == 7.0F);
    CHECK(first.aimPoint->y == -2.0F);

    const InputState second = buffer.takeStep();
    CHECK_FALSE(second.fire);
    CHECK_FALSE(second.aimPoint);
}

TEST_CASE("the newest aim point wins, and a waiting click wins over F") {
    InputBuffer buffer;
    InputState mouse;
    mouse.fire = true;
    mouse.aimPoint = Vec2{1.0F, 1.0F};
    buffer.addFrame(mouse);
    mouse.aimPoint = Vec2{2.0F, 5.0F}; // the cursor moved
    buffer.addFrame(mouse);
    InputState key; // F fires with no aim point
    key.fire = true;
    buffer.addFrame(key);

    const InputState first = buffer.takeStep();
    CHECK(first.fire);
    REQUIRE(first.aimPoint);
    CHECK(first.aimPoint->x == 2.0F);
    CHECK(first.aimPoint->y == 5.0F);

    // The click is used up. F is still down, so the gun goes on firing the
    // way the player faces.
    const InputState second = buffer.takeStep();
    CHECK(second.fire);
    CHECK_FALSE(second.aimPoint);
}

TEST_CASE("clampMove keeps a straight full press as it is") {
    const Vec2 east = clampMove({1.0F, 0.0F});
    CHECK(east.x == doctest::Approx(1.0F));
    CHECK(east.y == doctest::Approx(0.0F));

    const Vec2 south = clampMove({0.0F, -1.0F});
    CHECK(south.x == doctest::Approx(0.0F));
    CHECK(south.y == doctest::Approx(-1.0F));
}

TEST_CASE("clampMove makes a diagonal press as long as a straight one") {
    const Vec2 northEast = clampMove({1.0F, 1.0F});
    CHECK(length(northEast) == doctest::Approx(1.0F));
    // The direction stays the same: both axes are still equal.
    CHECK(northEast.x == doctest::Approx(northEast.y));
    CHECK(northEast.x == doctest::Approx(1.0F / std::sqrt(2.0F)));

    const Vec2 southWest = clampMove({-1.0F, -1.0F});
    CHECK(length(southWest) == doctest::Approx(1.0F));
    CHECK(southWest.x < 0.0F);
    CHECK(southWest.y < 0.0F);
}

TEST_CASE("clampMove keeps short vectors as they are") {
    const Vec2 gentle = clampMove({0.3F, -0.4F});
    CHECK(gentle.x == doctest::Approx(0.3F));
    CHECK(gentle.y == doctest::Approx(-0.4F));

    const Vec2 still = clampMove({0.0F, 0.0F});
    CHECK(still.x == 0.0F);
    CHECK(still.y == 0.0F);
}

TEST_CASE("clampMove scales long vectors down to length 1") {
    const Vec2 big = clampMove({3.0F, 4.0F});
    CHECK(big.x == doctest::Approx(0.6F));
    CHECK(big.y == doctest::Approx(0.8F));

    // Huge values must not overflow to infinity on the way.
    constexpr float kMax = std::numeric_limits<float>::max();
    const Vec2 huge = clampMove({kMax, kMax});
    CHECK(length(huge) == doctest::Approx(1.0F));
    CHECK(huge.x == doctest::Approx(huge.y));
}

TEST_CASE("clampMove turns NaN and infinity into zero") {
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    constexpr float kInf = std::numeric_limits<float>::infinity();
    const std::array badInputs{Vec2{kNaN, 0.0F}, Vec2{0.5F, kNaN}, Vec2{kInf, 0.0F},
                               Vec2{0.0F, -kInf}, Vec2{kNaN, kInf}};
    for (const Vec2 bad : badInputs) {
        const Vec2 result = clampMove(bad);
        CHECK(result.x == 0.0F);
        CHECK(result.y == 0.0F);
    }
}

TEST_CASE("clampDrive keeps values in range as they are") {
    const DriveInput full = clampDrive({.throttle = 1.0F, .brake = 1.0F, .steer = -1.0F});
    CHECK(full.throttle == 1.0F);
    CHECK(full.brake == 1.0F);
    CHECK(full.steer == -1.0F);

    const DriveInput gentle = clampDrive({.throttle = 0.25F, .brake = 0.0F, .steer = 0.5F});
    CHECK(gentle.throttle == 0.25F);
    CHECK(gentle.brake == 0.0F);
    CHECK(gentle.steer == 0.5F);
}

TEST_CASE("clampDrive pulls values back into range") {
    const DriveInput high = clampDrive({.throttle = 3.0F, .brake = 1.5F, .steer = 2.0F});
    CHECK(high.throttle == 1.0F);
    CHECK(high.brake == 1.0F);
    CHECK(high.steer == 1.0F);

    // Pedals cannot go below 0. Steer can, but only to -1.
    const DriveInput low = clampDrive({.throttle = -1.0F, .brake = -0.5F, .steer = -4.0F});
    CHECK(low.throttle == 0.0F);
    CHECK(low.brake == 0.0F);
    CHECK(low.steer == -1.0F);

    // Each field is clamped on its own: one bad field leaves the others alone.
    const DriveInput mixed = clampDrive({.throttle = 0.5F, .brake = 9.0F, .steer = -0.3F});
    CHECK(mixed.throttle == 0.5F);
    CHECK(mixed.brake == 1.0F);
    CHECK(mixed.steer == -0.3F);
}

TEST_CASE("clampDrive keeps the handbrake in 0 to 1") {
    CHECK(clampDrive({.handbrake = 1.0F}).handbrake == 1.0F);
    CHECK(clampDrive({.handbrake = 0.4F}).handbrake == 0.4F);
    CHECK(clampDrive({.handbrake = 2.5F}).handbrake == 1.0F);
    CHECK(clampDrive({.handbrake = -1.0F}).handbrake == 0.0F);
    // A new DriveInput has the handbrake off.
    CHECK(DriveInput{}.handbrake == 0.0F);
}

TEST_CASE("clampDrive turns NaN and infinity into zero") {
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    constexpr float kInf = std::numeric_limits<float>::infinity();
    const std::array badValues{kNaN, kInf, -kInf};
    for (const float bad : badValues) {
        const DriveInput result =
            clampDrive({.throttle = bad, .brake = bad, .steer = bad, .handbrake = bad});
        CHECK(result.throttle == 0.0F);
        CHECK(result.brake == 0.0F);
        CHECK(result.steer == 0.0F);
        CHECK(result.handbrake == 0.0F); // a NaN handbrake counts as let go
    }

    // A bad field becomes 0, and the good fields keep their values.
    const DriveInput mixed = clampDrive({.throttle = kNaN, .brake = 0.75F, .steer = kInf});
    CHECK(mixed.throttle == 0.0F);
    CHECK(mixed.brake == 0.75F);
    CHECK(mixed.steer == 0.0F);
}
