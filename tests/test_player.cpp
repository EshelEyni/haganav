#include "core/camera_rig.hpp"
#include "core/fixed_timestep.hpp"
#include "core/headless.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/player.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr int kStepsPerSecond = kSimHz;
constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// Box2D lets a body rest a few millimeters into a wall. Checks on a pushed
// body allow this much.
constexpr float kSkin = 0.02F;

// A runner that slides along a wall gets a tiny bump where two of the
// wall's shapes meet. Box2D pushes it off the wall for one step, then it
// is back. The bump grows with the speed: under 1 cm at the old 7 m/s run,
// up to about 2.5 cm at 14 m/s. That is a quarter of a pixel at the
// default zoom. Checks on a sliding body allow this much.
constexpr float kCornerBump = 0.03F;

float length(Vec2 v) {
    return std::hypot(v.x, v.y);
}

float distance(Vec2 a, Vec2 b) {
    return length({b.x - a.x, b.y - a.y});
}

InputState moving(Vec2 move, bool run = false) {
    InputState input;
    input.move = move;
    input.run = run;
    return input;
}

// Feeds the same input to the world for `seconds`.
void hold(World& world, const InputState& input, float seconds) {
    const int steps = static_cast<int>(std::lround(seconds * static_cast<float>(kStepsPerSecond)));
    for (int i = 0; i < steps; ++i) {
        world.update(input);
    }
}

// A city with no buildings: open ground in every direction from the start.
CityMap openCity() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-100.0F, -100.0F};
    map.city.boundsMax = {100.0F, 100.0F};
    return map;
}

} // namespace

// --- targetVelocity ---------------------------------------------------------

TEST_CASE("targetVelocity walks, runs, and stands still") {
    const Vec2 walk = targetVelocity({1.0F, 0.0F}, false);
    CHECK(walk.x == doctest::Approx(kWalkSpeed));
    CHECK(walk.y == doctest::Approx(0.0F));

    const Vec2 run = targetVelocity({0.0F, -1.0F}, true);
    CHECK(run.x == doctest::Approx(0.0F));
    CHECK(run.y == doctest::Approx(-kRunSpeed));

    const Vec2 still = targetVelocity({0.0F, 0.0F}, true);
    CHECK(length(still) == 0.0F);
}

TEST_CASE("targetVelocity is not faster on a diagonal") {
    CHECK(length(targetVelocity({1.0F, 1.0F}, false)) == doctest::Approx(kWalkSpeed));
    CHECK(length(targetVelocity({-1.0F, 1.0F}, true)) == doctest::Approx(kRunSpeed));
}

TEST_CASE("targetVelocity turns bad input into standing still") {
    CHECK(length(targetVelocity({kNaN, 1.0F}, false)) == 0.0F);
}

// --- approachVelocity -------------------------------------------------------

TEST_CASE("approachVelocity reaches full run speed in about kTimeToFullSpeed") {
    const Vec2 target{kRunSpeed, 0.0F};
    Vec2 v{};
    int steps = 0;
    while ((v.x != target.x || v.y != target.y) && steps < 100) {
        const Vec2 next = approachVelocity(v, target, kStep);
        CHECK(next.x > v.x);       // always speeding up
        CHECK(next.x <= target.x); // never past the target
        v = next;
        ++steps;
    }
    const float seconds = static_cast<float>(steps) * kStep;
    CHECK(seconds <= kTimeToFullSpeed + kStep);
    CHECK(seconds >= kTimeToFullSpeed - kStep);
}

TEST_CASE("approachVelocity slows down to a stop") {
    Vec2 v{0.0F, kWalkSpeed};
    for (int i = 0; i < kStepsPerSecond; ++i) {
        v = approachVelocity(v, {}, kStep);
    }
    CHECK(v.x == 0.0F);
    CHECK(v.y == 0.0F);
}

TEST_CASE("approachVelocity changes by at most kPlayerAcceleration * dt") {
    // A full turn around: from east to west at run speed.
    const Vec2 next = approachVelocity({kRunSpeed, 0.0F}, {-kRunSpeed, 0.0F}, kStep);
    CHECK(next.x == doctest::Approx(kRunSpeed - (kPlayerAcceleration * kStep)));
    CHECK(next.y == doctest::Approx(0.0F));

    // Close enough: it lands exactly on the target.
    const Vec2 close = approachVelocity({1.0F, 1.0F}, {1.01F, 1.0F}, kStep);
    CHECK(close.x == 1.01F);
    CHECK(close.y == 1.0F);

    // No time passes: no change.
    const Vec2 frozen = approachVelocity({1.0F, 2.0F}, {5.0F, 5.0F}, 0.0F);
    CHECK(frozen.x == 1.0F);
    CHECK(frozen.y == 2.0F);
}

TEST_CASE("approachVelocity drops a broken velocity") {
    const Vec2 v = approachVelocity({kNaN, 0.0F}, {kWalkSpeed, 0.0F}, kStep);
    CHECK(v.x == kWalkSpeed);
    CHECK(v.y == 0.0F);
}

// --- turnToward -------------------------------------------------------------

TEST_CASE("turnToward keeps the facing with no move input") {
    CHECK(turnToward(1.0F, {0.0F, 0.0F}, kStep) == 1.0F);
    CHECK(turnToward(1.0F, {kNaN, 0.0F}, kStep) == 1.0F);
}

TEST_CASE("turnToward turns at a capped rate, then faces the move direction") {
    // From east to north is a quarter turn: pi/2 radians.
    const float first = turnToward(0.0F, {0.0F, 1.0F}, kStep);
    CHECK(first == doctest::Approx(kTurnRate * kStep));

    float facing = 0.0F;
    for (int i = 0; i < kStepsPerSecond; ++i) {
        facing = turnToward(facing, {0.0F, 1.0F}, kStep);
    }
    CHECK(facing == doctest::Approx(kPi / 2.0F));
}

TEST_CASE("turnToward takes the short way round") {
    // Facing a little north of west, turning to a little south of west.
    // The short way crosses west (pi) and keeps going counter-clockwise.
    // The long way would sweep through east.
    const float start = kPi - 0.1F;
    const Vec2 slightlySouthOfWest{std::cos(-kPi + 0.1F), std::sin(-kPi + 0.1F)};
    const float next = turnToward(start, slightlySouthOfWest, kStep);
    // One step turns 0.2 rad at 12 rad/s, so it gets all the way there.
    CHECK(next == doctest::Approx(-kPi + 0.1F));

    // A bigger turn over the same seam: one capped step past pi wraps to
    // the negative side.
    const float wrapped = turnToward(kPi - 0.05F, {0.0F, -1.0F}, kStep);
    CHECK(wrapped < 0.0F);
    CHECK(wrapped == doctest::Approx(kPi - 0.05F + (kTurnRate * kStep) - (2.0F * kPi)));
}

TEST_CASE("turnToward always gives an angle between -pi and pi") {
    float facing = 0.0F;
    const std::vector<Vec2> directions{{-1, 0}, {0, -1}, {1, 1}, {-1, -1}, {1, -1}, {-1, 0.01F}};
    for (int lap = 0; lap < 3; ++lap) {
        for (const Vec2 d : directions) {
            for (int i = 0; i < 20; ++i) {
                facing = turnToward(facing, d, kStep);
                CHECK(facing >= -kPi);
                CHECK(facing <= kPi);
            }
        }
    }
}

TEST_CASE("turnToward recovers from a broken facing") {
    CHECK(turnToward(kNaN, {0.0F, 1.0F}, kStep) == doctest::Approx(kPi / 2.0F));
}

TEST_CASE("lerpFacing blends two facings") {
    CHECK(lerpFacing(0.0F, kPi / 2.0F, 0.0F) == doctest::Approx(0.0F));
    CHECK(lerpFacing(0.0F, kPi / 2.0F, 1.0F) == doctest::Approx(kPi / 2.0F));
    CHECK(lerpFacing(0.0F, kPi / 2.0F, 0.5F) == doctest::Approx(kPi / 4.0F));
}

TEST_CASE("lerpFacing takes the short way round over the -pi / pi seam") {
    // From a little north of west to a little south of west. Halfway is
    // west (pi or -pi, the same way). A plain lerp would give about 0: east.
    const float from = kPi - 0.1F;
    const float to = -kPi + 0.1F;
    CHECK(std::abs(lerpFacing(from, to, 0.5F)) == doctest::Approx(kPi));
    // A quarter of the way is still north of west. Three quarters of the
    // way is already south of west, on the negative side.
    const float quarter = lerpFacing(from, to, 0.25F);
    CHECK(quarter == doctest::Approx(kPi - 0.05F));
    CHECK(quarter <= kPi);
    CHECK(lerpFacing(from, to, 0.75F) == doctest::Approx(-kPi + 0.05F));
}

// --- the player in the world ------------------------------------------------

TEST_CASE("the test scene's start is clear of every box") {
    const World world;
    const Vec2 start = world.playerPosition();
    CHECK(start.x == kTestPlayerStart.x);
    CHECK(start.y == kTestPlayerStart.y);
    for (const Building& b : world.buildings()) {
        // The gap between the circle's center and the box, on each axis.
        // Zero on an axis where the center is within the box's span.
        const float gapX = std::max(0.0F, std::abs(start.x - b.center.x) - (b.size.x / 2.0F));
        const float gapY = std::max(0.0F, std::abs(start.y - b.center.y) - (b.size.y / 2.0F));
        CHECK(length({gapX, gapY}) > kPlayerRadius);
    }
    // The edge walls stand just outside the area.
    CHECK(std::abs(start.x) + kPlayerRadius < kTestAreaHalfSize);
    CHECK(std::abs(start.y) + kPlayerRadius < kTestAreaHalfSize);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("holding a move key for 1 s covers about one second of speed") {
    SUBCASE("walk") {
        World world;
        hold(world, moving({1.0F, 0.0F}), 1.0F);
        const Vec2 end = world.playerPosition();
        // A little less than kWalkSpeed: the first few steps speed up.
        CHECK(end.x > 0.9F * kWalkSpeed);
        CHECK(end.x < kWalkSpeed);
        CHECK(end.y == doctest::Approx(0.0F));
    }
    SUBCASE("run") {
        World world;
        hold(world, moving({1.0F, 0.0F}, true), 1.0F);
        const Vec2 end = world.playerPosition();
        CHECK(end.x > 0.9F * kRunSpeed);
        CHECK(end.x < kRunSpeed);
        CHECK(end.y == doctest::Approx(0.0F));
    }
}

TEST_CASE("walking diagonally is not faster than walking straight") {
    World straight;
    World diagonal;
    hold(straight, moving({0.0F, 1.0F}), 1.0F);
    hold(diagonal, moving({1.0F, 1.0F}), 1.0F);
    const float straightDistance = distance(kTestPlayerStart, straight.playerPosition());
    const float diagonalDistance = distance(kTestPlayerStart, diagonal.playerPosition());
    CHECK(diagonalDistance == doctest::Approx(straightDistance));
    CHECK(diagonalDistance <= straightDistance + 1.0e-4F);
}

TEST_CASE("releasing the keys brings the player to a stop") {
    World world;
    hold(world, moving({0.0F, -1.0F}, true), 1.0F);
    const Vec2 released = world.playerPosition();
    hold(world, InputState{}, 0.5F);
    // Slowing down takes kTimeToFullSpeed, so the player slides only a little.
    CHECK(distance(released, world.playerPosition()) < kRunSpeed * kTimeToFullSpeed);
    // And then it stands still.
    const Vec2 stopped = world.playerPosition();
    hold(world, InputState{}, 0.5F);
    CHECK(world.playerPosition().x == stopped.x);
    CHECK(world.playerPosition().y == stopped.y);
}

TEST_CASE("at full run the camera keeps the player near the middle of the screen") {
    World world(openCity());
    hold(world, moving({1.0F, 0.0F}, true), 2.0F);
    // The camera trails a steady runner by about kRunSpeed * kCameraFollowLag:
    // 14 m/s * 0.15 s = 2.1 m.
    const float trail = distance(world.cameraFocus(), world.playerPosition());
    CHECK(trail == doctest::Approx(kRunSpeed * kCameraFollowLag).epsilon(0.1));
    // The game starts at the closest zoom, which shows the least ground:
    // about 48 m from the top of the screen to the bottom. Even there, the
    // runner stays in the middle third of it.
    REQUIRE(world.cameraDistance() == kCameraStartDistance);
    REQUIRE(kCameraStartDistance == kCameraMinDistance);
    const Vec2 view = groundViewSize(kCameraStartDistance, kCameraFovyDegrees, 1280.0F / 800.0F);
    CHECK(trail < view.y / 6.0F);
}

TEST_CASE("the player turns to face the way it walks") {
    World world;
    CHECK(world.playerFacing() == 0.0F); // starts facing east
    hold(world, moving({0.0F, 1.0F}), 0.5F);
    CHECK(world.playerFacing() == doctest::Approx(kPi / 2.0F));
    CHECK(world.previousPlayerFacing() == doctest::Approx(kPi / 2.0F));

    // Standing still keeps the facing.
    hold(world, InputState{}, 0.5F);
    CHECK(world.playerFacing() == doctest::Approx(kPi / 2.0F));
}

TEST_CASE("walking into a building leaves the player outside, touching its wall") {
    World world;
    // Building 10 stands north-east of the start. Its south wall faces the
    // east-west street that the player starts on.
    REQUIRE(world.buildings().size() > 10);
    const Building& b = world.buildings()[10];
    const float southWall = b.center.y - (b.size.y / 2.0F);
    const float westWall = b.center.x - (b.size.x / 2.0F);
    const float eastWall = b.center.x + (b.size.x / 2.0F);

    // Run east along the street until the player is under the building,
    // then stop.
    hold(world, moving({1.0F, 0.0F}, true), 2.0F);
    hold(world, InputState{}, 0.2F);
    const float x = world.playerPosition().x;
    REQUIRE(x > westWall + 1.0F);
    REQUIRE(x < eastWall - 1.0F);
    REQUIRE(world.playerPosition().y + kPlayerRadius < southWall);

    // Run most of the way, then walk north into the wall for 3 s.
    hold(world, moving({0.0F, 1.0F}, true), 1.0F);
    hold(world, moving({0.0F, 1.0F}), 3.0F);
    const Vec2 end = world.playerPosition();
    CHECK(end.y + kPlayerRadius <= southWall + kSkin); // outside, at most a skin into the wall
    CHECK(end.y + kPlayerRadius >= southWall - kSkin); // and touching it
    CHECK(end.x == doctest::Approx(x));                // no sideways drift
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("a player who walks or runs into a wall sinks less than 2 cm") {
    // A building whose south wall runs along y = 1.
    CityMap map = openCity();
    MapBuilding house;
    house.height = 6.0F;
    house.footprint = {{-20.0F, 1.0F}, {20.0F, 1.0F}, {20.0F, 9.0F}, {-20.0F, 9.0F}};
    map.buildings.push_back(house);

    InputState input;
    SUBCASE("run north") {
        input = moving({0.0F, 1.0F}, true);
    }
    SUBCASE("walk north") {
        input = moving({0.0F, 1.0F});
    }
    SUBCASE("run north-east") {
        input = moving({1.0F, 1.0F}, true);
    }
    // 12 starts, spread across one run step, 2 m south of the wall. The step
    // that reaches the wall ends at a different depth for each start.
    // Without Box2D's sweep (kPlayerSafetyFactor), some sank about 10 cm.
    constexpr int kStarts = 12;
    float deepest = 0.0F;
    for (int k = 0; k < kStarts; ++k) {
        World world(map);
        const float offset = kRunSpeed * kStep * static_cast<float>(k) / kStarts;
        world.placePlayer({0.0F, 1.0F - kPlayerRadius - 2.0F - offset});
        for (int i = 0; i < kStepsPerSecond; ++i) {
            world.update(input);
            deepest = std::max(deepest, world.playerPosition().y + kPlayerRadius - 1.0F);
        }
        CHECK(world.checkInvariants().empty());
    }
    // No deeper than a body at rest against the wall may be.
    CHECK(deepest < kSkin);
    CHECK(deepest > 0.0F); // it really reached the wall
}

TEST_CASE("the player slides along a long wall made of many triangles") {
    // One long, low building. Its south wall runs along y = 1 from x = -20
    // to x = 60, with a corner every 8 m. Box2D shapes must be convex, so
    // the footprint is cut into triangles, and the wall is shared by many
    // of them. A circle that slides along such a wall can catch on the
    // corners where two triangles meet. This test makes sure it does not.
    CityMap map = openCity();
    MapBuilding wall;
    wall.height = 6.0F;
    for (float x = -20.0F; x <= 60.0F; x += 8.0F) {
        wall.footprint.push_back({x, 1.0F});
    }
    wall.footprint.push_back({60.0F, 9.0F});
    wall.footprint.push_back({-20.0F, 9.0F});
    map.buildings.push_back(wall);

    World world(map);
    REQUIRE(world.colliders().triangleShapes >= 8); // the wall really is many triangles
    REQUIRE(world.playerPosition().y + kPlayerRadius < 1.0F);

    // Run north-east: north presses into the wall, east slides along it.
    const InputState northEast = moving({1.0F, 1.0F}, true);
    const float alongSpeed = kRunSpeed / std::numbers::sqrt2_v<float>;
    hold(world, northEast, 1.0F); // reach the wall and settle on it
    REQUIRE(std::abs(world.playerPosition().y + kPlayerRadius - 1.0F) < kSkin);

    // Slide 35 m, past the corners at x = 12, 20, 28, 36 and 44. The wall
    // ends at x = 60, so the slide stops well before its end.
    const float startX = world.playerPosition().x;
    const auto slideSteps = static_cast<int>(35.0F / (alongSpeed * kStep));
    REQUIRE(startX + 35.0F < 55.0F);
    float slowestStep = std::numeric_limits<float>::max();
    float lowestY = world.playerPosition().y;
    float highestY = world.playerPosition().y;
    for (int i = 0; i < slideSteps; ++i) {
        world.update(northEast);
        const Vec2 now = world.playerPosition();
        slowestStep = std::min(slowestStep, now.x - world.previousPlayerPosition().x);
        lowestY = std::min(lowestY, now.y);
        highestY = std::max(highestY, now.y);
    }
    // A snag would show as a step much slower than the rest, or as a bump
    // that pushes the player away from the wall. In fact Box2D gives a tiny
    // bump at some corners: about 3% slower for one step and at most
    // kCornerBump out.
    const float freeStep = alongSpeed * kStep;
    CHECK(slowestStep > 0.9F * freeStep);
    CHECK(highestY + kPlayerRadius <= 1.0F + kSkin);     // never inside the wall
    CHECK(lowestY + kPlayerRadius > 1.0F - kCornerBump); // never pushed far off it
    // Over the whole slide, the corners cost less than 1% of the distance.
    const float slid = world.playerPosition().x - startX;
    CHECK(slid > 0.99F * freeStep * static_cast<float>(slideSteps));
    CHECK(world.playerPosition().x > 36.0F);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("two worlds fed the same input end in exactly the same place") {
    World a;
    World b;
    for (std::uint64_t frame = 0; frame < 600; ++frame) {
        // The headless script walks and runs a square. Add a diagonal so
        // clampMove() and the turn both get work. Both worlds get the same
        // input. The first 600 frames are all on foot, and that part of the
        // script does not read the world.
        InputState input = scriptedInput(frame, a);
        if (frame % 7 == 0) {
            input.move.x += 1.0F;
        }
        a.update(input);
        b.update(input);
    }
    // Exact equality on purpose: the same inputs must give the same bits.
    CHECK(a.playerPosition().x == b.playerPosition().x);
    CHECK(a.playerPosition().y == b.playerPosition().y);
    CHECK(a.playerFacing() == b.playerFacing());
    // The player really went somewhere.
    CHECK(distance(kTestPlayerStart, a.playerPosition()) > 1.0F);
}

TEST_CASE("the player starts at the city origin and walks on open ground") {
    World world(openCity());
    CHECK(world.playerPosition().x == 0.0F);
    CHECK(world.playerPosition().y == 0.0F);
    hold(world, moving({-1.0F, 0.0F}), 1.0F);
    CHECK(world.playerPosition().x < -0.9F * kWalkSpeed);
    CHECK(world.playerPosition().y == 0.0F);
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("fasterThanRun fires only for a step longer than a run") {
    constexpr float kStepSeconds = static_cast<float>(kSimStepSeconds);
    const Vec2 start{10.0F, -4.0F};
    // Standing still and one full step of running are fine.
    CHECK_FALSE(fasterThanRun(start, start));
    CHECK_FALSE(fasterThanRun(start, {start.x + (kRunSpeed * kStepSeconds), start.y}));
    // A diagonal run step is just as long, so it is fine too.
    const float side = kRunSpeed * kStepSeconds / std::numbers::sqrt2_v<float>;
    CHECK_FALSE(fasterThanRun(start, {start.x + side, start.y - side}));

    // On purpose: twice a run step, and a jump of 1 m in one step.
    CHECK(fasterThanRun(start, {start.x + (2.0F * kRunSpeed * kStepSeconds), start.y}));
    CHECK(fasterThanRun(start, {start.x, start.y + 1.0F}));
    // Just past the tolerance fires. Just inside it does not.
    const float limit = (kRunSpeed + kPlayerSpeedTolerance) * kStepSeconds;
    CHECK(fasterThanRun(start, {start.x + (limit * 1.01F), start.y}));
    CHECK_FALSE(fasterThanRun(start, {start.x + (limit * 0.99F), start.y}));
    // A broken position always counts as too fast.
    CHECK(fasterThanRun(start, {kNaN, 0.0F}));
}

TEST_CASE("fasterThanRun allows the extra speed of a push, and no more") {
    // With no push, the limit is a run.
    CHECK_FALSE(fasterThanRun(kRunSpeed));
    CHECK(fasterThanRun(kRunSpeed + (2.0F * kPlayerSpeedTolerance)));
    // A push that allows 10 m/s more lets the player go a run plus 10 m/s.
    constexpr float kPush = 10.0F;
    CHECK_FALSE(fasterThanRun(kRunSpeed + kPush, kPush));
    // Faster than that still breaks the rule, push or not.
    CHECK(fasterThanRun(kRunSpeed + kPush + (2.0F * kPlayerSpeedTolerance), kPush));
    // A negative or NaN push allows nothing. A NaN speed is always too fast.
    CHECK(fasterThanRun(kRunSpeed + 1.0F, -kPush));
    CHECK(fasterThanRun(kRunSpeed + 1.0F, kNaN));
    CHECK(fasterThanRun(kNaN, kPush));

    // The distance form gets the same allowance.
    const Vec2 start{3.0F, -4.0F};
    const Vec2 pushedStep{start.x + ((kRunSpeed + 5.0F) * kStep), start.y};
    CHECK(fasterThanRun(start, pushedStep));
    CHECK_FALSE(fasterThanRun(start, pushedStep, 5.0F));
    CHECK(fasterThanRun(start, pushedStep, 4.0F));
}

TEST_CASE("fastestPusher finds the bodies that can touch the player in one step") {
    const Vec2 player{10.0F, 20.0F};
    constexpr float kBodyRadius = 1.0F;
    // A body whose circle is `gap` meters east of the player's circle.
    const auto bodyAt = [player](float gap, float speed) {
        return MovingBody{
            {player.x + kPlayerRadius + kBodyRadius + gap, player.y}, kBodyRadius, speed};
    };

    CHECK(fastestPusher(player, kRunSpeed, {}) == 0.0F);
    // A body that touches the player counts.
    CHECK(fastestPusher(player, 0.0F, std::vector{bodyAt(0.0F, 9.0F)}) == 9.0F);
    // A body 5 m away cannot reach the player in one step.
    CHECK(fastestPusher(player, kRunSpeed, std::vector{bodyAt(5.0F, 9.0F)}) == 0.0F);
    // The reach grows with speed. A 0.5 m gap is too far for a slow body,
    // but a fast body crosses it in one step.
    CHECK(fastestPusher(player, 0.0F, std::vector{bodyAt(0.5F, 1.0F)}) == 0.0F);
    CHECK(fastestPusher(player, 0.0F, std::vector{bodyAt(0.5F, 30.0F)}) == 30.0F);
    // The fastest of the bodies in reach wins. A fast body out of reach
    // does not count.
    const std::vector bodies{bodyAt(0.0F, 4.0F), bodyAt(0.0F, 7.0F), bodyAt(50.0F, 40.0F)};
    CHECK(fastestPusher(player, kRunSpeed, bodies) == 7.0F);
    // A broken body never counts.
    MovingBody broken = bodyAt(0.0F, 9.0F);
    broken.position.x = kNaN;
    CHECK(fastestPusher(player, 0.0F, std::vector{broken}) == 0.0F);
    CHECK(fastestPusher(player, 0.0F,
                        std::vector{bodyAt(0.0F, std::numeric_limits<float>::infinity())}) == 0.0F);
}

TEST_CASE("rememberPush keeps a push for kPushMemorySteps steps, then forgets it") {
    // No push gives nothing to remember.
    PushMemory memory = rememberPush({}, 0.0F, kRunSpeed);
    CHECK(memory.speed == 0.0F);
    CHECK(memory.stepsLeft == 0);
    // A 9 m/s push on a walking player allows 9 m/s more than a run.
    memory = rememberPush(memory, 9.0F, kWalkSpeed);
    CHECK(memory.speed == 9.0F);
    CHECK(memory.stepsLeft == kPushMemorySteps);
    // A weaker push later does not lower it.
    memory = rememberPush(memory, 2.0F, kWalkSpeed);
    CHECK(memory.speed == 9.0F);
    // It lasts kPushMemorySteps steps with no push, and not one more.
    for (int i = 0; i < kPushMemorySteps - 1; ++i) {
        memory = rememberPush(memory, 0.0F, kRunSpeed);
    }
    CHECK(memory.speed == 9.0F);
    CHECK_FALSE(fasterThanRun(kRunSpeed + 9.0F, memory.speed));
    memory = rememberPush(memory, 0.0F, kRunSpeed);
    CHECK(memory.speed == 0.0F);
    CHECK(memory.stepsLeft == 0);
    // Once it is forgotten, the player's own speed past a run fires again.
    CHECK(fasterThanRun(kRunSpeed + 9.0F, memory.speed));
    // A NaN push counts as no push.
    CHECK(rememberPush({}, kNaN, kRunSpeed).speed == 0.0F);
}

TEST_CASE("a push adds to the speed the player already had above a run") {
    // The first hit lands on a running player.
    PushMemory memory = rememberPush({}, 10.0F, kRunSpeed);
    CHECK(memory.speed == 10.0F);
    // A second hit lands while the player is still 8 m/s faster than a run.
    memory = rememberPush(memory, 10.0F, kRunSpeed + 8.0F);
    CHECK(memory.speed == doctest::Approx(18.0F));
    // A steady push on a player that moves with the pusher does not grow.
    for (int i = 0; i < kStepsPerSecond; ++i) {
        memory = rememberPush(memory, 10.0F, kRunSpeed + 8.0F);
    }
    CHECK(memory.speed == doctest::Approx(18.0F));
    // A NaN own speed adds nothing to the push.
    CHECK(rememberPush({}, 5.0F, kNaN).speed == 5.0F);
}
