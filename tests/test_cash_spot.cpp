#include "core/art/pickup_mesh.hpp"
#include "core/collision_map.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/cash_spot.hpp"
#include "core/combat/fallen.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

bool noCar(Vec2 /*spot*/) {
    return false;
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

void addBox(CollisionMap& solids, Vec2 min, Vec2 max) {
    const std::vector<Vec2> ring{min, {max.x, min.y}, max, {min.x, max.y}};
    solids.addPolygon(ring);
}

CollisionMap openGround() {
    return {{-100.0F, -100.0F}, {100.0F, 100.0F}};
}

// How far the drawn notes are from the drawn body, once the person lies flat.
// Below 0, the two may cover each other.
float gapToBody(const FallenPerson& person, const CollisionMap& solids, Vec2 cash) {
    const PedestrianPose lying =
        keepFallClear({.position = person.position, .facing = person.facing, .down = 1.0F}, solids);
    // The box around the figure, along the way it lies. A mesh is in raylib's
    // axes, so north is -z.
    const Vec2 along{std::cos(lying.facing), std::sin(lying.facing)};
    GrowingBox figure;
    for (const Vec3 p : buildPedestrianFigure(lying).positions) {
        const Vec2 way{p.x - person.position.x, -p.z - person.position.y};
        figure.add(
            Vec2{(way.x * along.x) + (way.y * along.y), (way.y * along.x) - (way.x * along.y)});
    }
    // The notes, as the circle around them.
    const std::array<CashDrop, 1> drops{{{.position = cash, .amount = kMinDrop}}};
    float notes = 0.0F;
    for (const Vec3 p :
         buildPickupMesh({}, drops, {{-100.0F, -100.0F}, {100.0F, 100.0F}}).positions) {
        notes = std::max(notes, distanceBetween(cash, {p.x, -p.z}));
    }
    REQUIRE(notes > 0.3F); // they are drawn
    const Vec2 way{cash.x - person.position.x, cash.y - person.position.y};
    const Vec2 local{(way.x * along.x) + (way.y * along.y), (way.y * along.x) - (way.x * along.y)};
    const TurnedBox body{
        .center = {(figure.min.x + figure.max.x) / 2.0F, (figure.min.y + figure.max.y) / 2.0F},
        .halfSize = {(figure.max.x - figure.min.x) / 2.0F, (figure.max.y - figure.min.y) / 2.0F}};
    return distanceToBox(local, body) - notes;
}

} // namespace

TEST_CASE("in the open, the cash lies past the feet, clear of the drawn body") {
    const CollisionMap solids = openGround();
    for (int i = 0; i < 16; ++i) {
        const float facing = static_cast<float>(i) * kPi / 8.0F;
        CAPTURE(facing);
        const FallenPerson person{.position = {3.0F, -4.0F}, .facing = facing};
        const Vec2 cash = cashSpot(person, solids, noCar);
        // The body falls backward, so the cash is in front.
        CHECK(cash.x == doctest::Approx(3.0F + (kCashAside * std::cos(facing))));
        CHECK(cash.y == doctest::Approx(-4.0F + (kCashAside * std::sin(facing))));
        CHECK(gapToBody(person, solids, cash) > 0.1F);
    }
    CHECK(kCashAside < kCashReach);
}

TEST_CASE("next to a garden wall, the cash lies on the side of the feet") {
    // A thin wall along x = 0. The person stands east of it.
    CollisionMap solids = openGround();
    constexpr float kFace = 0.1F;
    addBox(solids, {-kFace, -20.0F}, {kFace, 20.0F});
    for (const float away : {0.0F, 0.1F, 0.3F, 0.6F, 1.0F, 2.0F}) {
        for (int i = 0; i < 32; ++i) {
            const float facing = static_cast<float>(i) * kPi / 16.0F;
            CAPTURE(away);
            CAPTURE(facing);
            // 0 away is a person who touches the wall.
            const FallenPerson person{.position = {kFace + kPedestrianRadius + away + 0.001F, 0.0F},
                                      .facing = facing};
            const Vec2 cash = cashSpot(person, solids, noCar);
            CHECK(cash.x > kFace + kPlayerRadius); // the player can stand there
            CHECK(distanceBetween(person.position, cash) == doctest::Approx(kCashAside));
            CHECK(gapToBody(person, solids, cash) > 0.0F);
        }
    }
}

TEST_CASE("cash never lies on the far side of a thin wall or a pole") {
    // The far side of the wall is free, and it is within kCashAside. Only the
    // line from the feet tells that the wall is in between.
    const FallenPerson person{.position = {0.0F, 0.0F}, .facing = 0.0F};
    SUBCASE("a wall that is almost a line") {
        CollisionMap solids = openGround();
        addBox(solids, {0.31F, -20.0F}, {0.33F, 20.0F});
        REQUIRE_FALSE(solids.overlaps({kCashAside, 0.0F}, kPlayerRadius));
        const Vec2 cash = cashSpot(person, solids, noCar);
        CHECK(cash.x < 0.31F);
        CHECK(solids.lengthInside(person.position, cash) == 0.0F);
    }
    SUBCASE("a pole") {
        CollisionMap solids = openGround();
        solids.addCircle({0.32F, 0.0F}, 0.02F);
        REQUIRE_FALSE(solids.overlaps({kCashAside, 0.0F}, kPlayerRadius));
        const Vec2 cash = cashSpot(person, solids, noCar);
        CHECK(distanceBetween(cash, {kCashAside, 0.0F}) > 0.1F);
        CHECK(solids.lengthInside(person.position, cash) == 0.0F);
    }
}

TEST_CASE("with no free spot around, the cash lies at the feet") {
    // A hole 0.8 m wide, in a solid block.
    CollisionMap solids = openGround();
    addBox(solids, {-10.0F, -10.0F}, {-0.4F, 10.0F});
    addBox(solids, {0.4F, -10.0F}, {10.0F, 10.0F});
    addBox(solids, {-0.4F, -10.0F}, {0.4F, -0.4F});
    addBox(solids, {-0.4F, 0.4F}, {0.4F, 10.0F});
    const FallenPerson person{.position = {0.0F, 0.0F}, .facing = 0.7F};
    const Vec2 cash = cashSpot(person, solids, noCar);
    CHECK(cash.x == 0.0F);
    CHECK(cash.y == 0.0F);
    CHECK_FALSE(solids.overlaps(cash, 0.0F));
}

TEST_CASE("cash does not land under a car if there is another free spot") {
    const CollisionMap solids = openGround();
    const FallenPerson person{.position = {0.0F, 0.0F}, .facing = 0.0F};
    // A car stands in front of the feet and to their left (north).
    const auto carInFront = [](Vec2 spot) { return spot.x > 0.1F || spot.y > 0.0F; };
    const Vec2 beside = cashSpot(person, solids, carInFront);
    CHECK(beside.x == doctest::Approx(0.0F));
    CHECK(beside.y == doctest::Approx(-kCashAside));
    // Cars everywhere: the first spot that is free of solids. Cars drive on.
    const Vec2 front = cashSpot(person, solids, [](Vec2) { return true; });
    CHECK(front.x == doctest::Approx(kCashAside));
    CHECK(front.y == doctest::Approx(0.0F));
}
