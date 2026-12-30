#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/police/around_cars.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

CollisionMap openGround() {
    return {{-200.0F, -200.0F}, {200.0F, 200.0F}};
}

TurnedBox carAt(Vec2 center, float heading = 0.0F) {
    return {.center = center, .halfSize = kCarHalfSize, .heading = heading};
}

// `count` cars in a row from west to east, with `gap` meters between them. The
// middle of the first one is at (0, 0).
std::vector<TurnedBox> rowOfCars(int count, float gap) {
    std::vector<TurnedBox> cars;
    for (int i = 0; i < count; ++i) {
        cars.push_back(carAt({static_cast<float>(i) * ((2.0F * kCarHalfSize.x) + gap), 0.0F}));
    }
    return cars;
}

// How close the way comes to the car: it looks at a point every centimeter.
float closestToCar(const WayAround& way, Vec2 from, Vec2 goal, const TurnedBox& car) {
    std::vector<Vec2> spots = way.turns;
    spots.push_back(goal);
    float closest = distanceToBox(from, car);
    for (const Vec2 to : spots) {
        const int steps = static_cast<int>(distanceBetween(from, to) * 100.0F) + 1;
        for (int i = 0; i <= steps; ++i) {
            const Vec2 at = lerp(from, to, static_cast<float>(i) / static_cast<float>(steps));
            closest = std::min(closest, distanceToBox(at, car));
        }
        from = to;
    }
    return closest;
}

} // namespace

TEST_CASE("with no car in the way, the way is straight") {
    const CollisionMap solids = openGround();
    const std::vector<TurnedBox> cars{carAt({0.0F, 5.0F})};
    const Vec2 from{-10.0F, 0.0F};
    const Vec2 goal{10.0F, 0.0F};
    CHECK_FALSE(carInWay(cars, from, goal));
    const std::optional<WayAround> way = wayAroundCars(solids, cars, from, goal);
    REQUIRE(way.has_value());
    CHECK(way->turns.empty());
    CHECK(way->length == doctest::Approx(20.0F));
    CHECK_FALSE(nextTurnAroundCars(solids, cars, from, goal, std::nullopt).has_value());
}

TEST_CASE("the way around one car turns at its corners, and keeps clear of it") {
    const CollisionMap solids = openGround();
    // Turned cars too, so that nothing depends on a car that faces east.
    for (const float heading : {0.0F, 0.6F, std::numbers::pi_v<float> / 2.0F, 2.5F}) {
        const std::vector<TurnedBox> cars{carAt({3.0F, 1.0F}, heading)};
        const Vec2 along{std::cos(heading), std::sin(heading)};
        // A point `x` meters along the car and `y` meters to its left.
        const auto beside = [along](float x, float y) {
            return Vec2{3.0F + (along.x * x) - (along.y * y), 1.0F + (along.y * x) + (along.x * y)};
        };
        const Vec2 goal = beside(0.5F, 1.4F); // 0.5 m from the car's left side

        const Vec2 across = beside(0.5F, -8.0F);
        CHECK(carInWay(cars, across, goal));
        const std::optional<WayAround> way = wayAroundCars(solids, cars, across, goal);
        REQUIRE(way.has_value());
        CHECK(way->turns.size() == 2U);
        // Around the closer end: the front.
        CHECK(distanceBetween(way->turns.front(), beside(kCarHalfSize.x + kCarTurnDistance,
                                                         -kCarHalfSize.y - kCarTurnDistance)) <
              0.001F);
        CHECK(closestToCar(*way, across, goal, cars.front()) >= kPedestrianRadius);

        const Vec2 slanted = beside(-7.0F, -5.0F);
        const std::optional<WayAround> other = wayAroundCars(solids, cars, slanted, goal);
        REQUIRE(other.has_value());
        CHECK(closestToCar(*other, slanted, goal, cars.front()) >= kPedestrianRadius);
        CHECK(distanceBetween(other->turns.front(), beside(-kCarHalfSize.x, 0.0F)) < 2.0F);
    }
}

TEST_CASE("a row of cars: through a wide gap, but around the end if the gaps are too narrow") {
    const CollisionMap solids = openGround();
    const Vec2 from{5.0F, -5.0F};
    SUBCASE("1.6 m between them, as on the city's streets") {
        const std::vector<TurnedBox> cars = rowOfCars(4, 1.6F);
        const Vec2 goal{5.0F, 1.4F};
        const std::optional<WayAround> way = wayAroundCars(solids, cars, from, goal);
        REQUIRE(way.has_value());
        CHECK(way->length < 9.0F);
    }
    SUBCASE("half a meter between them") {
        const std::vector<TurnedBox> cars = rowOfCars(4, 0.5F);
        const Vec2 goal{4.9F, 1.4F}; // behind the second car
        const std::optional<WayAround> way = wayAroundCars(solids, cars, from, goal);
        REQUIRE(way.has_value());
        CHECK(way->turns.front().x == doctest::Approx(-kCarHalfSize.x - kCarTurnDistance));
        for (const TurnedBox& car : cars) {
            CHECK(closestToCar(*way, from, goal, car) >= kPedestrianRadius);
        }
    }
    SUBCASE("a gap just wide enough for the strip, but not for the body") {
        const std::vector<TurnedBox> cars = rowOfCars(2, 0.58F);
        const float middle = kCarHalfSize.x + 0.29F;
        CHECK(carInWay(cars, {middle, -5.0F}, {middle, 5.0F}));
    }
}

TEST_CASE("the way does not turn right next to a second car") {
    const CollisionMap solids = openGround();
    // The shortest way would turn at a corner of the first car that is only
    // 16 cm from the second one.
    const std::vector<TurnedBox> cars{carAt({-1.843F, -1.204F}, 2.748F),
                                      carAt({2.125F, 1.325F}, 1.459F)};
    const std::optional<WayAround> way =
        wayAroundCars(solids, cars, {-2.79F, -8.0F}, {2.11F, 8.0F});
    REQUIRE(way.has_value());
    REQUIRE_FALSE(way->turns.empty());
    for (const Vec2 turn : way->turns) {
        for (const TurnedBox& car : cars) {
            CHECK(distanceToBox(turn, car) > kPedestrianRadius - 0.02F);
        }
    }
}

TEST_CASE("the way around a car does not go through a wall") {
    CollisionMap solids = openGround();
    const std::vector<TurnedBox> cars{carAt({0.0F, 0.0F})};
    const Vec2 from{1.0F, -5.0F};
    const Vec2 goal{1.0F, 1.4F};
    // A garden wall right at the front of the car, which is the closer end.
    solids.addPolygon(wallOutline({.a = {2.6F, -10.0F}, .b = {2.6F, 10.0F}, .height = 1.0F}));
    const std::optional<WayAround> way = wayAroundCars(solids, cars, from, goal);
    REQUIRE(way.has_value());
    CHECK(way->turns.front().x < 0.0F);

    // One at the back, too. Now there is no way.
    solids.addPolygon(wallOutline({.a = {-2.6F, -10.0F}, .b = {-2.6F, 10.0F}, .height = 1.0F}));
    CHECK_FALSE(wayAroundCars(solids, cars, from, goal).has_value());
    CHECK_FALSE(nextTurnAroundCars(solids, cars, from, goal, std::nullopt).has_value());
}

TEST_CASE("the way goes around a limited number of cars") {
    const CollisionMap solids = openGround();
    const std::vector<TurnedBox> cars = rowOfCars(11, 0.5F);
    CHECK_FALSE(wayAroundCars(solids, cars, {24.5F, -3.0F}, {24.5F, 3.0F}).has_value());
}

TEST_CASE("some cars are never in the way") {
    const Vec2 from{-10.0F, 0.0F};
    const Vec2 goal{0.5F, 0.0F};
    CHECK_FALSE(carInWay(std::vector{carAt({0.0F, 0.0F})}, from, goal));   // the player sits in it
    CHECK_FALSE(carInWay(std::vector{carAt({-10.0F, 0.0F})}, from, goal)); // it stands on them
    CHECK_FALSE(carInWay(std::vector{carAt({-5.0F, kNaN})}, from, goal));
    CHECK_FALSE(carInWay(std::vector{carAt({-5.0F, 0.0F}, kNaN)}, from, goal));
    CHECK(carInWay(std::vector{carAt({-5.0F, 0.0F})}, from, goal));
    CHECK_FALSE(wayAroundCars(openGround(), {}, {kNaN, 0.0F}, goal).has_value());
}

TEST_CASE("an officer who leans on a car can run along it, but not through it") {
    const std::vector<TurnedBox> cars{carAt({0.0F, 0.0F})};
    // The body sank 5 mm into the car.
    const Vec2 from{0.0F, -kCarHalfSize.y - kPedestrianRadius + 0.005F};
    CHECK_FALSE(carInWay(cars, from, {10.0F, from.y}));
    CHECK_FALSE(carInWay(cars, from, {0.0F, -10.0F}));
    CHECK(carInWay(cars, from, {10.0F, 0.0F}));
}

TEST_CASE("an officer keeps to one side of a car, until the other way is much shorter") {
    const CollisionMap solids = openGround();
    const std::vector<TurnedBox> cars{carAt({0.0F, 0.0F})};
    const Vec2 from{0.0F, -4.0F};
    const std::optional<Vec2> east =
        nextTurnAroundCars(solids, cars, from, {0.4F, 1.4F}, std::nullopt);
    REQUIRE(east.has_value());
    CHECK(east->x > 0.0F);
    // The player steps to the west. Now the way around the west end is shorter,
    // by twice as much as they stepped past the middle.
    CHECK(nextTurnAroundCars(solids, cars, from, {-0.4F, 1.4F}, std::nullopt)->x < 0.0F);
    CHECK(nextTurnAroundCars(solids, cars, from, {-0.4F, 1.4F}, east)->x > 0.0F);
    CHECK(nextTurnAroundCars(solids, cars, from, {-1.8F, 1.4F}, east)->x < 0.0F);

    // Almost past the first corner, they go for the next one on the same side.
    const Vec2 atCorner{2.7F, -1.1F};
    const std::optional<Vec2> next = nextTurnAroundCars(solids, cars, atCorner, {0.4F, 1.4F}, east);
    REQUIRE(next.has_value());
    CHECK(next->x > 0.0F);
    CHECK(next->y > 0.0F);
}

TEST_CASE("an officer drops a turn that they cannot reach any more") {
    CollisionMap solids = openGround();
    std::vector<TurnedBox> cars{carAt({0.0F, 0.0F})};
    const Vec2 from{0.0F, -4.0F};
    const Vec2 goal{0.1F, 1.4F};
    const std::optional<Vec2> east = nextTurnAroundCars(solids, cars, from, goal, std::nullopt);
    REQUIRE(east.has_value());
    CHECK(east->x > 0.0F);
    SUBCASE("another car stops there") {
        cars.push_back(carAt({3.5F, -1.5F}, std::numbers::pi_v<float> / 2.0F));
    }
    SUBCASE("a wall is in between") {
        solids.addPolygon(wallOutline({.a = {1.5F, -9.0F}, .b = {1.5F, -1.0F}, .height = 1.0F}));
    }
    CHECK(nextTurnAroundCars(solids, cars, from, goal, east)->x < 0.0F);
}

TEST_CASE("a car covers a spot if nobody can stand there") {
    const std::vector<TurnedBox> cars{carAt({0.0F, 0.0F})};
    CHECK(carCovers(cars, {0.0F, 0.0F}));
    CHECK(carCovers(cars, {0.0F, kCarHalfSize.y + 0.2F}));
    CHECK_FALSE(carCovers(cars, {0.0F, kCarHalfSize.y + kPedestrianRadius}));
    CHECK_FALSE(carCovers({}, {0.0F, 0.0F}));
}
