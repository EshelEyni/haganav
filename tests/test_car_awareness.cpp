#include "core/car.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/player.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// A crossing straight across a road, from (0, -6) to (0, 6). Its strip is
// 12 m long (north-south) and 3 m wide (east-west), around the origin.
WalkLink crossingLink() {
    return {0, 1, WalkLinkKind::Crossing, {{0.0F, -6.0F}, {0.0F, 6.0F}}, 12.0F, 0};
}

TurnedBox strip() {
    return crossingStrip(crossingLink()).value();
}

// A car on the road at `at`, facing east, moving at `velocity`.
CarView carAt(Vec2 at, Vec2 velocity = {}, float heading = 0.0F) {
    return {.box = {at, kCarHalfSize, heading}, .velocity = velocity};
}

// The x of a car's center when its front bumper just touches the strip's
// west edge, for a car that drives east.
constexpr float kTouchX = -(kCrossingStripWidth / 2.0F) - kCarHalfSize.x;

} // namespace

TEST_CASE("a crossing's strip runs the length of its link and is 3 m wide") {
    const TurnedBox box = strip();
    CHECK(box.center.x == doctest::Approx(0.0F));
    CHECK(box.center.y == doctest::Approx(0.0F));
    CHECK(box.halfSize.x == doctest::Approx(6.0F));
    CHECK(box.halfSize.y == doctest::Approx(kCrossingStripWidth / 2.0F));
    CHECK(box.heading == doctest::Approx(kPi / 2.0F));

    WalkLink broken = crossingLink();
    broken.points.resize(1);
    CHECK_FALSE(crossingStrip(broken).has_value());
}

TEST_CASE("a box that moves reaches another box only within the time asked") {
    const TurnedBox still = strip();
    // A car 30 m west of the crossing drives east at 10 m/s. Its bumper
    // reaches the strip after (30 - 2.2 - 1.5) / 10 = 2.63 s.
    const TurnedBox car{{-30.0F, 0.0F}, kCarHalfSize, 0.0F};
    CHECK(boxReachesBox(car, {10.0F, 0.0F}, still, 4.0F));
    CHECK(boxReachesBox(car, {10.0F, 0.0F}, still, 2.7F));
    CHECK_FALSE(boxReachesBox(car, {10.0F, 0.0F}, still, 2.6F));
    // Driving away, or standing still, it never gets there.
    CHECK_FALSE(boxReachesBox(car, {-10.0F, 0.0F}, still, 4.0F));
    CHECK_FALSE(boxReachesBox(car, {}, still, 4.0F));
    // A car that drives north, 3 m west of the strip, passes it by.
    const TurnedBox beside{{-3.0F - kCarHalfSize.y, -20.0F}, kCarHalfSize, kPi / 2.0F};
    CHECK_FALSE(boxReachesBox(beside, {0.0F, 10.0F}, still, 4.0F));
    // A car on the strip touches it now, moving or not.
    const TurnedBox on{{0.0F, 2.0F}, kCarHalfSize, 0.0F};
    CHECK(boxReachesBox(on, {}, still, 4.0F));
    CHECK(boxReachesBox(on, {20.0F, 0.0F}, still, 0.0F));
    // A negative time counts as 0 s: touching now still counts, and a box
    // that would only get there later does not.
    CHECK(boxReachesBox(on, {}, still, -1.0F));
    CHECK(boxReachesBox(on, {20.0F, 0.0F}, still, -1.0F));
    CHECK_FALSE(boxReachesBox(car, {10.0F, 0.0F}, still, -1.0F));
    // A car that comes at it at an angle, from the south-west, gets there.
    const TurnedBox slanted{{-20.0F, -20.0F}, kCarHalfSize, kPi / 4.0F};
    CHECK(boxReachesBox(slanted, {7.0F, 7.0F}, still, 4.0F));
    CHECK_FALSE(boxReachesBox(slanted, {7.0F, 7.0F}, still, 1.0F));
}

TEST_CASE("a broken value always reaches the strip") {
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    const TurnedBox car{{-30.0F, 0.0F}, kCarHalfSize, 0.0F};
    CHECK(boxReachesBox({{kNaN, 0.0F}, kCarHalfSize, 0.0F}, {}, strip(), 4.0F));
    CHECK(boxReachesBox(car, {kNaN, 0.0F}, strip(), 4.0F));
    CHECK(boxReachesBox(car, {}, {{0.0F, 0.0F}, kCarHalfSize, kNaN}, 4.0F));
    CHECK(boxReachesBox(car, {}, strip(), kNaN));
}

TEST_CASE("a car is coming when it is faster than 1 m/s and reaches the strip within 4 s") {
    const TurnedBox box = strip();
    // 30 m away at 10 m/s: there in 2.63 s.
    CHECK(carComing(std::array{carAt({-30.0F, 0.0F}, {10.0F, 0.0F})}, box));
    // 50 m away at 10 m/s: there in 4.63 s, so not yet.
    CHECK_FALSE(carComing(std::array{carAt({-50.0F, 0.0F}, {10.0F, 0.0F})}, box));
    // Close by, but slower than kComingCarSpeed: it creeps, or it stopped.
    CHECK_FALSE(carComing(std::array{carAt({kTouchX - 1.0F, 0.0F}, {0.9F, 0.0F})}, box));
    // It has passed: its rear left the strip, and it drives on away.
    CHECK_FALSE(carComing(std::array{carAt({-kTouchX + 0.1F, 0.0F}, {10.0F, 0.0F})}, box));
    // Any one coming car is enough.
    const std::array<CarView, 2> two{carAt({-50.0F, 0.0F}, {10.0F, 0.0F}),
                                     carAt({30.0F, -2.0F}, {-10.0F, 0.0F}, kPi)};
    CHECK(carComing(two, box));
    CHECK_FALSE(carComing({}, box));
}

TEST_CASE("a car's threat radius is the half width of the band it sweeps") {
    // Straight ahead: half its width. Sideways: half its length.
    CHECK(sweptHalfWidth(carAt({}, {10.0F, 0.0F})) == doctest::Approx(kCarHalfSize.y));
    CHECK(sweptHalfWidth(carAt({}, {0.0F, -10.0F})) == doctest::Approx(kCarHalfSize.x));
    // In a drift at 45 degrees, both sides count by the same part.
    const float drift = sweptHalfWidth(carAt({}, {10.0F, 10.0F}));
    CHECK(drift == doctest::Approx((kCarHalfSize.x + kCarHalfSize.y) * std::sqrt(0.5F)));
    // It turns with the car: a car facing north that drives north.
    CHECK(sweptHalfWidth(carAt({}, {0.0F, 5.0F}, kPi / 2.0F)) == doctest::Approx(kCarHalfSize.y));
}

TEST_CASE("only a fast car, or a player on the move, is a threat") {
    const std::array<CarView, 3> cars{carAt({0.0F, 0.0F}, {1.9F, 0.0F}),  // too slow
                                      carAt({10.0F, 0.0F}, {2.1F, 0.0F}), // a threat
                                      carAt({20.0F, 0.0F})};              // parked
    const Threat walking{{5.0F, 5.0F}, {2.9F, 0.0F}, kPlayerRadius};
    std::vector<ThreatSource> sources = threatSources(cars, walking);
    REQUIRE(sources.size() == 1);
    CHECK(sources[0].threat.position.x == doctest::Approx(10.0F));
    CHECK(sources[0].threat.radius == doctest::Approx(kCarHalfSize.y));
    CHECK(sources[0].range == doctest::Approx(kCarThreatRange));

    const Threat running{{5.0F, 5.0F}, {0.0F, 3.1F}, kPlayerRadius};
    sources = threatSources(cars, running);
    REQUIRE(sources.size() == 2);
    CHECK(sources[1].threat.radius == doctest::Approx(kPlayerRadius));
    CHECK(sources[1].range == doctest::Approx(kPlayerThreatRange));
    CHECK(threatSources(cars, std::nullopt).size() == 1);
}

TEST_CASE("a person sees a car within 20 m and the player within 10 m") {
    const std::array<CarView, 2> cars{carAt({19.0F, 0.0F}, {-10.0F, 0.0F}),
                                      carAt({0.0F, 21.0F}, {0.0F, -10.0F})};
    const Threat player{{0.0F, -9.0F}, {0.0F, 7.0F}, kPlayerRadius};
    const std::vector<ThreatSource> sources = threatSources(cars, player);
    std::vector<Threat> seen{Threat{}}; // threatsNear() clears it first
    threatsNear(sources, {0.0F, 0.0F}, seen);
    REQUIRE(seen.size() == 2);
    CHECK(seen[0].position.x == doctest::Approx(19.0F));
    CHECK(seen[1].position.y == doctest::Approx(-9.0F));
    // 2 m further west, both cars are out of range.
    threatsNear(sources, {-2.0F, 0.0F}, seen);
    REQUIRE(seen.size() == 1);
    CHECK(seen[0].radius == doctest::Approx(kPlayerRadius));
    // 2 m further north, the player is out of range, and both cars are in.
    threatsNear(sources, {0.0F, 2.0F}, seen);
    REQUIRE(seen.size() == 2);
    CHECK(seen[1].position.y == doctest::Approx(21.0F));
    // Nothing near: an empty list.
    threatsNear(sources, {100.0F, 100.0F}, seen);
    CHECK(seen.empty());
}

TEST_CASE("a hit's speed is the car's speed at the person, less the person's speed away") {
    // The person stands just off the car's front bumper.
    const Vec2 person{kCarHalfSize.x + kPedestrianRadius + 0.01F, 0.0F};
    const CarView car = carAt({}, {5.0F, 0.0F});
    REQUIRE(hitSpeed(car, person, {}).has_value());
    CHECK(*hitSpeed(car, person, {}) == doctest::Approx(5.0F));
    // Walking away softens the hit.
    CHECK(*hitSpeed(car, person, {1.5F, 0.0F}) == doctest::Approx(3.5F));
    // Walking into the car does not make it harder.
    CHECK(*hitSpeed(car, person, {-1.5F, 0.0F}) == doctest::Approx(5.0F));
    // A car that drives past along its side does not come at them.
    const Vec2 beside{0.0F, kCarHalfSize.y + kPedestrianRadius + 0.01F};
    CHECK(*hitSpeed(car, beside, {}) == doctest::Approx(0.0F));
    // Out of reach: no touch, no hit.
    const Vec2 farther{person.x + kKnockTouchMargin + 0.01F, 0.0F};
    CHECK_FALSE(hitSpeed(car, farther, {}).has_value());
    // The player's bigger circle still reaches the car from there.
    CHECK(hitSpeed(car, farther, {}, kPlayerRadius).has_value());
    CHECK(hardestHit(std::array{car}, farther, {}, kPlayerRadius));
    CHECK_FALSE(hardestHit(std::array{car}, farther, {}));
}

TEST_CASE("a spinning car hits with the speed of its swinging end") {
    // The car stands still but spins clockwise at 2 rad/s, so its rear
    // swings north. A person just north of its rear left corner is hit at
    // the turn rate times the corner's 2.2 m reach behind the center.
    CarView car = carAt({});
    car.turnRate = -2.0F;
    const Vec2 north{-kCarHalfSize.x, kCarHalfSize.y + kPedestrianRadius + 0.01F};
    REQUIRE(hitSpeed(car, north, {}).has_value());
    CHECK(*hitSpeed(car, north, {}) == doctest::Approx(2.0F * kCarHalfSize.x));
    // Spinning the other way, the rear swings away from them.
    car.turnRate = 2.0F;
    CHECK(*hitSpeed(car, north, {}) < 0.0F);
}

TEST_CASE("only a hit faster than 3 m/s knocks a person down") {
    const Vec2 person{kCarHalfSize.x + kPedestrianRadius, 0.0F};
    CHECK_FALSE(hardestHit(std::array{carAt({}, {1.0F, 0.0F})}, person, {}));
    CHECK_FALSE(hardestHit(std::array{carAt({}, {2.9F, 0.0F})}, person, {}));
    CHECK(hardestHit(std::array{carAt({}, {3.1F, 0.0F})}, person, {}));
    // A person who walks away at 1.5 m/s takes a 4 m/s hit as 2.5 m/s.
    CHECK_FALSE(hardestHit(std::array{carAt({}, {4.0F, 0.0F})}, person, {1.5F, 0.0F}));
    // A person who runs into a parked car is not knocked down.
    CHECK_FALSE(hardestHit(std::array{carAt({})}, person, {-kPedestrianRunSpeed, 0.0F}));
    // No car, no knock. A far car is skipped.
    CHECK_FALSE(hardestHit({}, person, {}));
    CHECK_FALSE(hardestHit(std::array{carAt({30.0F, 0.0F}, {-20.0F, 0.0F})}, person, {}));
}

TEST_CASE("of two cars that hit a person, the faster hit counts") {
    // The person stands between two cars that come at them from both sides.
    const Vec2 person{kCarHalfSize.x + kPedestrianRadius, 0.0F};
    const CarView slow = carAt({}, {5.0F, 0.0F});
    CarView fast = carAt({2.0F * person.x, 0.0F}, {-12.0F, 0.0F});
    fast.driver = HarmedBy::AiCar;
    // The order of the cars does not matter.
    for (const std::array<CarView, 2>& cars : {std::array{slow, fast}, std::array{fast, slow}}) {
        const std::optional<CarHit> hit = hardestHit(cars, person, {});
        REQUIRE(hit);
        CHECK(hit->speed == doctest::Approx(12.0F));
        CHECK(hit->by == HarmedBy::AiCar);
    }
    const std::optional<CarHit> alone = hardestHit(std::array{slow}, person, {});
    REQUIRE(alone);
    CHECK(alone->speed == doctest::Approx(5.0F));
    CHECK(alone->by == HarmedBy::LooseCar); // a car with no driver of its own
    // A car with a broken speed hits nobody, and does not hide a real hit.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const CarView broken = carAt({}, {nan, nan});
    CHECK_FALSE(hardestHit(std::array{broken}, person, {}));
    CHECK(hardestHit(std::array{broken, fast}, person, {}));
}
