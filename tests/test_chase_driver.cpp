#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/police/chase_driver.hpp"
#include "core/police/chase_way.hpp"
#include "core/police/street_net.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/routes.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <random>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kStep = 1.0F / 60.0F;

// An open field, 400 m wide. Tests put their walls into it.
CollisionMap field() {
    return {{-200.0F, -200.0F}, {200.0F, 200.0F}};
}

void addBox(CollisionMap& solids, Vec2 min, Vec2 max) {
    solids.addPolygon(std::vector<Vec2>{min, {max.x, min.y}, max, {min.x, max.y}});
}

CarView standingCar(Vec2 center, float heading = 0.0F) {
    return {.box = {.center = center, .halfSize = kCarHalfSize, .heading = heading}};
}

// One police car in a world without Box2D. It drives through everything, so the
// tests look at whether it touched something.
struct TestDrive {
    CollisionMap solids = field();
    ChaseWay way;
    std::vector<CarView> cars;
    std::vector<PilotPerson> people;
    std::optional<Vec2> stopShortOf;
    float speedLimit = kCarTopSpeed;

    CarMotion motion;
    Vec2 position;
    ChasePilot pilot;
    DriveInput input; // of the last step

    int steps = 0;
    bool hitWall = false;
    bool hitCar = false;
    std::vector<int> backUps; // the step in which each one began
    std::vector<int> backUpEnds;

    [[nodiscard]] TurnedBox box() const {
        return {.center = position, .halfSize = kCarHalfSize, .heading = motion.heading};
    }
    [[nodiscard]] float speed() const { return forwardSpeed(motion.velocity, motion.heading); }
    [[nodiscard]] PilotView view() const {
        return {.motion = motion,
                .position = position,
                .way = &way,
                .speedLimit = speedLimit,
                .stopShortOf = stopShortOf,
                .solids = &solids,
                .cars = cars,
                .people = people};
    }

    void step() {
        const bool wasBackingUp = pilot.backUpSteps > 0;
        input = stepPilot(pilot, view());
        if (pilot.backUpSteps > 0 && !wasBackingUp) {
            backUps.push_back(steps);
        }
        if (pilot.backUpSteps == 0 && wasBackingUp) {
            backUpEnds.push_back(steps);
        }
        motion = stepCarMotion(motion, input, true, kStep);
        motion.heading += motion.turnRate * kStep;
        position = add(position, scaled(motion.velocity, kStep));
        for (CarView& car : cars) {
            car.box.center = add(car.box.center, scaled(car.velocity, kStep));
        }
        for (PilotPerson& person : people) {
            person.position = add(person.position, scaled(person.velocity, kStep));
        }
        hitWall = hitWall || solids.overlapsBox(box(), SolidFilter::CarBlockers);
        hitCar = hitCar || std::ranges::any_of(cars, [this](const CarView& car) {
                     return boxTouchesBox(box(), car.box);
                 });
        ++steps;
    }

    void run(int count) {
        for (int i = 0; i < count; ++i) {
            step();
        }
    }

    // Drives until the car is within `reach` meters of the place, for at most
    // `seconds`. True if it got there.
    bool runTo(Vec2 place, float reach, int seconds) {
        for (int i = 0; i < seconds * 60; ++i) {
            step();
            if (lengthOf(sub(position, place)) < reach) {
                return true;
            }
        }
        return false;
    }
};

ChaseWay wayOf(const std::vector<Vec2>& points) {
    return ChaseWay(points);
}

// A street along the x axis, from -100 to 100, between two long walls.
TestDrive streetDrive(float width) {
    TestDrive drive;
    addBox(drive.solids, {-100.0F, width / 2.0F}, {100.0F, (width / 2.0F) + 0.3F});
    addBox(drive.solids, {-100.0F, (-width / 2.0F) - 0.3F}, {100.0F, -width / 2.0F});
    drive.way = wayOf({{-90.0F, 0.0F}, {90.0F, 0.0F}});
    return drive;
}

// A car at (0, 0) between two long walls: one `ahead` meters in front of its nose,
// and one `behind` meters behind its rear. The way goes on through the wall.
TestDrive boxedIn(float ahead, float behind) {
    TestDrive drive;
    const float front = kCarHalfSize.x + ahead;
    const float rear = -kCarHalfSize.x - behind;
    addBox(drive.solids, {front, -100.0F}, {front + 1.0F, 100.0F});
    addBox(drive.solids, {rear - 1.0F, -100.0F}, {rear, 100.0F});
    drive.way = wayOf({{-90.0F, 0.0F}, {90.0F, 0.0F}});
    return drive;
}

} // namespace

// --- Walls ------------------------------------------------------------------------

TEST_CASE("a police car drives around a corner between buildings") {
    TestDrive drive;
    // Two streets, 7 m wide, that meet in a right angle.
    addBox(drive.solids, {-60.0F, 3.5F}, {-3.5F, 60.0F});   // inside the corner
    addBox(drive.solids, {-60.0F, -20.0F}, {20.0F, -3.5F}); // outside, below
    addBox(drive.solids, {3.5F, -20.0F}, {20.0F, 60.0F});   // outside, right
    drive.way = wayOf({{-55.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 55.0F}});
    drive.position = {-50.0F, 0.0F};
    CHECK(drive.runTo({0.0F, 45.0F}, 3.0F, 12));
    CHECK_FALSE(drive.hitWall);
    CHECK(drive.backUps.empty());
}

TEST_CASE("a police car turns around in a street 6.5 m wide") {
    // The car is 4.4 m long, so it cannot do it in one go.
    for (const float side : {-1.5F, 0.0F, 1.5F}) {
        CAPTURE(side);
        TestDrive drive = streetDrive(6.5F);
        drive.position = {0.0F, side};
        drive.motion.heading = kPi; // the way leads east
        CHECK(drive.runTo({40.0F, 0.0F}, 3.0F, 25));
        CHECK_FALSE(drive.hitWall);
        CHECK_FALSE(drive.backUps.empty());
        CHECK(std::cos(drive.motion.heading) > 0.9F);
    }
}

TEST_CASE("a police car brakes for a wall across its way") {
    TestDrive drive;
    addBox(drive.solids, {50.0F, -60.0F}, {52.0F, 60.0F});
    drive.way = wayOf({{-60.0F, 0.0F}, {150.0F, 0.0F}});
    drive.position = {-50.0F, 0.0F};
    drive.motion.velocity = {25.0F, 0.0F};
    drive.run(1200);
    CHECK_FALSE(drive.hitWall);
    CHECK(drive.position.x > 30.0F); // it came close
}

TEST_CASE("a way that cuts a building's corner does not take the car into it") {
    // The lanes of the street net do not keep clear of walls. So about 2% of them
    // run a car into one. This way goes 1 m deep through the corner of a house.
    TestDrive drive;
    addBox(drive.solids, {0.0F, -1.0F}, {15.0F, 20.0F});
    addBox(drive.solids, {-60.0F, -12.0F}, {60.0F, -10.0F}); // the other side
    drive.way = wayOf({{-60.0F, 0.0F}, {60.0F, 0.0F}});
    drive.position = {-50.0F, 0.0F};
    CHECK(drive.runTo({50.0F, 0.0F}, 3.0F, 15));
    CHECK_FALSE(drive.hitWall);
}

TEST_CASE("a car right next to a wall still drives away") {
    // It is closer than kWallRoom, so every short drive starts too close.
    TestDrive drive = streetDrive(6.5F);
    drive.position = {0.0F, 3.25F - kCarHalfSize.y - 0.03F};
    CHECK(drive.runTo({40.0F, 0.0F}, 3.0F, 8));
    CHECK(drive.backUps.empty());
}

// --- People -----------------------------------------------------------------------

TEST_CASE("a police car stops 6 m short of the player on foot, and it is not stuck then") {
    TestDrive drive;
    const Vec2 player{40.0F, 1.0F};
    drive.way = wayOf({{-60.0F, 0.0F}, {60.0F, 0.0F}});
    drive.position = {-50.0F, 0.0F};
    drive.people = {{.position = player}};
    drive.stopShortOf = player;
    drive.run(600);
    const Vec2 place = drive.position;
    CHECK(lengthOf(sub(place, player)) > kStopShort - 0.7F);
    CHECK(lengthOf(sub(place, player)) < kStopShort + kStopShortSlack + 0.1F);
    CHECK(std::abs(drive.speed()) < 0.01F);
    drive.run(600); // 10 s more
    CHECK(lengthOf(sub(drive.position, place)) < 0.01F);
    // The player leaves. The car drives on at once, so standing here did not count
    // as being stuck.
    drive.people.clear();
    drive.stopShortOf.reset();
    drive.run(60);
    CHECK(drive.position.x > place.x + 3.0F);
    CHECK(drive.backUps.empty());
}

TEST_CASE("a police car waits at the end of its way for a player off the street") {
    TestDrive drive;
    drive.way = wayOf({{-60.0F, 0.0F}, {40.0F, 0.0F}});
    drive.position = {-50.0F, 0.0F};
    drive.stopShortOf = Vec2{40.0F, 15.0F}; // in a yard
    drive.run(1200);
    CHECK(std::abs(drive.position.x - (40.0F - kWayEndRoom)) < 1.0F);
    CHECK(std::abs(drive.speed()) < 0.01F);
    CHECK(drive.backUps.empty());
}

TEST_CASE("a police car drives around a person who stands in the street") {
    TestDrive drive = streetDrive(9.0F);
    const Vec2 person{0.0F, 0.0F};
    drive.people = {{.position = person}};
    drive.position = {-60.0F, 0.0F};
    float closest = 100.0F;
    for (int i = 0; i < 900 && drive.position.x < 40.0F; ++i) {
        drive.step();
        closest = std::min(closest, distanceToBox(person, drive.box()));
    }
    CHECK(drive.position.x >= 40.0F);
    CHECK(closest > 0.3F); // a person is 0.25 m wide to each side
    CHECK_FALSE(drive.hitWall);
}

TEST_CASE("a police car brakes for a person even when it is too late") {
    // There is no way around in this narrow street, and too little room to brake.
    TestDrive drive = streetDrive(2.6F);
    drive.people = {{.position = {8.0F, 0.0F}}};
    drive.motion.velocity = {20.0F, 0.0F};
    drive.step();
    CHECK(drive.input.brake == 1.0F);
}

TEST_CASE("a police car expects a person to walk on") {
    // Nobody is in front of the car yet. But the person gets there with the car.
    TestDrive drive = streetDrive(4.0F);
    drive.motion.velocity = {10.0F, 0.0F};
    drive.people = {{.position = {12.0F, -3.0F}, .velocity = {0.0F, 3.0F}}};
    drive.step();
    CHECK(drive.input.brake > 0.0F);
    // The same person stands still. Then the street is free.
    TestDrive free = streetDrive(4.0F);
    free.motion.velocity = {10.0F, 0.0F};
    free.people = {{.position = {12.0F, -3.0F}}};
    free.step();
    CHECK(free.input.brake == 0.0F);
}

TEST_CASE("a person beside the car does not hold it") {
    TestDrive drive = streetDrive(9.0F);
    drive.people = {{.position = {0.0F, kCarHalfSize.y + 0.3F}}};
    CHECK(drive.runTo({40.0F, 0.0F}, 3.0F, 8));
    CHECK(drive.backUps.empty());
}

// --- Cars -------------------------------------------------------------------------

TEST_CASE("a police car drives around a standing car") {
    TestDrive drive = streetDrive(9.0F);
    drive.cars = {standingCar({0.0F, 0.3F})};
    drive.position = {-60.0F, 0.0F};
    CHECK(drive.runTo({40.0F, 0.0F}, 3.0F, 12));
    CHECK_FALSE(drive.hitCar);
    CHECK_FALSE(drive.hitWall);
}

TEST_CASE("a police car expects a moving car to drive on") {
    // A car comes from the right. A driver who thinks that it stands still would
    // run into it at the crossing.
    for (const float from : {-17.0F, -19.0F, -22.0F}) {
        CAPTURE(from);
        TestDrive drive;
        drive.way = wayOf({{-90.0F, 0.0F}, {90.0F, 0.0F}});
        drive.position = {-40.0F, 0.0F};
        drive.motion.velocity = {15.0F, 0.0F};
        CarView crossing = standingCar({0.0F, from}, kPi / 2.0F);
        crossing.velocity = {0.0F, 10.0F};
        drive.cars = {crossing};
        CHECK(drive.runTo({40.0F, 0.0F}, 5.0F, 10));
        CHECK_FALSE(drive.hitCar);
    }
}

TEST_CASE("after two tries, a police car pushes a car out of its way") {
    // A standing car closes the street. The test cars do not move when they are
    // hit, so the police car just drives through.
    TestDrive drive = streetDrive(4.0F);
    drive.cars = {standingCar({12.0F, 0.0F}, kPi / 2.0F)};
    while (!drive.hitCar && drive.steps < 1800) {
        drive.step();
    }
    REQUIRE(drive.hitCar);
    CHECK(drive.backUps.size() == 2);
    CHECK(drive.speed() < kPushSpeed + 0.5F);
    // Far away from that spot, it is in a hurry again.
    drive.cars.clear();
    drive.run(300);
    CHECK(drive.pilot.tries == 0);
    CHECK(drive.speed() > 10.0F);
}

TEST_CASE("a second police car waits behind the one that stopped at the player") {
    TestDrive drive = streetDrive(3.0F); // no room to pass
    const Vec2 player{40.0F, 0.0F};
    drive.people = {{.position = player}};
    drive.stopShortOf = player;
    drive.cars = {standingCar({40.0F - kStopShort, 0.0F})};
    drive.cars[0].driver = HarmedBy::PoliceCar;
    drive.run(1200);
    CHECK_FALSE(drive.hitCar);
    CHECK(drive.backUps.empty()); // it is not stuck
    CHECK(std::abs(drive.speed()) < 0.01F);
    CHECK(drive.position.x > 40.0F - kQueueReach);
    // The first car leaves. Now the second one takes its place.
    drive.cars.clear();
    drive.run(180);
    CHECK(std::abs(drive.position.x - (40.0F - kStopShort)) < 1.0F);
}

TEST_CASE("close to the player, a police car does not wait behind a car that is not the police") {
    // The player got out of their car, and stands 18 m ahead of the police car.
    const Vec2 player{18.0F, 0.0F};
    for (const HarmedBy driver : {HarmedBy::LooseCar, HarmedBy::AiCar}) {
        CAPTURE(static_cast<int>(driver));
        TestDrive drive = streetDrive(12.0F);
        drive.way = wayOf({{-90.0F, 0.0F}, player});
        drive.people = {{.position = player}};
        drive.stopShortOf = player;
        drive.cars = {standingCar({(2.0F * kCarHalfSize.x) + 1.0F, 0.0F})}; // 1 m ahead
        drive.cars[0].driver = driver;
        CHECK(drive.runTo(player, 8.0F, 20));
        CHECK_FALSE(drive.hitCar);
        CHECK_FALSE(drive.hitWall);
    }
}

TEST_CASE("a car right next to another car still drives away") {
    // It is closer than kCarRoom, so every short drive starts too close.
    TestDrive drive = streetDrive(9.0F);
    drive.cars = {standingCar({0.0F, (2.0F * kCarHalfSize.y) + 0.05F})};
    CHECK(drive.runTo({40.0F, 0.0F}, 3.0F, 8));
    CHECK(drive.backUps.empty());
}

// --- Stuck ------------------------------------------------------------------------

TEST_CASE("a car that faces away from its way backs up at once") {
    TestDrive drive = streetDrive(5.5F);
    drive.motion.heading = kPi; // the way leads east
    drive.step();
    CHECK(drive.pilot.backUpSteps > 0); // not only after kStuckSteps
    CHECK(drive.input.brake == 1.0F);   // the brake of a standing car is the reverse gear

    // A little less than kFacingAway: it turns while it drives forward.
    drive = streetDrive(20.0F);
    drive.motion.heading = kFacingAway - 0.3F;
    drive.run(30);
    CHECK(drive.pilot.backUpSteps == 0);
    CHECK(drive.speed() > 1.0F);
}

TEST_CASE("a stuck car does not back up again before it drove forward for 90 steps") {
    TestDrive drive;
    SUBCASE("a wall across its way") {
        drive = boxedIn(1.0F, 12.0F);
    }
    SUBCASE("it faces the wrong way in a narrow street") {
        // This car backs up at once, not only after kStuckSteps.
        drive = streetDrive(5.5F);
        drive.motion.heading = kPi;
    }
    drive.run(3000);
    CHECK_FALSE(drive.hitWall);
    REQUIRE(drive.backUps.size() >= 2);
    REQUIRE(drive.backUpEnds.size() + 1 >= drive.backUps.size());
    for (std::size_t i = 1; i < drive.backUps.size(); ++i) {
        CAPTURE(i);
        CHECK(drive.backUps[i] - drive.backUpEnds[i - 1] >= kForwardSteps);
    }
    for (std::size_t i = 0; i < drive.backUpEnds.size(); ++i) {
        CHECK(drive.backUpEnds[i] - drive.backUps[i] <= kBackUpSteps);
    }
}

TEST_CASE("a car stops backing up when something is behind it") {
    // The rear moves back during the first try. How far does it get?
    const auto rearAfterTry = [](TestDrive drive) {
        while (drive.backUpEnds.empty() && drive.steps < 600) {
            drive.step();
        }
        REQUIRE(drive.backUps.size() == 1);
        CHECK(drive.steps - drive.backUps.front() < kBackUpSteps); // it stopped early
        drive.run(30);                                             // until it stands
        CHECK_FALSE(drive.hitWall);
        CHECK_FALSE(drive.hitCar);
        for (const PilotPerson& person : drive.people) {
            CHECK(distanceToBox(person.position, drive.box()) > kPedestrianRadius);
        }
        return drive.position.x - (std::cos(drive.motion.heading) * kCarHalfSize.x);
    };
    const float behind = -kCarHalfSize.x - 2.0F;
    TestDrive drive = boxedIn(0.5F, 20.0F);
    SUBCASE("a wall") {
        drive = boxedIn(0.5F, 2.0F);
    }
    SUBCASE("a car") {
        drive.cars = {standingCar({behind - kCarHalfSize.x, 0.0F})};
    }
    SUBCASE("a person") {
        drive.people = {{.position = {behind, 0.0F}}};
    }
    const float rear = rearAfterTry(drive);
    CHECK(rear < behind + 1.5F); // it did back up
    CHECK(rear > behind + 0.3F);
}

TEST_CASE("a car that backs up stops for the player on foot") {
    TestDrive drive = boxedIn(0.5F, 20.0F);
    while (drive.speed() > -2.0F && drive.steps < 600) {
        drive.step();
    }
    REQUIRE(drive.speed() <= -2.0F);
    drive.stopShortOf = Vec2{0.0F, 3.0F};
    drive.run(60);
    CHECK(drive.pilot.backUpSteps == 0);
    CHECK(std::abs(drive.speed()) < 0.01F);
}

TEST_CASE("a car between two others gets out in small moves") {
    // It has 1.2 m of room at each end. Without the drives that creep, it would
    // stand there for good.
    for (const float heading : {0.0F, kPi}) {
        CAPTURE(heading);
        TestDrive drive;
        drive.way = wayOf({{-90.0F, 0.0F}, {90.0F, 0.0F}});
        const float curb = -3.4F;
        const float gap = (2.0F * kCarHalfSize.x) + 1.2F;
        drive.cars = {standingCar({gap, curb}), standingCar({-gap, curb})};
        drive.position = {0.0F, curb};
        drive.motion.heading = heading;
        CHECK(drive.runTo({40.0F, 0.0F}, 3.0F, 20));
        CHECK_FALSE(drive.hitCar);
    }
}

// --- No way -----------------------------------------------------------------------

TEST_CASE("a car with no way brakes and stands, and it is not stuck") {
    for (const ChaseWay& way : {ChaseWay{}, wayOf({{10.0F, 0.0F}})}) {
        TestDrive drive;
        drive.way = way;
        drive.motion.velocity = {20.0F, 0.0F};
        drive.run(600);
        CHECK(drive.position.x > 10.0F);
        CHECK(drive.position.x < 20.0F);
        CHECK(std::abs(drive.speed()) < 0.01F);
        CHECK(drive.backUps.empty());
    }
    // Nothing at all to look at works too.
    ChasePilot pilot;
    CHECK(stepPilot(pilot, PilotView{}).brake == 1.0F);
}

TEST_CASE("a car with no way still steers clear of a wall") {
    // The wall ends 0.5 m to the left of the car's middle. Straight on, the car
    // needs 14.3 m to stop, and it has 11.
    TestDrive drive;
    addBox(drive.solids, {13.2F, -0.5F}, {16.0F, 30.0F});
    drive.way = ChaseWay{};
    drive.motion.velocity = {20.0F, 0.0F};
    drive.run(180);
    CHECK_FALSE(drive.hitWall);
}

TEST_CASE("a car past the end of its way stops") {
    TestDrive drive;
    drive.way = wayOf({{-90.0F, 0.0F}, {0.0F, 0.0F}});
    drive.position = {-80.0F, 0.0F};
    drive.run(900);
    CHECK(drive.position.x > 0.0F);
    CHECK(drive.position.x < 40.0F);
    CHECK(std::abs(drive.speed()) < 0.01F);
    CHECK(drive.backUps.empty());
}

// --- The rules of the driver ------------------------------------------------------

TEST_CASE("a speed limit from outside holds") {
    TestDrive drive;
    drive.way = wayOf({{-90.0F, 0.0F}, {190.0F, 0.0F}});
    drive.speedLimit = 6.0F;
    float fastest = 0.0F;
    for (int i = 0; i < 600; ++i) {
        drive.step();
        fastest = std::max(fastest, drive.speed());
    }
    CHECK(fastest > 5.0F);
    CHECK(fastest < 6.5F);
    drive.speedLimit = kNan; // counts as 0
    drive.run(120);
    CHECK(std::abs(drive.speed()) < 0.01F);
}

TEST_CASE("the driver decides in every sixth step only") {
    const auto wall = [](TestDrive& drive) {
        drive.people = {{.position = {drive.position.x + 6.0F, 0.0F}}};
    };
    for (const int offset : {0, 2, 5}) {
        CAPTURE(offset);
        TestDrive drive = streetDrive(2.6F);
        drive.pilot.thinkIn = offset;
        drive.run(offset + 1);
        CHECK(drive.input.throttle > 0.0F);
        CHECK(drive.input.brake == 0.0F);
        // Now somebody stands in the way. The car notices it 6 steps later.
        wall(drive);
        for (int i = 0; i < kPilotThinkSteps - 1; ++i) {
            drive.step();
            CHECK(drive.input.brake == 0.0F);
        }
        drive.motion.velocity = {10.0F, 0.0F};
        drive.step();
        CHECK(drive.input.brake == 1.0F);
    }
}

TEST_CASE("the same view gives the same answer") {
    const auto places = [] {
        TestDrive drive = streetDrive(6.5F);
        drive.motion.heading = kPi;
        drive.cars = {standingCar({20.0F, 1.5F})};
        drive.people = {{.position = {30.0F, -1.0F}, .velocity = {0.0F, 0.5F}}};
        std::vector<Vec2> found;
        for (int i = 0; i < 600; ++i) {
            drive.step();
            found.push_back(drive.position);
        }
        return found;
    };
    const std::vector<Vec2> first = places();
    const std::vector<Vec2> second = places();
    CHECK(
        std::ranges::equal(first, second, [](Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; }));
}

TEST_CASE("a number that is not finite stops the car") {
    TestDrive drive = streetDrive(9.0F);
    drive.motion.velocity = {10.0F, 0.0F};
    drive.cars = {standingCar({40.0F, 0.0F})};
    drive.people = {{.position = {50.0F, 0.0F}}};
    drive.step();
    REQUIRE(drive.input.brake == 0.0F);

    const auto holds = [](const TestDrive& broken) {
        ChasePilot pilot = broken.pilot;
        const DriveInput input = stepPilot(pilot, broken.view());
        return input.throttle == 1.0F && input.brake == 1.0F && input.steer == 0.0F;
    };
    CHECK_FALSE(holds(drive));
    const auto check = [&](auto breakIt) {
        TestDrive broken = drive;
        breakIt(broken);
        CHECK(holds(broken));
    };
    check([](TestDrive& d) { d.position.x = kNan; });
    check([](TestDrive& d) { d.motion.velocity.y = kNan; });
    check([](TestDrive& d) { d.motion.heading = kNan; });
    check([](TestDrive& d) { d.motion.turnRate = kNan; });
    check([](TestDrive& d) { d.cars[0].box.center.x = kNan; });
    check([](TestDrive& d) { d.cars[0].velocity.x = kNan; });
    check([](TestDrive& d) { d.people[0].position.y = kNan; });

    // A broken place to stop at stops the car too, at the next decision.
    drive.stopShortOf = Vec2{kNan, 0.0F};
    drive.run(180);
    CHECK(std::abs(drive.speed()) < 0.01F);
}

// --- The real city ----------------------------------------------------------------

// Drives many short trips on the ways of the street net. It is skipped by default,
// because it reads the big map file. Run it with:
//   haganav_tests --no-skip --test-case="*police driver in the whole city*"
TEST_CASE("the police driver in the whole city gets there and touches no wall" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const Routes routes(map, buildLanes(map, {}, kCarHalfSize));
    const StreetNet net(map, routes);
    TestDrive empty;
    empty.solids = makeCollisionMap(map, placeCityProps(map));

    std::mt19937 rng(1);
    const auto between = [&rng](float low, float high) {
        // Not std::uniform_real_distribution: each standard library has its own.
        return low + ((high - low) * static_cast<float>(rng() % 10'000) / 10'000.0F);
    };
    int trips = 0;
    int arrived = 0;
    int touched = 0;
    while (trips < 200) {
        const std::optional<StreetSpot> goal = net.closest(
            {between(-1500.0F, 1500.0F), between(-1500.0F, 1500.0F)}, 30.0F, std::nullopt);
        if (!goal) {
            continue;
        }
        const std::optional<StreetSpot> start =
            net.closest(add(goal->point, {between(-200.0F, 200.0F), between(-200.0F, 200.0F)}),
                        30.0F, std::nullopt);
        if (!start) {
            continue;
        }
        const StreetField toGoal = net.fieldTo(*goal, 600.0F);
        TestDrive drive = empty;
        drive.position = start->point;
        drive.motion.heading = std::atan2(start->direction.y, start->direction.x);
        // One in four faces the wrong way.
        drive.motion.heading += rng() % 4 == 0 ? kPi : 0.0F;
        drive.stopShortOf = goal->point;
        if (net.wayAlong(toGoal, *start, 90.0F).size() < 2 ||
            drive.solids.overlapsBox(drive.box(), SolidFilter::CarBlockers)) {
            continue;
        }
        ++trips;
        bool there = false;
        for (int step = 0; step < 60 * 60 && !there; ++step) {
            if (step % 30 == 0) {
                const std::optional<StreetSpot> spot =
                    net.closest(drive.position, 60.0F, drive.motion.heading);
                const std::vector<Vec2> points =
                    spot ? net.wayAlong(toGoal, *spot, 90.0F) : std::vector<Vec2>{};
                if (points.size() >= 2) {
                    drive.way = ChaseWay(points); // else it keeps the old way
                }
            }
            drive.step();
            there = lengthOf(sub(drive.position, goal->point)) < 12.0F;
        }
        arrived += there ? 1 : 0;
        touched += drive.hitWall ? 1 : 0;
    }
    MESSAGE("arrived: ", arrived, " of ", trips, ", touched a wall: ", touched);
    CHECK(arrived >= 190);
    CHECK(touched <= 4);
}
