#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/police/officer.hpp"
#include "core/police/sight.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = 1.0F / 60.0F;
// A crew gets out for a car slower than kMaxExitSpeed. The same car must be slow
// enough to call an officer back.
static_assert(kOfficerRejoinSpeed == kMaxExitSpeed);

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

float speedOf(Vec2 velocity) {
    return std::hypot(velocity.x, velocity.y);
}

CollisionMap openGround() {
    return {{-200.0F, -200.0F}, {200.0F, 200.0F}};
}

// An officer in the open, with a view that a test can change. The player
// stands 10 m east of them, in view. Nothing moves unless a test moves it.
struct Scene {
    CollisionMap solids = openGround();
    std::vector<TurnedBox> cars; // the ones that stand still
    Trail trail;
    Officer officer = officerAtDoor({0.0F, 0.0F}, 0.0F, 0);
    OfficerView view{.position = {0.0F, 0.0F},
                     .door = Vec2{0.0F, 0.0F},
                     .orders = {.level = 1, .phase = ChasePhase::Chase, .place = {10.0F, 0.0F}},
                     .seesPlayer = true};

    Vec2 step(int steps = 1) {
        Vec2 velocity;
        for (int i = 0; i < steps; ++i) {
            velocity = stepOfficer(officer, view, trail, solids, cars);
        }
        return velocity;
    }

    // The same, but the officer really moves. There are no bodies, so nothing
    // stops them.
    void run(int steps) {
        for (int i = 0; i < steps; ++i) {
            const Vec2 velocity = step();
            view.position.x += velocity.x * kStep;
            view.position.y += velocity.y * kStep;
        }
    }
};

struct ChaseResult {
    bool caught = false;
    bool playerStillMoved = false; // when they were caught
    bool wentBack = false;
    OfficerState end = OfficerState::Chase;
    std::vector<Vec2> places; // the officer's, one for each step
};

// The player moves around two corners of a building at `playerSpeed`. An
// officer gets out where the player started, once the player is 10 m on. The
// officer is a real Box2D body, so walls stop it.
ChaseResult chaseAroundCorners(float playerSpeed) {
    CollisionMap solids = openGround();
    solids.addPolygon(
        std::vector<Vec2>{{0.0F, 0.0F}, {20.0F, 0.0F}, {20.0F, 20.0F}, {0.0F, 20.0F}});
    const std::vector<Vec2> way{{-1.0F, -0.5F}, {20.5F, -0.5F}, {20.5F, 20.5F}, {-60.0F, 20.5F}};

    PhysicsWorld physics;
    addCityColliders(physics, solids);
    const b2BodyId body = physics.addDynamicCircle(way[0], kPedestrianRadius);
    REQUIRE(physics.setSafetyFactor(body, kPlayerSafetyFactor));

    Officer officer = officerAtDoor(way[0], 0.0F, 3);
    Trail trail;
    ChaseResult result;
    Vec2 player = way[0];
    std::size_t corner = 1;
    float moved = 0.0F;
    for (int i = 0; i < 60 * 60 && !result.caught && officer.state != OfficerState::InCar; ++i) {
        if (corner < way.size()) {
            const float left = distanceBetween(player, way[corner]);
            const float stride = std::min(playerSpeed * kStep, left);
            player = left > stride ? lerp(player, way[corner], stride / left) : way[corner];
            corner += left > stride ? 0 : 1;
            moved += stride;
        }
        trail.add(player);
        if (moved < 10.0F) {
            continue;
        }
        const Vec2 from = physics.position(body);
        const OfficerView view{.position = from,
                               .door = way[0],
                               .orders = {.level = 1, .phase = ChasePhase::Chase, .place = player},
                               .seesPlayer = canSee(solids, from, player, kOfficerGiveUpDistance)};
        physics.setVelocity(body, stepOfficer(officer, view, trail, solids, {}));
        physics.step(kStep);
        const Vec2 now = physics.position(body);
        result.places.push_back(now);
        result.wentBack = result.wentBack || officer.state == OfficerState::Return;
        result.caught = canSee(solids, now, player, kOfficerStopDistance);
        result.playerStillMoved = corner < way.size();
    }
    result.end = officer.state;
    return result;
}

// The player runs around the free end of a garden wall, `aside` from the middle
// of the wall. Once the player is 3 m on, an officer runs after them. Once the
// officer is next to the player, the chase is over. Returns true if the officer
// gets back to the door. `start` moves the start, so the crumbs lie at other
// places around the end.
bool comesHomeAroundWallEnd(float aside, float start) {
    CollisionMap solids = openGround();
    solids.addPolygon(wallOutline({.a = {0.0F, 0.0F}, .b = {0.0F, 30.0F}, .height = 1.0F}));
    const std::vector<Vec2> way{
        {-aside, 8.0F + start}, {-aside, -aside}, {aside, -aside}, {aside, 12.0F}};

    PhysicsWorld physics;
    addCityColliders(physics, solids);
    const b2BodyId body = physics.addDynamicCircle(way[0], kPedestrianRadius);
    REQUIRE(physics.setSafetyFactor(body, kPlayerSafetyFactor));

    Officer officer = officerAtDoor(way[0], 0.0F, 0);
    Trail trail;
    Vec2 player = way[0];
    std::size_t corner = 1;
    float moved = 0.0F;
    bool over = false;
    for (int i = 0; i < 20 * 60 && !officer.gaveUp; ++i) {
        if (corner < way.size()) {
            const float left = distanceBetween(player, way[corner]);
            const float stride = std::min(kRunSpeed * kStep, left);
            player = left > stride ? lerp(player, way[corner], stride / left) : way[corner];
            corner += left > stride ? 0 : 1;
            moved += stride;
        }
        trail.add(player);
        if (moved < 3.0F) {
            continue;
        }
        const Vec2 from = physics.position(body);
        over = over || canSee(solids, from, player, kOfficerStopDistance);
        const OfficerView view{.position = from,
                               .door = way[0],
                               .orders = {.level = 1,
                                          .phase = over ? ChasePhase::None : ChasePhase::Chase,
                                          .place = player},
                               .seesPlayer = canSee(solids, from, player, kOfficerGiveUpDistance)};
        physics.setVelocity(body, stepOfficer(officer, view, trail, solids, {}));
        if (officer.state == OfficerState::InCar) {
            return over;
        }
        physics.step(kStep);
    }
    return false;
}

TurnedBox carAt(Vec2 center, float heading = 0.0F) {
    return {.center = center, .halfSize = kCarHalfSize, .heading = heading};
}

struct RunAroundCars {
    bool caught = false;
    bool home = false;        // back at the door after that
    float seconds = 0.0F;     // until they were next to the player
    float west = 0.0F;        // the smallest x of the officer until then
    float east = 0.0F;        // the largest
    std::vector<Vec2> places; // one for each step
};

// An officer gets out at `door`, and runs to a player on foot at `player`. `sway`
// makes the player step from side to side by that much. The cars are solid, and
// the officer is a real body. When the officer is next to the player, the chase
// is over, and they go back to the door.
RunAroundCars runAroundCars(const std::vector<TurnedBox>& cars, Vec2 door, Vec2 player,
                            float sway = 0.0F) {
    const CollisionMap solids = openGround();
    PhysicsWorld physics;
    for (const TurnedBox& car : cars) {
        REQUIRE(physics.addPolygonShape(physics.addStaticBody(), boxCorners(car)));
    }
    const b2BodyId body = physics.addDynamicCircle(door, kPedestrianRadius);
    REQUIRE(physics.setSafetyFactor(body, kPlayerSafetyFactor));

    Officer officer = officerAtDoor(door, 0.0F, 0);
    Trail trail;
    RunAroundCars result{.west = door.x, .east = door.x};
    for (int i = 0; i < 20 * 60 && !officer.gaveUp && !officer.mustLoseSight; ++i) {
        const Vec2 from = physics.position(body);
        const Vec2 place{player.x + (sway * std::sin(static_cast<float>(i) * 0.1F)), player.y};
        trail.add(place);
        if (!result.caught) {
            result.caught = canSee(solids, from, place, kOfficerStopDistance);
            result.seconds = static_cast<float>(i) * kStep;
            result.west = std::min(result.west, from.x);
            result.east = std::max(result.east, from.x);
        }
        const OfficerView view{
            .position = from,
            .door = door,
            .orders = {.level = 1,
                       .phase = result.caught ? ChasePhase::None : ChasePhase::Chase,
                       .place = place},
            .seesPlayer = !result.caught};
        physics.setVelocity(body, stepOfficer(officer, view, trail, solids, cars));
        if (officer.state == OfficerState::InCar) {
            result.home = true;
            return result;
        }
        physics.step(kStep);
        result.places.push_back(physics.position(body));
    }
    return result;
}

// Something that an officer cannot get around.
struct DeadEnd {
    CollisionMap solids = openGround();
    std::vector<TurnedBox> cars;
    Vec2 goal; // behind it
};

// 21 parked cars with gaps of half a meter. That is too narrow, and the row is
// longer than an officer looks.
DeadEnd rowWithoutWayAround() {
    DeadEnd scene{.goal = {0.0F, 1.5F}};
    for (int i = -10; i <= 10; ++i) {
        scene.cars.push_back(carAt({4.9F * static_cast<float>(i), 0.0F}));
    }
    return scene;
}

// How long an officer runs from `start` until they give up, in seconds. The
// officer is a real body, so they slide along the obstacle. In Return, they lost
// their crumbs, and the goal is their door. std::nullopt after 20 s.
std::optional<float> secondsUntilGivingUp(const DeadEnd& scene, Vec2 start, OfficerState state) {
    PhysicsWorld physics;
    addCityColliders(physics, scene.solids);
    for (const TurnedBox& car : scene.cars) {
        REQUIRE(physics.addPolygonShape(physics.addStaticBody(), boxCorners(car)));
    }
    const b2BodyId body = physics.addDynamicCircle(start, kPedestrianRadius);
    REQUIRE(physics.setSafetyFactor(body, kPlayerSafetyFactor));

    const bool chases = state == OfficerState::Chase;
    Officer officer = officerAtDoor(start, 0.0F, 0);
    officer.state = state;
    officer.wayBack.clear();
    Trail trail;
    trail.add(scene.goal);
    for (int i = 0; i < 20 * 60; ++i) {
        const OfficerView view{.position = physics.position(body),
                               .door = chases ? start : scene.goal,
                               .orders = {.level = 1,
                                          .phase = chases ? ChasePhase::Chase : ChasePhase::None,
                                          .place = scene.goal},
                               .seesPlayer = chases};
        physics.setVelocity(body, stepOfficer(officer, view, trail, scene.solids, scene.cars));
        if (chases ? officer.mustLoseSight : officer.gaveUp) {
            return static_cast<float>(i) * kStep;
        }
        physics.step(kStep);
    }
    return std::nullopt;
}

} // namespace

TEST_CASE("an officer runs around a standing car to the player, and back") {
    // The player stands 0.5 m behind the side of a parked car. These are the
    // three starts from #448: 12 m away, straight ahead and at two angles.
    for (const float degrees : {0.0F, 15.0F, 30.0F}) {
        CAPTURE(degrees);
        const float angle = degrees * std::numbers::pi_v<float> / 180.0F;
        const Vec2 player{0.0F, kCarHalfSize.y + 0.5F};
        const Vec2 door{player.x - (12.0F * std::sin(angle)), player.y - (12.0F * std::cos(angle))};
        const RunAroundCars run = runAroundCars({carAt({0.0F, 0.0F})}, door, player);
        CHECK(run.caught);
        CHECK(run.seconds < 2.5F);
        CHECK(run.home);
    }
}

TEST_CASE("an officer runs around their own car") {
    // They stand at the left door, and the player on the other side of the car.
    const float side = kCarHalfSize.y + 0.55F;
    for (const float x : {-2.0F, -0.5F, 0.0F, 0.5F, 2.0F}) {
        for (const float away : {0.0F, 2.0F, 5.0F}) {
            CAPTURE(x);
            CAPTURE(away);
            const RunAroundCars run =
                runAroundCars({carAt({0.0F, 0.0F})}, {0.0F, side}, {x, -side - away});
            CHECK(run.caught);
            CHECK(run.seconds < 2.0F);
            CHECK(run.home);
        }
    }
}

TEST_CASE("an officer runs around a row of parked cars") {
    // Five cars in a row from west to east. The player is behind the second one.
    float gap = 0.0F;
    bool through = false;
    SUBCASE("through a gap that is wide enough") {
        gap = 1.6F;
        through = true;
    }
    SUBCASE("around the end if the gaps are too narrow") {
        gap = 0.55F;
    }
    std::vector<TurnedBox> cars;
    for (int i = 0; i < 5; ++i) {
        cars.push_back(carAt({static_cast<float>(i) * ((2.0F * kCarHalfSize.x) + gap), 0.0F}));
    }
    const float x = (2.0F * kCarHalfSize.x) + gap;
    const RunAroundCars run = runAroundCars(cars, {x, -8.0F}, {x, kCarHalfSize.y + 0.5F});
    CHECK(run.caught);
    CHECK(run.home);
    CHECK((run.west > -kCarHalfSize.x) == through);
}

TEST_CASE("an officer does not switch between the two ends of a car") {
    // The player stands behind the middle of the car, and steps from side to
    // side. So the shorter way changes all the time.
    for (const float sway : {0.1F, 0.5F, 0.9F}) {
        CAPTURE(sway);
        const RunAroundCars run =
            runAroundCars({carAt({0.0F, 0.0F})}, {0.0F, -6.0F}, {0.0F, 1.4F}, sway);
        CHECK(run.caught);
        CHECK(run.seconds < 2.0F);
        // They went to one end only.
        CHECK((run.west > -0.5F || run.east < 0.5F));
    }
}

TEST_CASE("an officer remembers which end of a car they run to") {
    Scene scene;
    scene.cars = {carAt({5.0F, 0.0F}, std::numbers::pi_v<float> / 2.0F)};
    scene.view.orders.place = {6.4F, 0.3F};
    CHECK(scene.step(kOfficerLookSteps).y > 0.0F); // the north end is closer
    scene.view.orders.place.y = -0.3F;             // now the south end is, by a little
    CHECK(scene.step(2 * kOfficerLookSteps).y > 0.0F);

    // Past the car, the way is free, and they forget that end.
    scene.view.position = {5.0F, 5.0F};
    scene.view.orders.place = {10.0F, 5.0F};
    scene.step();
    CHECK_FALSE(scene.officer.carTurn.has_value());
}

TEST_CASE("an officer who reached the corner of a car goes on at once") {
    Scene scene;
    scene.cars = {carAt({0.0F, 0.0F})};
    scene.view.orders.place = {-1.4F, 1.5F};
    scene.officer.carTurn =
        Vec2{-kCarHalfSize.x - kCarTurnDistance, -kCarHalfSize.y - kCarTurnDistance};
    scene.officer.knowsWay = true;
    scene.officer.lookIn = kOfficerLookSteps; // their own look is far away
    // They are 4 cm from the corner. From just here, the way on is not free: it
    // comes 1 cm too close to the car.
    scene.view.position = {scene.officer.carTurn->x + 0.04F, scene.officer.carTurn->y};
    const Vec2 velocity = scene.step();
    CHECK(velocity.y > 0.9F * kOfficerRunSpeed); // north, along the end of the car
}

TEST_CASE("the same run around cars gives the same steps") {
    const std::vector<TurnedBox> cars{carAt({0.0F, 0.0F}), carAt({5.0F, -1.0F}, 1.0F)};
    const RunAroundCars first = runAroundCars(cars, {1.0F, -7.0F}, {1.0F, 1.4F}, 0.5F);
    const RunAroundCars second = runAroundCars(cars, {1.0F, -7.0F}, {1.0F, 1.4F}, 0.5F);
    CHECK(first.home);
    REQUIRE(first.places.size() == second.places.size());
    for (std::size_t i = 0; i < first.places.size(); ++i) {
        REQUIRE(first.places[i].x == second.places[i].x);
        REQUIRE(first.places[i].y == second.places[i].y);
    }
}

TEST_CASE("an officer runs up to the side of the car that the player sits in") {
    Scene scene;
    scene.cars = {carAt({10.0F, 0.0F}, std::numbers::pi_v<float> / 2.0F)};
    scene.view.orders.car = 7U; // the player stands still in it, at (10, 0)
    scene.run(60);
    CHECK(scene.view.position.x > 7.0F);
    CHECK(std::abs(scene.view.position.y) < 0.1F);
}

TEST_CASE("an officer searches behind a standing car") {
    Scene scene;
    scene.cars = {carAt({5.0F, 0.0F}, std::numbers::pi_v<float> / 2.0F)};
    scene.view.orders.phase = ChasePhase::Search;
    scene.view.orders.place = {6.4F, 0.0F};
    // There is no body here. So nothing but the officer keeps them off the car.
    for (int i = 0; i < 2 * 60; ++i) {
        scene.run(1);
        REQUIRE(distanceToBox(scene.view.position, scene.cars.front()) > 0.2F);
    }
    CHECK(scene.officer.searchSteps > 0);
}

TEST_CASE("a car on a crumb does not stop an officer") {
    Scene scene;
    SUBCASE("on the way to the player") {
        // A wall hides the player. The trail leads around its south end.
        scene.solids.addPolygon(
            wallOutline({.a = {6.0F, -3.0F}, .b = {6.0F, 30.0F}, .height = 1.0F}));
        for (const Vec2 crumb : {Vec2{4.0F, -4.0F}, Vec2{6.0F, -4.0F}, Vec2{8.0F, -4.0F}}) {
            scene.trail.add(crumb);
        }
        scene.cars = {carAt({4.0F, -4.0F}, std::numbers::pi_v<float> / 2.0F)};
        scene.officer.crumb = 0U;
        scene.officer.knowsWay = true;
        scene.view.seesPlayer = false;
        scene.step();
        CHECK(scene.officer.crumb == 1U);
    }
    SUBCASE("on the way back") {
        scene.officer.wayBack = {{0.0F, 0.0F}, {5.0F, 0.0F}};
        scene.view.position = {10.0F, 0.0F};
        scene.cars = {carAt({5.0F, 0.0F})};
        scene.view.orders = {};
        for (int i = 0; i < 2 * 60; ++i) {
            scene.run(1);
            REQUIRE(distanceToBox(scene.view.position, scene.cars.front()) > 0.2F);
        }
        CHECK(scene.officer.state == OfficerState::InCar);
    }
}

TEST_CASE("two officers who meet head-on get past each other") {
    // Each one runs back to a door behind the other.
    PhysicsWorld physics;
    const CollisionMap solids = openGround();
    const Trail trail;
    const std::array<Vec2, 2> starts{Vec2{0.0F, 0.0F}, Vec2{10.0F, 0.0F}};
    std::array<Officer, 2> officers;
    std::array<b2BodyId, 2> bodies{};
    for (std::size_t i = 0; i < 2; ++i) {
        officers.at(i) = officerAtDoor(starts.at(1 - i), 0.0F, i);
        bodies.at(i) = physics.addDynamicCircle(starts.at(i), kPedestrianRadius);
    }
    for (int step = 0; step < 5 * 60; ++step) {
        for (std::size_t i = 0; i < 2; ++i) {
            const OfficerView view{.position = physics.position(bodies.at(i)),
                                   .door = starts.at(1 - i)};
            // On the first step, their way back starts where they stand.
            physics.setVelocity(bodies.at(i), stepOfficer(officers.at(i), view, trail, solids, {}));
        }
        physics.step(kStep);
    }
    CHECK(officers[0].state == OfficerState::InCar);
    CHECK(officers[1].state == OfficerState::InCar);
}

TEST_CASE("an officer looks for the way anew after the way back, and after a knock") {
    Scene scene;
    // A wall hides the player. The trail comes from the west, and leads around
    // the wall's south end.
    scene.solids.addPolygon(wallOutline({.a = {6.0F, -3.0F}, .b = {6.0F, 30.0F}, .height = 1.0F}));
    for (const Vec2 crumb : {Vec2{-4.0F, -4.0F}, Vec2{-2.0F, -4.0F}, Vec2{0.0F, -4.0F},
                             Vec2{2.0F, -4.0F}, Vec2{4.0F, -4.0F}, Vec2{6.0F, -4.0F}}) {
        scene.trail.add(crumb);
    }
    scene.officer.crumb = 0U; // from long ago, and now far behind them
    scene.officer.knowsWay = true;
    SUBCASE("after the way back") {
        scene.officer.state = OfficerState::Return;
    }
    SUBCASE("after a knock") {
        scene.view.knocked = true;
        scene.step();
        scene.view.knocked = false;
        scene.step(static_cast<int>(std::lround((kDownSeconds + kGetUpSeconds) * 60.0F)));
    }
    scene.step(kOfficerLookSteps);
    REQUIRE(scene.officer.state == OfficerState::Chase);
    REQUIRE(scene.officer.crumb.has_value());
    CHECK(*scene.officer.crumb >= 4U);
}

TEST_CASE("an officer in a new state gets the full time before they count as stuck") {
    Scene scene;
    scene.view.position = {3.0F, 0.0F}; // the body never moves
    scene.step(kOfficerStuckSteps - 10);
    REQUIRE(scene.officer.state == OfficerState::Chase);
    scene.view.orders = {}; // the chase is over
    scene.step(kOfficerStuckSteps);
    CHECK(scene.officer.state == OfficerState::Return);
    CHECK_FALSE(scene.officer.gaveUp);
    scene.step();
    CHECK(scene.officer.gaveUp);
}

TEST_CASE("an officer catches a player who walks around two corners") {
    const ChaseResult result = chaseAroundCorners(kWalkSpeed);
    CHECK(result.caught);
    CHECK(result.playerStillMoved);
    CHECK_FALSE(result.wentBack);
}

TEST_CASE("a player who runs gets away, and the officer finds the way back to the car") {
    const ChaseResult result = chaseAroundCorners(kRunSpeed);
    CHECK_FALSE(result.caught);
    CHECK(result.wentBack);
    CHECK(result.end == OfficerState::InCar);
}

TEST_CASE("an officer finds the way back around the end of a garden wall") {
    // A garden wall is thinner than the distance between two crumbs. So the next
    // crumb can lie right behind the wall, and nobody can run straight to it.
    int starts = 0;
    int home = 0;
    for (const float aside : {0.5F, 0.6F, 0.7F, 0.8F}) {
        for (int i = 0; i < 25; ++i) {
            ++starts;
            home += comesHomeAroundWallEnd(aside, 0.05F * static_cast<float>(i)) ? 1 : 0;
        }
    }
    CHECK(home == starts);
}

TEST_CASE("an officer goes on to a crumb while the next one is behind a corner") {
    Scene scene;
    scene.solids.addPolygon(wallOutline({.a = {0.0F, 0.0F}, .b = {0.0F, 10.0F}, .height = 1.0F}));
    scene.view.orders = {};
    scene.view.door = Vec2{-0.6F, 3.0F};
    scene.officer.wayBack = {{-0.6F, 0.3F}, {0.0F, -0.5F}};
    scene.view.position = {0.35F, -0.3F}; // 0.4 m from the last crumb, east of the wall
    const Vec2 around = scene.step();
    CHECK(around.x < 0.0F);
    CHECK(around.y < 0.0F); // still to the crumb below the wall's end
    CHECK(scene.officer.wayBack.size() == 2U);

    scene.view.position = {-0.3F, -0.5F}; // the way to the next one is free
    CHECK(scene.step().y > 0.0F);
    CHECK(scene.officer.wayBack.size() == 1U);
}

TEST_CASE("the same chase gives the same steps") {
    const ChaseResult first = chaseAroundCorners(kRunSpeed);
    const ChaseResult second = chaseAroundCorners(kRunSpeed);
    REQUIRE(first.places.size() == second.places.size());
    for (std::size_t i = 0; i < first.places.size(); ++i) {
        REQUIRE(first.places[i].x == second.places[i].x);
        REQUIRE(first.places[i].y == second.places[i].y);
    }
}

TEST_CASE("an officer runs up to the player, stops next to them and faces them") {
    Scene scene;
    scene.officer.facing = 2.0F;
    CHECK(speedOf(scene.step(kOfficerLookSteps)) == doctest::Approx(kOfficerRunSpeed));
    scene.run(120);
    CHECK(scene.officer.state == OfficerState::Chase);
    CHECK(scene.view.position.x == doctest::Approx(9.0F).epsilon(0.02));
    CHECK(scene.officer.facing == doctest::Approx(0.0F));
    // Standing next to the player is not being stuck.
    CHECK(speedOf(scene.step(10 * kOfficerStuckSteps)) == 0.0F);
    CHECK(scene.officer.state == OfficerState::Chase);
}

TEST_CASE("an officer does not stop on the other side of a garden wall") {
    Scene scene;
    scene.solids.addPolygon(wallOutline({.a = {-5.0F, 0.0F}, .b = {5.0F, 0.0F}, .height = 1.0F}));
    // The player came around the east end of the wall.
    for (float x = 0.0F; x <= 6.0F; x += 0.5F) {
        scene.trail.add({x, 0.55F});
    }
    for (float x = 6.0F; x >= 0.0F; x -= 0.5F) {
        scene.trail.add({x, -0.55F});
    }
    scene.view.position = {0.0F, 0.45F};
    scene.view.orders.place = {0.0F, -0.5F}; // 0.95 m away, behind the wall
    scene.view.seesPlayer = false;
    CHECK(speedOf(scene.step(kOfficerLookSteps)) == doctest::Approx(kOfficerRunSpeed));
}

TEST_CASE("an officer who reached a crumb runs to the next one at once") {
    Scene scene;
    // The trail goes east, and then north around the end of a wall.
    scene.solids.addPolygon(wallOutline({.a = {-9.0F, 2.0F}, .b = {4.0F, 2.0F}, .height = 1.0F}));
    for (float x = 0.0F; x <= 5.0F; x += 1.0F) {
        scene.trail.add({x, 0.0F});
    }
    for (float y = 1.0F; y <= 6.0F; y += 1.0F) {
        scene.trail.add({5.0F, y});
    }
    scene.view.orders.place = {0.0F, 6.0F};
    scene.view.seesPlayer = false;
    scene.officer.crumb = 5U; // the corner at (5, 0)
    scene.officer.knowsWay = true;
    scene.officer.lookIn = kOfficerLookSteps; // their own look is far away
    scene.view.position = {4.6F, 0.0F};
    CHECK(scene.step().y > 0.0F); // to (5, 1), and not on to (5, 0)
    CHECK(scene.officer.crumb == 6U);
}

TEST_CASE("each officer looks for the way in another step") {
    std::vector<int> firstSteps;
    for (std::size_t number = 0; number < kOfficerLookSteps; ++number) {
        Scene scene;
        scene.officer = officerAtDoor({0.0F, 0.0F}, 0.0F, number);
        int steps = 1;
        while (speedOf(scene.step()) == 0.0F && steps < 100) {
            ++steps;
        }
        CHECK(steps <= kOfficerLookSteps);
        CHECK(std::ranges::find(firstSteps, steps) == firstSteps.end());
        firstSteps.push_back(steps);
    }
}

TEST_CASE("an officer aims only when they may shoot, in view and at the right distance") {
    Scene scene;
    scene.view.orders.aim = {0.0F, 10.0F}; // north: not where the player is now
    scene.step();
    CHECK(scene.officer.state == OfficerState::Chase); // level 1

    scene.view.orders.mayShoot = true;
    CHECK(speedOf(scene.step(60)) == 0.0F);
    CHECK(scene.officer.state == OfficerState::Aim);
    CHECK(scene.officer.facing == doctest::Approx(std::numbers::pi_v<float> / 2.0F));
    // Aiming is standing on purpose, so nobody gets stuck.
    scene.step(2 * kOfficerStuckSteps);
    CHECK(scene.officer.state == OfficerState::Aim);

    SUBCASE("a wall hides the player") {
        scene.view.seesPlayer = false;
    }
    SUBCASE("they may not shoot any more") {
        scene.view.orders.mayShoot = false;
    }
    SUBCASE("the player is so close that they go for the arrest") {
        scene.view.orders.place = {kOfficerNoAimDistance, 0.0F};
    }
    SUBCASE("the player is out of reach") {
        scene.view.orders.place = {kOfficerShootReach + 0.1F, 0.0F};
        scene.step();
        CHECK(scene.officer.state == OfficerState::Chase);
        // They come closer before they aim again.
        scene.view.orders.place = {kOfficerAimStart + 0.1F, 0.0F};
        scene.step();
        CHECK(scene.officer.state == OfficerState::Chase);
        scene.view.orders.place = {kOfficerAimStart, 0.0F};
        scene.step();
        CHECK(scene.officer.state == OfficerState::Aim);
        return;
    }
    scene.step();
    CHECK(scene.officer.state == OfficerState::Chase);
}

TEST_CASE("an officer searches the last seen place, looks around once, and goes back") {
    Scene scene;
    scene.view.orders.phase = ChasePhase::Search;
    scene.view.orders.velocity = {};
    scene.run(90);
    CHECK(scene.officer.state == OfficerState::Search);
    CHECK(distanceBetween(scene.view.position, scene.view.orders.place) <= kOfficerStopDistance);
    CHECK(scene.officer.searchSteps > 0);

    // In a quarter of the time, they turn by a quarter of a circle.
    const float before = scene.officer.facing;
    scene.step(kOfficerSearchSteps / 4);
    CHECK(std::remainder(scene.officer.facing - before, 2.0F * std::numbers::pi_v<float>) ==
          doctest::Approx(std::numbers::pi_v<float> / 2.0F));

    SUBCASE("the full time") {
        const int left = kOfficerSearchSteps - scene.officer.searchSteps;
        scene.step(left - 1);
        CHECK(scene.officer.state == OfficerState::Search);
        scene.step();
        CHECK(scene.officer.state == OfficerState::Return);
        scene.run(120); // the search still goes on, but not for this officer
        CHECK(scene.officer.state == OfficerState::InCar);
    }
    SUBCASE("a new place starts the time again") {
        scene.view.orders.place.x -= 0.1F;
        scene.step();
        CHECK(scene.officer.searchSteps == 1);
    }
    SUBCASE("the police see the player again") {
        scene.view.orders.phase = ChasePhase::Chase;
        scene.view.orders.place = {20.0F, 0.0F};
        scene.step();
        CHECK(scene.officer.state == OfficerState::Chase);
    }
}

TEST_CASE("a second search at the same place takes the full time again") {
    Scene scene;
    scene.view.position = {9.5F, 0.0F}; // next to the place
    scene.view.orders.phase = ChasePhase::Search;
    scene.step(kOfficerSearchSteps - 1);
    scene.view.orders.phase = ChasePhase::Chase; // the police see the player for a moment
    scene.step();
    scene.view.orders.phase = ChasePhase::Search;
    scene.step(kOfficerSearchSteps - 1);
    CHECK(scene.officer.state == OfficerState::Search);
    scene.step();
    CHECK(scene.officer.state == OfficerState::Return);
}

TEST_CASE("an officer searches behind a garden wall, and not in front of it") {
    Scene scene;
    scene.solids.addPolygon(wallOutline({.a = {-5.0F, 0.0F}, .b = {5.0F, 0.0F}, .height = 1.0F}));
    // The player went around the east end of the wall, and was last seen behind it.
    for (float x = 0.0F; x < 6.0F; x += 1.0F) {
        scene.trail.add({x, 0.5F});
    }
    for (float x = 6.0F; x >= 0.0F; x -= 1.0F) {
        scene.trail.add({x, -0.5F});
    }
    scene.view.position = {0.0F, 0.45F}; // 0.95 m from the place, but in front of the wall
    scene.view.orders.phase = ChasePhase::Search;
    scene.view.orders.place = {0.0F, -0.5F};
    scene.view.seesPlayer = false;
    scene.run(1);
    CHECK(scene.officer.searchSteps == 0);
    // There is no body here, so nothing would stop them at the wall. They have to
    // go around its end on their own.
    float east = 0.0F;
    for (int i = 0; i < 2 * 60; ++i) {
        scene.run(1);
        east = std::max(east, scene.view.position.x);
    }
    CHECK(east > 5.0F);
    CHECK(scene.officer.state == OfficerState::Search);
    CHECK(scene.officer.searchSteps > 0);
    CHECK(scene.view.position.y < 0.0F);
}

TEST_CASE("in a search, an officer does not know whether they see the player") {
    Scene honest;
    honest.view.orders.phase = ChasePhase::Search;
    honest.view.seesPlayer = false;
    Scene other = honest;
    other.view.seesPlayer = true;
    for (int i = 0; i < 8 * 60; ++i) {
        honest.run(1);
        other.run(1);
        REQUIRE(honest.officer.state == other.officer.state);
        REQUIRE(honest.officer.facing == other.officer.facing);
        REQUIRE(honest.view.position.x == other.view.position.x);
        REQUIRE(honest.view.position.y == other.view.position.y);
    }
    CHECK(honest.officer.state == OfficerState::InCar); // searched, and came back
}

TEST_CASE("an officer goes back when the chase is over or hopeless") {
    Scene scene;
    scene.run(20); // away from the door
    REQUIRE(distanceBetween(scene.view.position, *scene.view.door) > kOfficerDoorReach);
    SUBCASE("the chase is over") {
        scene.view.orders = {};
        scene.step();
    }
    SUBCASE("the player is too far away") {
        scene.view.orders.place = {scene.view.position.x + kOfficerGiveUpDistance - 0.1F, 0.0F};
        scene.step();
        CHECK(scene.officer.state == OfficerState::Chase);
        scene.view.orders.place.x += 0.2F;
        scene.step();
    }
    SUBCASE("the player drives away") {
        scene.view.orders.car = 7U;
        scene.view.orders.velocity = {kOfficerGiveUpSpeed + 0.1F, 0.0F};
        scene.step(kOfficerGiveUpSteps - 1);
        CHECK(scene.officer.state == OfficerState::Chase);
        scene.view.orders.velocity = {}; // one slow step starts the count again
        scene.step();
        scene.view.orders.velocity = {kOfficerGiveUpSpeed + 0.1F, 0.0F};
        scene.step(kOfficerGiveUpSteps - 1);
        CHECK(scene.officer.state == OfficerState::Chase);
        scene.step();
    }
    CHECK(scene.officer.state == OfficerState::Return);
}

TEST_CASE("a player who runs fast on foot is not a driver") {
    Scene scene;
    scene.view.orders.velocity = {kRunSpeed, 0.0F};
    scene.step(2 * kOfficerGiveUpSteps);
    CHECK(scene.officer.state == OfficerState::Chase);
}

TEST_CASE("an officer on the way back chases again when they see the player") {
    Scene scene;
    scene.run(30);
    scene.view.orders.place = {60.0F, 0.0F};
    scene.view.seesPlayer = false;
    scene.step();
    REQUIRE(scene.officer.state == OfficerState::Return);

    // Only somebody else sees the player.
    scene.view.orders.place = {20.0F, 0.0F};
    scene.step();
    CHECK(scene.officer.state == OfficerState::Return);

    // They see the player, but in a car that is still too fast to stop.
    scene.view.seesPlayer = true;
    scene.view.orders.car = 7U;
    scene.view.orders.velocity = {kOfficerRejoinSpeed, 0.0F};
    scene.step();
    CHECK(scene.officer.state == OfficerState::Return);

    SUBCASE("the car slows down") {
        scene.view.orders.velocity = {kOfficerRejoinSpeed - 0.1F, 0.0F};
    }
    SUBCASE("the player gets out") {
        scene.view.orders.car.reset();
    }
    CHECK(speedOf(scene.step()) == doctest::Approx(kOfficerRunSpeed));
    CHECK(scene.officer.state == OfficerState::Chase);
}

TEST_CASE("an officer who gets nowhere goes back, and then stands still") {
    Scene scene;
    scene.view.position = {3.0F, 0.0F}; // the body never moves
    CHECK(speedOf(scene.step(kOfficerStuckSteps)) > 0.0F);
    CHECK(scene.officer.state == OfficerState::Chase);
    scene.step();
    CHECK(scene.officer.state == OfficerState::Return); // though the player is in view

    CHECK(speedOf(scene.step(kOfficerStuckSteps)) > 0.0F);
    CHECK_FALSE(scene.officer.gaveUp);
    scene.step();
    CHECK(scene.officer.gaveUp);
    for (int i = 0; i < 10 * kOfficerStuckSteps; ++i) {
        REQUIRE(speedOf(scene.step()) == 0.0F);
    }
    CHECK(scene.officer.state == OfficerState::Return);

    // The player leaves their view, and comes back somewhere else.
    scene.view.seesPlayer = false;
    scene.step();
    CHECK(scene.officer.state == OfficerState::Return);
    scene.view.seesPlayer = true;
    CHECK(speedOf(scene.step()) > 0.0F);
    CHECK(scene.officer.state == OfficerState::Chase);
    CHECK_FALSE(scene.officer.gaveUp);
}

TEST_CASE("an officer with no way through gives up, also if they slide along the obstacle") {
    // They step aside to the right and to the left before they give up. The two
    // steps together must not count as headway, or they would never stop.
    DeadEnd scene;
    OfficerState state = OfficerState::Chase;
    SUBCASE("in a chase, behind a row of cars") {
        scene = rowWithoutWayAround();
    }
    SUBCASE("on the way back, behind a row of cars") {
        scene = rowWithoutWayAround();
        state = OfficerState::Return;
    }
    SUBCASE("on the way back, behind a long garden wall") {
        scene.goal = {0.0F, 1.0F};
        scene.solids.addPolygon(
            wallOutline({.a = {-60.0F, 0.0F}, .b = {60.0F, 0.0F}, .height = 1.0F}));
        state = OfficerState::Return;
    }
    for (float x = -9.0F; x <= 9.0F; x += 1.5F) {
        for (const float y : {-3.5F, -6.0F}) {
            CAPTURE(x);
            CAPTURE(y);
            const std::optional<float> seconds = secondsUntilGivingUp(scene, {x, y}, state);
            REQUIRE(seconds.has_value());
            CHECK(*seconds < 10.0F);
        }
    }
}

TEST_CASE("an officer who knows no way counts as stuck") {
    Scene scene;
    scene.solids.addPolygon(wallOutline({.a = {5.0F, -50.0F}, .b = {5.0F, 50.0F}, .height = 1.0F}));
    scene.view.seesPlayer = false;
    for (int i = 0; i < kOfficerStuckSteps; ++i) {
        REQUIRE(speedOf(scene.step()) == 0.0F); // no run against the wall
    }
    CHECK(scene.officer.state == OfficerState::Chase);
    scene.step();
    CHECK(scene.officer.state == OfficerState::Return);
}

TEST_CASE("an officer goes back over their own crumbs, without the loops") {
    Scene scene;
    // East along y = 0, a loop to the north, and on to the east.
    for (const Vec2 place : {Vec2{5.0F, 0.0F}, Vec2{5.0F, 5.0F}, Vec2{0.0F, 5.0F}, Vec2{0.0F, 0.0F},
                             Vec2{8.0F, 0.0F}}) {
        while (distanceBetween(scene.view.position, place) > 0.1F) {
            const float distance = distanceBetween(scene.view.position, place);
            scene.view.position = lerp(scene.view.position, place, 0.1F / distance);
            scene.view.orders.place = {scene.view.position.x + 10.0F, scene.view.position.y};
            scene.step();
        }
    }
    CHECK(scene.officer.wayBack.size() <= 9U);
    scene.view.orders.phase = ChasePhase::None;
    float north = 0.0F;
    for (int i = 0; i < 90 && scene.officer.state != OfficerState::InCar; ++i) {
        scene.run(1);
        north = std::max(north, scene.view.position.y);
    }
    CHECK(scene.officer.state == OfficerState::InCar);
    CHECK(distanceBetween(scene.view.position, *scene.view.door) <= kOfficerDoorReach);
    CHECK(north < 0.5F);
}

TEST_CASE("an officer does not get into the car through a garden wall") {
    Scene scene;
    scene.solids.addPolygon(wallOutline({.a = {-5.0F, 0.5F}, .b = {5.0F, 0.5F}, .height = 1.0F}));
    scene.view.position = {0.0F, 1.0F};
    scene.view.orders = {};
    CHECK(speedOf(scene.step()) > 0.0F);
    CHECK(scene.officer.state == OfficerState::Return);
    scene.view.position = {0.0F, -1.0F}; // on the car's side of it
    scene.step();
    CHECK(scene.officer.state == OfficerState::InCar);
}

TEST_CASE("the way back never gets longer than kMaxWayBack") {
    Scene scene;
    for (std::size_t i = 0; i < kMaxWayBack + 50; ++i) {
        scene.view.position.x = 1.1F * static_cast<float>(i);
        scene.view.orders.place = scene.view.position;
        scene.step();
    }
    CHECK(scene.officer.wayBack.size() == kMaxWayBack);
    CHECK(scene.officer.wayBack.back().x == doctest::Approx(scene.view.position.x));
}

TEST_CASE("without a car there is no way back") {
    Scene scene;
    scene.run(40);
    scene.view.door.reset();
    scene.view.orders = {};
    CHECK(speedOf(scene.step(3 * kOfficerStuckSteps)) == 0.0F);
    CHECK(scene.officer.state == OfficerState::Return);
    CHECK_FALSE(scene.officer.gaveUp); // the car is what is missing

    // They can still chase.
    scene.view.orders = {.level = 1, .phase = ChasePhase::Chase, .place = {15.0F, 0.0F}};
    CHECK(speedOf(scene.step()) > 0.0F);
    CHECK(scene.officer.state == OfficerState::Chase);
}

TEST_CASE("a knocked officer lies as long as a pedestrian, and goes on") {
    Scene scene;
    scene.step(20);
    OfficerState after = OfficerState::Chase;
    SUBCASE("in a chase") {
    }
    SUBCASE("while they aim") {
        scene.view.orders.mayShoot = true;
        after = OfficerState::Aim;
    }
    SUBCASE("on the way back") {
        scene.view.position = {5.0F, 0.0F};
        scene.view.orders.phase = ChasePhase::Search;
        scene.officer.state = OfficerState::Return;
        after = OfficerState::Return;
    }
    scene.step();
    REQUIRE(scene.officer.state == after);

    scene.view.knocked = true;
    CHECK(speedOf(scene.step()) == 0.0F);
    scene.view.knocked = false;
    CHECK(scene.officer.state == OfficerState::Down);
    scene.step(30);
    CHECK(downAmount(scene.officer) == 1.0F);
    const int steps = static_cast<int>(std::lround((kDownSeconds + kGetUpSeconds) * 60.0F));
    CHECK(speedOf(scene.step(steps - 31)) == 0.0F);
    CHECK(scene.officer.state == OfficerState::Down);
    CHECK(downAmount(scene.officer) == doctest::Approx(0.0F));
    scene.step();
    CHECK(scene.officer.state == after);
    CHECK(downAmount(scene.officer) == 0.0F);
}

TEST_CASE("a knocked officer who had given up tries the way back again") {
    Scene scene;
    scene.view.position = {3.0F, 0.0F}; // the body never moves
    scene.view.orders = {};
    scene.step(kOfficerStuckSteps + 1);
    REQUIRE(scene.officer.gaveUp);
    scene.view.knocked = true;
    scene.step();
    scene.view.knocked = false;
    scene.step(static_cast<int>(std::lround((kDownSeconds + kGetUpSeconds) * 60.0F)));
    CHECK(scene.officer.state == OfficerState::Return);
    CHECK_FALSE(scene.officer.gaveUp);
    CHECK(speedOf(scene.step()) > 0.0F);
}

TEST_CASE("a second knock while getting up starts at the same height") {
    Scene scene;
    scene.view.knocked = true;
    scene.step();
    scene.view.knocked = false;
    scene.step(static_cast<int>(kDownSeconds * 60.0F) + 18); // half way up
    CHECK(downAmount(scene.officer) == doctest::Approx(0.5F).epsilon(0.1));
    scene.view.knocked = true;
    scene.step();
    CHECK(downAmount(scene.officer) == doctest::Approx(0.5F).epsilon(0.15));
    scene.view.knocked = false;
    scene.step(static_cast<int>(kDownSeconds * 60.0F) - 20);
    CHECK(downAmount(scene.officer) == 1.0F);
}

TEST_CASE("an officer in the car does nothing") {
    Scene scene;
    scene.officer = {};
    scene.view.knocked = true;
    CHECK(speedOf(scene.step(100)) == 0.0F);
    CHECK(scene.officer.state == OfficerState::InCar);
}

TEST_CASE("a value that is not finite gives standing still") {
    Scene scene;
    REQUIRE(speedOf(scene.step(20)) > 0.0F);
    const OfficerView good = scene.view;
    SUBCASE("position") {
        scene.view.position.x = kNaN;
    }
    SUBCASE("door") {
        scene.view.door = Vec2{0.0F, kNaN};
    }
    SUBCASE("place") {
        scene.view.orders.place.y = kNaN;
    }
    SUBCASE("velocity") {
        scene.view.orders.velocity.x = kNaN;
    }
    SUBCASE("aim") {
        scene.view.orders.aim.x = std::numeric_limits<float>::infinity();
    }
    CHECK(speedOf(scene.step(500)) == 0.0F);
    CHECK(scene.officer.state == OfficerState::Chase);
    scene.view = good;
    CHECK(speedOf(scene.step()) > 0.0F);
}
