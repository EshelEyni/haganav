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
    Trail trail;
    Officer officer = officerAtDoor({0.0F, 0.0F}, 0.0F, 0);
    OfficerView view{.position = {0.0F, 0.0F},
                     .door = Vec2{0.0F, 0.0F},
                     .orders = {.level = 1, .phase = ChasePhase::Chase, .place = {10.0F, 0.0F}},
                     .seesPlayer = true};

    Vec2 step(int steps = 1) {
        Vec2 velocity;
        for (int i = 0; i < steps; ++i) {
            velocity = stepOfficer(officer, view, trail, solids);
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
        physics.setVelocity(body, stepOfficer(officer, view, trail, solids));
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
// officer is next to the player, the chase is over. Returns true if the officer gets back to the
// door. `start` moves the start, so the crumbs lie at other places around the end.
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
        physics.setVelocity(body, stepOfficer(officer, view, trail, solids));
        if (officer.state == OfficerState::InCar) {
            return over;
        }
        physics.step(kStep);
    }
    return false;
}

} // namespace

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
