#include "core/collision_map.hpp"
#include "core/map/garden_wall.hpp"
#include "core/map/walls_and_lamps.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/police/sight.hpp"
#include "core/police/trail.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kStep = 1.0F / 60.0F;
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kOfficerSpeed = 8.5F; // the plan's speed (#400)

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

CollisionMap openGround() {
    return {{-100.0F, -100.0F}, {100.0F, 100.0F}};
}

void addBox(CollisionMap& solids, Vec2 min, Vec2 max) {
    solids.addPolygon(std::vector<Vec2>{min, {max.x, min.y}, max, {min.x, max.y}});
}

// A trail with crumbs at x = first, first + 1 and so on, up to last, on y = 0.
Trail straightTrail(int first, int last) {
    Trail trail;
    for (int x = first; x <= last; ++x) {
        trail.add({static_cast<float>(x), 0.0F});
    }
    return trail;
}

void checkPlace(std::optional<Vec2> place, Vec2 expected) {
    REQUIRE(place.has_value());
    CHECK(place->x == doctest::Approx(expected.x));
    CHECK(place->y == doctest::Approx(expected.y));
}

struct ChaseResult {
    bool caught = false;
    int stepsOnCrumbs = 0; // steps in which the officer ran to a crumb
};

// The player walks along `way` and stops at its end. An officer starts at the
// same place, once the player is `lead` meters on. The officer is a real Box2D
// body, so walls stop it. It asks for its way every `everySteps` steps.
ChaseResult chase(const CollisionMap& solids, std::span<const Vec2> way, float lead,
                  int everySteps) {
    PhysicsWorld physics;
    addCityColliders(physics, solids);
    const b2BodyId officer = physics.addDynamicCircle(way[0], kPedestrianRadius);
    REQUIRE(physics.setSafetyFactor(officer, kPlayerSafetyFactor));

    Trail trail;
    std::optional<std::uint64_t> crumb;
    ChaseResult result;
    Vec2 player = way[0];
    Vec2 goal = way[0];
    std::size_t corner = 1;
    float walked = 0.0F;
    for (int i = 0; i < 60 * 60 && !result.caught; ++i) {
        if (corner < way.size()) {
            const float left = distanceBetween(player, way[corner]);
            const float stride = std::min(kWalkSpeed * kStep, left);
            player = left > stride ? lerp(player, way[corner], stride / left) : way[corner];
            corner += left > stride ? 0 : 1;
            walked += stride;
        }
        // The way must be one that the player can really walk.
        REQUIRE_FALSE(solids.overlaps(player, kPlayerRadius));
        trail.add(player);
        if (walked < lead) {
            continue;
        }

        const Vec2 from = physics.position(officer);
        if (i % everySteps == 0) {
            const std::optional<Vec2> next = nextOnTrail(trail, solids, from, player, crumb);
            REQUIRE(next.has_value());
            goal = *next;
        }
        result.stepsOnCrumbs += crumb ? 1 : 0;
        const float distance = distanceBetween(from, goal);
        const float speed = std::min(kOfficerSpeed, distance / kStep);
        physics.setVelocity(officer, distance > 0.0F ? Vec2{(goal.x - from.x) / distance * speed,
                                                            (goal.y - from.y) / distance * speed}
                                                     : Vec2{});
        physics.step(kStep);
        const Vec2 now = physics.position(officer);
        result.caught = distanceBetween(now, player) < 1.0F && canSee(solids, now, player, 1.0F);
    }
    return result;
}

} // namespace

TEST_CASE("the player drops a crumb for each meter") {
    Trail trail;
    CHECK_FALSE(trail.newest().has_value());
    CHECK_FALSE(trail.at(0).has_value());

    trail.add({0.0F, 0.0F});
    trail.add({0.99F, 0.0F}); // too close to the last one
    CHECK(trail.newest() == 0U);
    trail.add({1.0F, 0.0F});
    trail.add({kNaN, 0.0F});
    CHECK(trail.newest() == 1U);
    checkPlace(trail.at(0), {0.0F, 0.0F});
    checkPlace(trail.at(1), {1.0F, 0.0F});
    CHECK_FALSE(trail.at(2).has_value());

    // 14 m/s is the player's run: 0.23 m in each step. So the crumbs of a
    // runner are at most 1.23 m apart.
    for (float x = 1.0F; x < 50.0F; x += kRunSpeed * kStep) {
        trail.add({x, 0.0F});
    }
    REQUIRE(trail.newest().has_value());
    CHECK(*trail.newest() > 39U);
    CHECK(*trail.newest() < 50U);
}

TEST_CASE("a full trail drops its oldest crumb") {
    const int last = static_cast<int>(kMaxCrumbs) + 1;
    const Trail trail = straightTrail(0, last); // two more than there is room for
    CHECK(trail.newest() == static_cast<std::uint64_t>(last));
    CHECK_FALSE(trail.at(0).has_value());
    CHECK_FALSE(trail.at(1).has_value());
    for (int number = 2; number <= last; ++number) {
        checkPlace(trail.at(static_cast<std::uint64_t>(number)),
                   {static_cast<float>(number), 0.0F});
    }
    CHECK_FALSE(trail.at(static_cast<std::uint64_t>(last) + 1).has_value());
}

TEST_CASE("a jump starts a new trail with new numbers") {
    Trail trail = straightTrail(0, 5);
    SUBCASE("3 m is no jump") {
        trail.add({8.0F, 0.0F});
        CHECK(trail.newest() == 6U);
        CHECK(trail.at(0).has_value());
    }
    SUBCASE("more than 3 m is one") {
        trail.add({8.1F, 0.0F});
        REQUIRE(trail.newest().has_value());
        checkPlace(trail.at(*trail.newest()), {8.1F, 0.0F});
        // Crumb 6 would have been the next one of the old trail.
        for (std::uint64_t number = 0; number <= 6; ++number) {
            CHECK_FALSE(trail.at(number).has_value());
        }
    }
    SUBCASE("clear() forgets every crumb") {
        trail.clear();
        CHECK_FALSE(trail.newest().has_value());
        CHECK_FALSE(trail.at(5).has_value());
        trail.add({5.0F, 0.0F});
        CHECK_FALSE(trail.at(5).has_value());
        CHECK_FALSE(trail.at(6).has_value());
        CHECK(trail.newest().has_value());
    }
}

TEST_CASE("an officer with a free way runs straight") {
    CollisionMap solids = openGround();
    const Trail trail = straightTrail(0, 5);
    std::optional<std::uint64_t> crumb = 3U;
    checkPlace(nextOnTrail(trail, solids, {0.0F, 5.0F}, {30.0F, 5.0F}, crumb), {30.0F, 5.0F});
    CHECK_FALSE(crumb.has_value()); // the crumb is of no use any more

    // Sliding along a wall is free: the body touches it, and sinks 5 mm in.
    addBox(solids, {0.0F, 10.0F}, {30.0F, 20.0F});
    const float y = 10.0F - kPedestrianRadius + 0.005F;
    CHECK(solids.overlaps({5.0F, y}, kPedestrianRadius));
    checkPlace(nextOnTrail(trail, solids, {2.0F, y}, {28.0F, y}, crumb), {28.0F, y});

    // A gap that the eye looks through can be too narrow to run through.
    addBox(solids, {10.0F, -20.0F}, {11.0F, 9.5F});
    CHECK(canSee(solids, {0.0F, 9.75F}, {30.0F, 9.75F}, 50.0F));
    crumb.reset();
    CHECK_FALSE(nextOnTrail(Trail{}, solids, {0.0F, 9.75F}, {30.0F, 9.75F}, crumb).has_value());
}

TEST_CASE("an officer keeps their crumb until they reach it") {
    CollisionMap solids = openGround();
    addBox(solids, {12.0F, 2.0F}, {15.0F, 8.0F}); // hides the player from y = 0
    const Vec2 player{20.0F, 10.0F};
    Trail trail = straightTrail(0, 10);
    std::optional<std::uint64_t> crumb;

    // Without a crumb: the newest one.
    checkPlace(nextOnTrail(trail, solids, {0.0F, 0.0F}, player, crumb), {10.0F, 0.0F});
    CHECK(crumb == 10U);

    // Crumb 10 has a free strip here too, but the officer runs to crumb 3.
    crumb = 3U;
    for (const float x : {0.0F, 1.0F, 2.0F, 2.4F}) {
        checkPlace(nextOnTrail(trail, solids, {x, 0.0F}, player, crumb), {3.0F, 0.0F});
        CHECK(crumb == 3U);
    }
    checkPlace(nextOnTrail(trail, solids, {2.6F, 0.0F}, player, crumb), {4.0F, 0.0F});
    CHECK(crumb == 4U);

    // After the newest crumb comes the player. The officer does not turn back
    // to crumb 10, and follows as soon as there is a crumb 11.
    crumb = 10U;
    checkPlace(nextOnTrail(trail, solids, {9.8F, 0.0F}, player, crumb), player);
    checkPlace(nextOnTrail(trail, solids, {10.4F, 0.6F}, player, crumb), player);
    trail.add({11.0F, 0.0F});
    checkPlace(nextOnTrail(trail, solids, {10.4F, 0.6F}, player, crumb), {11.0F, 0.0F});
}

TEST_CASE("an officer whose crumb is gone takes another one") {
    CollisionMap solids = openGround();
    addBox(solids, {12.0F, 2.0F}, {15.0F, 8.0F});
    const Vec2 player{20.0F, 10.0F};
    std::optional<std::uint64_t> crumb;

    // The slot of crumb 2 holds crumb 130 now.
    const Trail full = straightTrail(-120, 10); // crumbs 0 to 130
    crumb = 2U;
    checkPlace(nextOnTrail(full, solids, {0.0F, 0.0F}, player, crumb), {10.0F, 0.0F});
    CHECK(crumb == 130U);

    // A new trail far away. The officer waited for the next crumb of the old
    // one, and must not take the new trail's first crumb for it.
    Trail trail = straightTrail(0, 10);
    crumb = 11U;
    trail.add({60.0F, -60.0F});
    checkPlace(nextOnTrail(trail, solids, {10.4F, 0.0F}, player, crumb), {60.0F, -60.0F});
    CHECK(crumb == trail.newest());
}

TEST_CASE("an officer far behind starts at the closest crumb") {
    // The player went 30 m east, and then 20 m north behind a long building.
    CollisionMap solids = openGround();
    addBox(solids, {0.0F, 1.0F}, {29.0F, 40.0F});
    Trail trail = straightTrail(0, 30);
    for (int y = 1; y <= 20; ++y) {
        trail.add({30.0F, static_cast<float>(y)});
    }
    const Vec2 player{30.0F, 20.5F};
    std::optional<std::uint64_t> crumb;
    // None of the newest crumbs is in view from here, but crumb 5 is.
    checkPlace(nextOnTrail(trail, solids, {5.1F, -2.0F}, player, crumb), {5.0F, 0.0F});
    CHECK(crumb == 5U);

    // On the other side of the building, the trail is no help.
    crumb.reset();
    CHECK_FALSE(nextOnTrail(trail, solids, {5.0F, 42.0F}, player, crumb).has_value());
    CHECK_FALSE(crumb.has_value());
}

TEST_CASE("without a trail or with a broken place there is no way") {
    CollisionMap solids = openGround();
    addBox(solids, {4.0F, -5.0F}, {6.0F, 5.0F});
    std::optional<std::uint64_t> crumb;
    CHECK_FALSE(nextOnTrail(Trail{}, solids, {0.0F, 0.0F}, {10.0F, 0.0F}, crumb).has_value());

    const Trail trail = straightTrail(0, 3);
    CHECK_FALSE(nextOnTrail(trail, solids, {kNaN, 0.0F}, {10.0F, 0.0F}, crumb).has_value());
    CHECK_FALSE(nextOnTrail(trail, solids, {0.0F, 0.0F}, {10.0F, kNaN}, crumb).has_value());
}

TEST_CASE("the trail leads an officer around corners and through a gate") {
    CollisionMap solids = openGround();
    std::vector<Vec2> way;
    SUBCASE("around a building") {
        addBox(solids, {0.0F, 0.0F}, {20.0F, 20.0F});
        // Close along the walls, then to the far side.
        way = {{-1.0F, -0.5F}, {20.5F, -0.5F}, {20.5F, 20.5F}, {5.0F, 20.5F}};
    }
    SUBCASE("through a gate in a garden wall, and back along its other side") {
        // The gate is 1.2 m wide, from x = 0 to x = 1.2.
        solids.addPolygon(wallOutline({.a = {-20.0F, 0.0F}, .b = {0.0F, 0.0F}, .height = 1.0F}));
        solids.addPolygon(wallOutline({.a = {1.2F, 0.0F}, .b = {20.0F, 0.0F}, .height = 1.0F}));
        way = {{-15.0F, 0.7F}, {0.5F, 0.7F}, {0.5F, -0.7F}, {-15.0F, -0.7F}};
    }
    // An officer may look for the way on every step, or only on some steps.
    for (const int everySteps : {1, 10}) {
        for (const float lead : {10.0F, 15.0F, 30.0F}) {
            CAPTURE(everySteps);
            CAPTURE(lead);
            const ChaseResult result = chase(solids, way, lead, everySteps);
            CHECK(result.caught);
            CHECK(result.stepsOnCrumbs > 0);
        }
    }
}
