#include "core/combat/fallen.hpp"
#include "core/people/walker.hpp"

#include <doctest/doctest.h>

#include <cstdint>
#include <limits>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kReach = 50.0F; // meters, how far the view goes in these tests

// A person whose `look` tells them apart from the others.
FallenPerson personAt(Vec2 position, std::uint32_t look = 0) {
    return {.position = position, .facing = 1.0F, .look = look};
}

} // namespace

TEST_CASE("a fallen person lies for 20 s, and then goes") {
    Fallen fallen;
    fallen.add(personAt({3.0F, 4.0F}, 7));
    REQUIRE(fallen.all().size() == 1);
    CHECK(fallen.all()[0].age == 0);
    for (int step = 1; step < kFallenSteps; ++step) {
        fallen.step({}, kReach);
        REQUIRE(fallen.all().size() == 1);
        REQUIRE(fallen.all()[0].age == step);
    }
    CHECK(fallen.all()[0].position.x == 3.0F);
    CHECK(fallen.all()[0].position.y == 4.0F);
    CHECK(fallen.all()[0].facing == 1.0F);
    CHECK(fallen.all()[0].look == 7);
    fallen.step({}, kReach);
    CHECK(fallen.all().empty());
}

TEST_CASE("a fallen person out of view goes at once, and the others stay") {
    Fallen fallen;
    fallen.add(personAt({100.0F, 0.0F}, 1));
    fallen.add(personAt({140.0F, 0.0F}, 2));
    fallen.add(personAt({std::numeric_limits<float>::quiet_NaN(), 0.0F}, 3));
    fallen.step({90.0F, 0.0F}, kReach); // 140 is exactly at the end of the view
    REQUIRE(fallen.all().size() == 2);
    fallen.step({89.0F, 0.0F}, kReach);
    REQUIRE(fallen.all().size() == 1);
    CHECK(fallen.all()[0].look == 1);
}

TEST_CASE("the list holds kMaxFallen people, and the oldest one makes room") {
    Fallen fallen;
    for (std::uint32_t look = 0; look < kMaxFallen + 3; ++look) {
        fallen.add(personAt({}, look));
    }
    REQUIRE(fallen.all().size() == kMaxFallen);
    CHECK(fallen.all().front().look == 3);
    CHECK(fallen.all().back().look == kMaxFallen + 2);
}

TEST_CASE("a dead person falls as fast as a knocked-down one, and stays down") {
    FallenPerson person;
    CHECK(downAmount(person) == 0.0F);
    // The same moment in the fall of a person who was knocked down.
    person.age = 6;
    const Walker knocked{.state = WalkerState::Down, .timer = 6.0F / static_cast<float>(kSimHz)};
    CHECK(downAmount(person) == doctest::Approx(downAmount(knocked)));
    CHECK(downAmount(person) < 0.5F);
    person.age = kFallenSteps - 1;
    CHECK(downAmount(person) == 1.0F);

    // Someone who dies on the ground, or on the way up or down, goes on from
    // there.
    CHECK(stepsFallen(0.0F) == 0);
    for (const float down : {0.2F, 0.6F, 1.0F}) {
        person.age = stepsFallen(down);
        CHECK(downAmount(person) == doctest::Approx(down));
    }
}

TEST_CASE("too many fallen people, or one outside the area, are reported") {
    const Vec2 low{-10.0F, -20.0F};
    const Vec2 high{10.0F, 20.0F};
    std::vector<FallenPerson> people(kMaxFallen, personAt({10.0F, -20.0F}));
    CHECK_FALSE(fallenProblem({}, low, high));
    CHECK_FALSE(fallenProblem(people, low, high));

    people.push_back(personAt({}));
    CHECK(fallenProblem(people, low, high) == "too many fallen people");

    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const Vec2 at : {Vec2{10.1F, 0.0F}, Vec2{-10.1F, 0.0F}, Vec2{0.0F, 20.1F},
                          Vec2{0.0F, -20.1F}, Vec2{nan, 0.0F}, Vec2{0.0F, nan}}) {
        CAPTURE(at.x);
        CAPTURE(at.y);
        CHECK(fallenProblem(std::vector{personAt({}), personAt(at)}, low, high) ==
              "a fallen person is outside the area or not finite");
    }
}
