#include "core/police/crime.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

using namespace haganav::core;

namespace {

using Ids = std::vector<std::uint32_t>;

Crime crimeOf(CrimeKind kind, std::uint64_t tick = 0) {
    return {.kind = kind, .at = {}, .car = std::nullopt, .tick = tick};
}

// Runs `count` steps and returns how many calls landed in them.
std::size_t runSteps(Calls& calls, int count) {
    std::size_t landed = 0;
    for (int i = 0; i < count; ++i) {
        landed += calls.step().size();
    }
    return landed;
}

} // namespace

TEST_CASE("each crime has the points, the reporter and the repeat time of the plan") {
    struct Row {
        CrimeKind kind;
        int points;
        KnownBy known;
        int repeatSteps;
    };
    constexpr std::array<Row, 7> kPlan{{
        {CrimeKind::Shooting, 10, KnownBy::PoliceOrCaller, 300},
        {CrimeKind::HitCar, 5, KnownBy::PoliceOrCaller, 120},
        {CrimeKind::HurtPerson, 15, KnownBy::PoliceOrCaller, 0},
        {CrimeKind::KillPerson, 30, KnownBy::PoliceOrCaller, 0},
        {CrimeKind::StealCar, 10, KnownBy::PoliceOnly, 0},
        {CrimeKind::HurtOfficer, 40, KnownBy::Always, 0},
        {CrimeKind::KillOfficer, 120, KnownBy::Always, 0},
    }};
    CHECK(kCrimeKindCount == kPlan.size());
    for (const Row& row : kPlan) {
        CAPTURE(static_cast<int>(row.kind));
        const CrimeRule rule = ruleOf(row.kind);
        CHECK(rule.points == row.points);
        CHECK(rule.known == row.known);
        CHECK(rule.repeatSteps == row.repeatSteps);
    }
}

TEST_CASE("a shot counts again after 5 s, and a hit car after 2 s") {
    RepeatTimes repeats;
    CHECK(repeats.counts(CrimeKind::Shooting, 0));
    repeats.note(CrimeKind::Shooting, 1000);
    CHECK_FALSE(repeats.counts(CrimeKind::Shooting, 1000));
    CHECK_FALSE(repeats.counts(CrimeKind::Shooting, 1299));
    CHECK(repeats.counts(CrimeKind::Shooting, 1300));

    CHECK(repeats.counts(CrimeKind::HitCar, 1000)); // each kind has its own time
    repeats.note(CrimeKind::HitCar, 1000);
    CHECK_FALSE(repeats.counts(CrimeKind::HitCar, 1119));
    CHECK(repeats.counts(CrimeKind::HitCar, 1120));
}

TEST_CASE("a new note starts the repeat time again") {
    RepeatTimes repeats;
    repeats.note(CrimeKind::Shooting, 0); // step 0 is a real step, not "never"
    CHECK_FALSE(repeats.counts(CrimeKind::Shooting, 299));
    repeats.note(CrimeKind::Shooting, 300);
    CHECK_FALSE(repeats.counts(CrimeKind::Shooting, 599));
    CHECK(repeats.counts(CrimeKind::Shooting, 600));
}

TEST_CASE("a shot that nobody saw does not start the repeat time") {
    RepeatTimes repeats;
    // Nobody saw the shot in step 100. So the world asks, but does not note it.
    CHECK(repeats.counts(CrimeKind::Shooting, 100));
    // The next shot is in front of people. It must count.
    CHECK(repeats.counts(CrimeKind::Shooting, 106));
    repeats.note(CrimeKind::Shooting, 106);
    CHECK_FALSE(repeats.counts(CrimeKind::Shooting, 112));
}

TEST_CASE("crimes without a repeat time always count, even twice in one step") {
    RepeatTimes repeats;
    for (const CrimeKind kind : {CrimeKind::HurtPerson, CrimeKind::KillPerson, CrimeKind::StealCar,
                                 CrimeKind::HurtOfficer, CrimeKind::KillOfficer}) {
        CAPTURE(static_cast<int>(kind));
        repeats.note(kind, 50);
        CHECK(repeats.counts(kind, 50));
    }
}

TEST_CASE("the three closest witnesses call, closest first") {
    const std::vector<Witness> witnesses{{1, 20.0F}, {2, 5.0F}, {3, 29.0F}, {4, 12.0F}, {5, 8.0F}};
    CHECK(closestWitnesses(witnesses) == Ids{2, 5, 4});
}

TEST_CASE("fewer than three witnesses all call") {
    CHECK(closestWitnesses({}).empty());
    const std::vector<Witness> two{{7, 9.0F}, {8, 3.0F}};
    CHECK(closestWitnesses(two) == Ids{8, 7});
}

TEST_CASE("with equal distances, the first in the list wins") {
    const std::vector<Witness> same{{9, 4.0F}, {3, 4.0F}, {7, 4.0F}, {1, 4.0F}};
    CHECK(closestWitnesses(same) == Ids{9, 3, 7});
    // A closer one at the end pushes out the last of the equal ones.
    const std::vector<Witness> closerLast{{9, 4.0F}, {3, 4.0F}, {7, 4.0F}, {1, 2.0F}};
    CHECK(closestWitnesses(closerLast) == Ids{1, 9, 3});
}

TEST_CASE("a call lands on step 240, not before, and only once") {
    Calls calls;
    const Crime crime{
        .kind = CrimeKind::KillPerson, .at = {3.0F, -4.0F}, .car = std::size_t{6}, .tick = 77};
    calls.add(crime, Ids{1});
    REQUIRE(calls.all().size() == 1);
    CHECK(runSteps(calls, 239) == 0);
    CHECK(calls.all().size() == 1);

    const std::vector<Crime> landed = calls.step();
    REQUIRE(landed.size() == 1);
    // The crime is the same as before the call. Its tick still says when it
    // happened, not when the police heard of it.
    CHECK(landed[0].kind == CrimeKind::KillPerson);
    CHECK(landed[0].at.x == 3.0F);
    CHECK(landed[0].at.y == -4.0F);
    CHECK(landed[0].car == std::size_t{6});
    CHECK(landed[0].tick == 77);

    CHECK(calls.all().empty());
    CHECK(runSteps(calls, 300) == 0);
    CHECK(calls.stopped() == 0);
}

TEST_CASE("each call has its own time, and the oldest lands first") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting, 1), Ids{1});
    calls.add(crimeOf(CrimeKind::KillPerson, 2), Ids{2});
    CHECK(runSteps(calls, 10) == 0);
    calls.add(crimeOf(CrimeKind::HitCar, 3), Ids{3});
    CHECK(runSteps(calls, 229) == 0);

    const std::vector<Crime> landed = calls.step();
    REQUIRE(landed.size() == 2);
    CHECK(landed[0].tick == 1);
    CHECK(landed[1].tick == 2);
    CHECK(runSteps(calls, 9) == 0);
    CHECK(runSteps(calls, 1) == 1);
}

TEST_CASE("one dead caller of three does not stop the call") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{1, 2, 3});
    calls.personDied(2);
    REQUIRE(calls.all().size() == 1);
    CHECK(calls.all()[0].callers == Ids{1, 3});
    CHECK(calls.stopped() == 0);
    CHECK(runSteps(calls, 240) == 1);
}

TEST_CASE("a call is lost when all its callers are dead") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{1, 2, 3});
    calls.personDied(1);
    calls.personDied(3);
    CHECK(calls.stopped() == 0);
    calls.personDied(2);
    CHECK(calls.all().empty());
    CHECK(calls.stopped() == 1);
    calls.personDied(2); // nothing is left to stop
    CHECK(calls.stopped() == 1);
    CHECK(runSteps(calls, 300) == 0);
}

TEST_CASE("the last caller dies in the step in which the call would land") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{1});
    CHECK(runSteps(calls, 239) == 0);
    calls.personDied(1); // the world removes the dead before it runs the calls
    CHECK(calls.step().empty());
    CHECK(calls.stopped() == 1);
}

TEST_CASE("one death can stop more than one call, but not the calls of others") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{4});
    calls.add(crimeOf(CrimeKind::HurtPerson), Ids{4});
    calls.add(crimeOf(CrimeKind::KillPerson), Ids{4, 5});
    calls.personDied(9); // not a caller
    CHECK(calls.all().size() == 3);
    calls.personDied(4);
    CHECK(calls.stopped() == 2);
    REQUIRE(calls.all().size() == 1);
    CHECK(calls.all()[0].crime.kind == CrimeKind::KillPerson);
    CHECK(calls.all()[0].callers == Ids{5});
}

TEST_CASE("at most 32 calls wait, and a counter tells of the others") {
    Calls calls;
    for (std::uint64_t i = 0; i < 33; ++i) {
        calls.add(crimeOf(CrimeKind::KillPerson, i), Ids{1});
    }
    CHECK(calls.all().size() == 32);
    CHECK(calls.refused() == 1);
    CHECK(calls.stopped() == 0);
    // The new one is refused. The old ones keep waiting.
    CHECK(calls.all().front().crime.tick == 0);
    CHECK(calls.all().back().crime.tick == 31);

    CHECK(runSteps(calls, 240) == 32);
    calls.add(crimeOf(CrimeKind::KillPerson), Ids{1}); // there is room again
    CHECK(calls.all().size() == 1);
    CHECK(calls.refused() == 1);
}

TEST_CASE("a call has one to three callers") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), {});
    CHECK(calls.all().empty()); // nobody saw it, so nobody calls
    CHECK(calls.refused() == 0);
    calls.add(crimeOf(CrimeKind::Shooting), Ids{5, 6, 7, 8});
    REQUIRE(calls.all().size() == 1);
    CHECK(calls.all()[0].callers == Ids{5, 6, 7});
}

TEST_CASE("dropping a kind removes only the calls about it") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{1});
    calls.add(crimeOf(CrimeKind::KillPerson), Ids{2});
    calls.add(crimeOf(CrimeKind::Shooting), Ids{3});
    calls.drop(CrimeKind::Shooting);
    REQUIRE(calls.all().size() == 1);
    CHECK(calls.all()[0].crime.kind == CrimeKind::KillPerson);
    CHECK(calls.stopped() == 0); // nobody stopped them
    CHECK(runSteps(calls, 240) == 1);
}
