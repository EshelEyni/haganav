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
    CHECK(calls.personDied(2).empty());
    REQUIRE(calls.all().size() == 1);
    CHECK(calls.all()[0].callers == Ids{1, 3});
    CHECK(calls.stopped() == 0);
    CHECK(runSteps(calls, 240) == 1);
}

TEST_CASE("a call is lost when all its callers are dead") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{1, 2, 3});
    CHECK(calls.personDied(1).empty());
    CHECK(calls.personDied(3).empty());
    CHECK(calls.stopped() == 0);
    CHECK(calls.personDied(2).size() == 1);
    CHECK(calls.all().empty());
    CHECK(calls.stopped() == 1);
    CHECK(calls.personDied(2).empty()); // nothing is left to stop
    CHECK(calls.stopped() == 1);
    CHECK(runSteps(calls, 300) == 0);
}

TEST_CASE("the last caller dies in the step in which the call would land") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{1});
    CHECK(runSteps(calls, 239) == 0);
    // The world removes the dead before it runs the calls.
    CHECK(calls.personDied(1).size() == 1);
    CHECK(calls.step().empty());
    CHECK(calls.stopped() == 1);
}

TEST_CASE("one death can stop more than one call, but not the calls of others") {
    Calls calls;
    calls.add(crimeOf(CrimeKind::Shooting), Ids{4});
    calls.add(crimeOf(CrimeKind::HurtPerson), Ids{4});
    calls.add(crimeOf(CrimeKind::KillPerson), Ids{4, 5});
    CHECK(calls.personDied(9).empty()); // not a caller
    CHECK(calls.all().size() == 3);
    const std::vector<Crime> lost = calls.personDied(4);
    REQUIRE(lost.size() == 2);
    CHECK(lost[0].kind == CrimeKind::Shooting);
    CHECK(lost[1].kind == CrimeKind::HurtPerson);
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
    CHECK(calls.drop(CrimeKind::Shooting) == 2);
    CHECK(calls.removed() == 2);
    CHECK(calls.drop(CrimeKind::Shooting) == 0);
    REQUIRE(calls.all().size() == 1);
    CHECK(calls.all()[0].crime.kind == CrimeKind::KillPerson);
    CHECK(calls.stopped() == 0); // nobody stopped them
    CHECK(runSteps(calls, 240) == 1);
}

TEST_CASE("clearing the calls keeps the counts") {
    Calls calls;
    for (std::uint64_t i = 0; i < 33; ++i) { // one more than there is room for
        calls.add(crimeOf(CrimeKind::KillPerson, i), i == 0 ? Ids{1} : Ids{2});
    }
    CHECK(calls.personDied(1).size() == 1);
    calls.clear();
    CHECK(calls.all().empty());
    CHECK(calls.refused() == 1);
    CHECK(calls.stopped() == 1);
    CHECK(calls.removed() == 31);
    CHECK(runSteps(calls, 240) == 0);
}

// --- What becomes of a crime ------------------------------------------------------------

namespace {

// What judgeCrime() needs, and a short way to call it.
struct Street {
    Calls calls;
    RepeatTimes repeats;
    std::vector<Witness> witnesses;

    CrimeFate judge(CrimeKind kind, std::uint64_t tick, bool policeSaw = false) {
        return judgeCrime(crimeOf(kind, tick), policeSaw, witnesses, calls, repeats);
    }

    // What World::removeDead() does for each dead person.
    void die(std::uint32_t id) {
        for (const Crime& lost : calls.personDied(id)) {
            repeats.forget(lost);
        }
    }
};

const std::vector<Witness> kFourPeople{{.id = 1, .distance = 9.0F},
                                       {.id = 2, .distance = 3.0F},
                                       {.id = 3, .distance = 5.0F},
                                       {.id = 4, .distance = 4.0F}};

} // namespace

TEST_CASE("the closest three people who saw a crime call the police") {
    Street street{.calls = {}, .repeats = {}, .witnesses = kFourPeople};
    CHECK(street.judge(CrimeKind::KillPerson, 7) == CrimeFate::Called);
    REQUIRE(street.calls.all().size() == 1);
    CHECK(street.calls.all()[0].callers == Ids{2, 4, 3});
    CHECK(street.calls.all()[0].crime.tick == 7);
}

TEST_CASE("a crime that nobody saw does not start the repeat time") {
    Street street;
    CHECK(street.judge(CrimeKind::Shooting, 0) == CrimeFate::Unseen);
    CHECK(street.calls.all().empty());
    street.witnesses = kFourPeople;
    CHECK(street.judge(CrimeKind::Shooting, 6) == CrimeFate::Called);
    CHECK(street.judge(CrimeKind::Shooting, 12) == CrimeFate::Repeated);
    CHECK(street.judge(CrimeKind::Shooting, 305) == CrimeFate::Repeated);
    CHECK(street.judge(CrimeKind::Shooting, 306) == CrimeFate::Called); // 5 s later
}

TEST_CASE("only the police care about a stolen car") {
    Street street{.calls = {}, .repeats = {}, .witnesses = kFourPeople};
    CHECK(street.judge(CrimeKind::StealCar, 0) == CrimeFate::Unseen);
    CHECK(street.calls.all().empty());
    CHECK(street.judge(CrimeKind::StealCar, 1, true) == CrimeFate::Seen);
}

TEST_CASE("the police always know when one of them is hurt or dies") {
    Street street;
    CHECK(street.judge(CrimeKind::HurtOfficer, 0) == CrimeFate::Seen);
    CHECK(street.judge(CrimeKind::KillOfficer, 0) == CrimeFate::Seen);
    CHECK(street.judge(CrimeKind::KillOfficer, 0) == CrimeFate::Seen); // each one counts
}

TEST_CASE("a burst in front of the police counts once") {
    Street street;
    CHECK(street.judge(CrimeKind::Shooting, 0, true) == CrimeFate::Seen);
    CHECK(street.judge(CrimeKind::Shooting, 6, true) == CrimeFate::Repeated);
    CHECK(street.judge(CrimeKind::Shooting, 300, true) == CrimeFate::Seen);
}

TEST_CASE("when the police see the next shot, they do not wait for the call") {
    Street street{.calls = {}, .repeats = {}, .witnesses = kFourPeople};
    CHECK(street.judge(CrimeKind::Shooting, 0) == CrimeFate::Called);
    CHECK(street.judge(CrimeKind::KillPerson, 0) == CrimeFate::Called);
    // Inside the repeat time, but the police do not know of the first shot yet.
    CHECK(street.judge(CrimeKind::Shooting, 120, true) == CrimeFate::Seen);
    REQUIRE(street.calls.all().size() == 1);
    CHECK(street.calls.all()[0].crime.kind == CrimeKind::KillPerson);
    // Now they do, and the 5 s start again.
    CHECK(street.judge(CrimeKind::Shooting, 126, true) == CrimeFate::Repeated);
    CHECK(street.judge(CrimeKind::Shooting, 419, true) == CrimeFate::Repeated);
    CHECK(street.judge(CrimeKind::Shooting, 420, true) == CrimeFate::Seen);
}

TEST_CASE("a killing that the police see does not wipe out the calls about others") {
    Street street{.calls = {}, .repeats = {}, .witnesses = kFourPeople};
    CHECK(street.judge(CrimeKind::KillPerson, 0) == CrimeFate::Called);
    CHECK(street.judge(CrimeKind::KillPerson, 1) == CrimeFate::Called);
    CHECK(street.judge(CrimeKind::KillPerson, 2, true) == CrimeFate::Seen);
    CHECK(street.calls.all().size() == 2);
}

TEST_CASE("when the only caller about a shot dies, the police do not miss the next shot") {
    Street street;
    street.witnesses = {{.id = 1, .distance = 5.0F}};
    REQUIRE(street.judge(CrimeKind::Shooting, 0) == CrimeFate::Called);
    street.die(1);
    REQUIRE(street.calls.all().empty());
    SUBCASE("the police see it") {
        CHECK(street.judge(CrimeKind::Shooting, 60, true) == CrimeFate::Seen);
        // Now they know, so the 5 s run again.
        CHECK(street.judge(CrimeKind::Shooting, 66, true) == CrimeFate::Repeated);
    }
    SUBCASE("somebody else sees it") {
        street.witnesses = {{.id = 2, .distance = 5.0F}};
        CHECK(street.judge(CrimeKind::Shooting, 60) == CrimeFate::Called);
    }
}

TEST_CASE("one dead caller of two does not end the repeat time") {
    Street street;
    street.witnesses = {{.id = 1, .distance = 5.0F}, {.id = 2, .distance = 6.0F}};
    REQUIRE(street.judge(CrimeKind::Shooting, 0) == CrimeFate::Called);
    street.die(1);
    CHECK(street.judge(CrimeKind::Shooting, 60) == CrimeFate::Repeated);
}

TEST_CASE("a lost call does not end the repeat time of a newer one") {
    // A blow counts again after 2 s, and a call takes 4 s. So two calls can wait.
    Street street;
    street.witnesses = {{.id = 1, .distance = 5.0F}};
    REQUIRE(street.judge(CrimeKind::HitCar, 0) == CrimeFate::Called);
    street.witnesses = {{.id = 2, .distance = 5.0F}};
    REQUIRE(street.judge(CrimeKind::HitCar, 120) == CrimeFate::Called);
    street.die(1);
    CHECK(street.judge(CrimeKind::HitCar, 130) == CrimeFate::Repeated);
    street.die(2);
    CHECK(street.judge(CrimeKind::HitCar, 131) == CrimeFate::Called);
}

TEST_CASE("a refused call does not start the repeat time") {
    Street street{.calls = {}, .repeats = {}, .witnesses = kFourPeople};
    for (std::uint64_t i = 0; i < kMaxCalls; ++i) {
        REQUIRE(street.judge(CrimeKind::KillPerson, 0) == CrimeFate::Called);
    }
    CHECK(street.judge(CrimeKind::Shooting, 0) == CrimeFate::Called);
    REQUIRE(street.calls.refused() == 1);
    CHECK(street.judge(CrimeKind::Shooting, 6, true) == CrimeFate::Seen);
}
