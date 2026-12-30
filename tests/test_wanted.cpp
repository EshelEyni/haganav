#include "core/police/wanted.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

using namespace haganav::core;

namespace {

using CarIndex = std::optional<std::size_t>;

Crime crimeAt(Vec2 at, std::uint64_t tick, CrimeKind kind = CrimeKind::Shooting,
              CarIndex car = std::nullopt) {
    return {.kind = kind, .at = at, .car = car, .tick = tick};
}

// A chase at this level. The police see the player at (1, 2) in step 1000.
Wanted chaseAt(int level, CarIndex car = std::nullopt) {
    Wanted wanted;
    learnOf(wanted, crimeAt({0.0F, 0.0F}, 1000));
    wanted.points = atLevel(kLevelPoints, level);
    stepWanted(wanted, {.seen = true, .player = {1.0F, 2.0F}, .carNow = car, .tick = 1000});
    return wanted;
}

// The same, but the police lost the player, and the search has just begun.
Wanted searchAt(int level, CarIndex car = std::nullopt) {
    Wanted wanted = chaseAt(level, car);
    for (std::uint64_t tick = 1001; wanted.phase == ChasePhase::Chase; ++tick) {
        stepWanted(wanted, {.player = {1.0F, 2.0F}, .carNow = car, .tick = tick});
    }
    return wanted;
}

void runSteps(Wanted& wanted, int count, const WantedInput& input) {
    for (int i = 0; i < count; ++i) {
        stepWanted(wanted, input);
    }
}

// Runs until the chase is over, and returns how many steps that took.
int stepsUntilFree(Wanted& wanted, const WantedInput& input) {
    int steps = 0;
    while (wanted.phase != ChasePhase::None && steps < 100'000) {
        stepWanted(wanted, input);
        ++steps;
    }
    return steps;
}

} // namespace

// --- The levels ---------------------------------------------------------------------

TEST_CASE("the points give the level") {
    struct Row {
        int points;
        int level;
    };
    constexpr std::array<Row, 11> kRows{{{0, 0},
                                         {1, 1},
                                         {39, 1},
                                         {40, 2},
                                         {119, 2},
                                         {120, 3},
                                         {239, 3},
                                         {240, 4},
                                         {399, 4},
                                         {400, 5},
                                         {500, 5}}};
    for (const Row& row : kRows) {
        CAPTURE(row.points);
        CHECK(levelOf(row.points) == row.level);
    }
}

TEST_CASE("each level has the numbers of the plan") {
    CHECK(kChaseCars == LevelTable{0, 1, 2, 3, 5, 7});
    CHECK(kMaxShooters == LevelTable{0, 0, 0, 2, 3, 4});
    CHECK(kHidingSteps == LevelTable{0, 600, 900, 1200, 1800, 2400});
}

TEST_CASE("a level outside 0 to 5 takes the closest entry of a table") {
    CHECK(atLevel(kChaseCars, -1) == 0);
    CHECK(atLevel(kChaseCars, 3) == 3);
    CHECK(atLevel(kChaseCars, 6) == 7);
}

TEST_CASE("one dead officer alone gives level 3") {
    Wanted wanted;
    CHECK(wanted.level() == 0);
    learnOf(wanted, crimeAt({}, 5, CrimeKind::KillOfficer));
    CHECK(wanted.points == 120);
    CHECK(wanted.level() == 3);
}

TEST_CASE("the points stop at 400") {
    Wanted wanted;
    for (std::uint64_t tick = 0; tick < 4; ++tick) {
        learnOf(wanted, crimeAt({}, tick, CrimeKind::KillOfficer));
    }
    CHECK(wanted.points == 400);
    CHECK(wanted.level() == 5);
}

// --- The police learn of a crime ----------------------------------------------------

TEST_CASE("the first crime starts a search at its place") {
    Wanted wanted;
    learnOf(wanted, crimeAt({3.0F, -4.0F}, 77, CrimeKind::KillPerson, 6));
    CHECK(wanted.phase == ChasePhase::Search);
    CHECK(wanted.points == 30);
    CHECK(wanted.lastSeen.x == 3.0F);
    CHECK(wanted.lastSeen.y == -4.0F);
    CHECK(wanted.lastSeenTick == 77);
    CHECK(wanted.car == CarIndex{6});
    CHECK_FALSE(wanted.policeArrived);
}

TEST_CASE("in a search, a newer crime moves the search and starts it again") {
    Wanted wanted = searchAt(1);
    runSteps(wanted, 100, {});
    REQUIRE(wanted.policeArrived);
    learnOf(wanted, crimeAt({50.0F, 60.0F}, 1300, CrimeKind::Shooting, 7));
    CHECK(wanted.phase == ChasePhase::Search);
    CHECK(wanted.points == 11);
    CHECK(wanted.lastSeen.x == 50.0F);
    CHECK(wanted.lastSeen.y == 60.0F);
    CHECK(wanted.lastSeenTick == 1300);
    CHECK(wanted.car == CarIndex{7});
    CHECK(wanted.unseenSteps == 0);
    CHECK_FALSE(wanted.policeArrived); // the police must drive to the new place first
    CHECK(wanted.arrivalSteps == 0);
}

TEST_CASE("an old call adds its points, but never moves the search") {
    Wanted wanted = searchAt(1);
    REQUIRE(wanted.lastSeenTick == 1090); // the last step of the 1.5 s of memory
    const Wanted before = wanted;
    // The last one is from the very step of the last look. That is not newer.
    for (const std::uint64_t tick : {900U, 1050U, 1090U}) {
        CAPTURE(tick);
        wanted = before;
        learnOf(wanted, crimeAt({50.0F, 60.0F}, tick, CrimeKind::KillPerson, 7));
        CHECK(wanted.points == 31);
        CHECK(wanted.lastSeen.x == before.lastSeen.x);
        CHECK(wanted.lastSeen.y == before.lastSeen.y);
        CHECK(wanted.lastSeenTick == before.lastSeenTick);
        CHECK(wanted.car == before.car);
        CHECK(wanted.unseenSteps == before.unseenSteps);
        CHECK(wanted.policeArrived);
    }
}

TEST_CASE("in a chase, a crime only adds points") {
    Wanted wanted = chaseAt(1);
    runSteps(wanted, 10, {.player = {1.0F, 2.0F}, .tick = 1010});
    learnOf(wanted, crimeAt({50.0F, 60.0F}, 2000, CrimeKind::KillPerson, 7));
    CHECK(wanted.points == 31);
    CHECK(wanted.phase == ChasePhase::Chase);
    CHECK(wanted.lastSeen.x == 1.0F);
    CHECK(wanted.lastSeen.y == 2.0F);
    CHECK(wanted.lastSeenTick == 1010);
    CHECK_FALSE(wanted.car.has_value());
    CHECK(wanted.unseenSteps == 10);
}

// --- The chase and the search ---------------------------------------------------------

TEST_CASE("nothing happens while nobody looks for the player") {
    Wanted wanted;
    stepWanted(wanted, {.seen = true, .policeAtScene = true, .player = {1.0F, 2.0F}, .tick = 9});
    CHECK(wanted.phase == ChasePhase::None);
    CHECK(wanted.lastSeenTick == 0);
}

TEST_CASE("police who see the player start the chase, also out of a search") {
    Wanted wanted = searchAt(2);
    runSteps(wanted, 200, {});
    stepWanted(wanted, {.seen = true, .player = {8.0F, 9.0F}, .carNow = 4, .tick = 1500});
    CHECK(wanted.phase == ChasePhase::Chase);
    CHECK(wanted.lastSeen.x == 8.0F);
    CHECK(wanted.lastSeen.y == 9.0F);
    CHECK(wanted.lastSeenTick == 1500);
    CHECK(wanted.car == CarIndex{4});
    CHECK(wanted.unseenSteps == 0);
    CHECK(wanted.level() == 2);
}

TEST_CASE("the police follow a hidden player for 1.5 s, and then they search") {
    Wanted wanted = chaseAt(1);
    for (int step = 1; step <= 90; ++step) {
        CAPTURE(step);
        const auto place = static_cast<float>(step);
        stepWanted(wanted, {.player = {place, 0.0F},
                            .carNow = 4,
                            .tick = 1000 + static_cast<std::uint64_t>(step)});
        REQUIRE(wanted.phase == ChasePhase::Chase);
        REQUIRE(wanted.lastSeen.x == place);
        REQUIRE(wanted.car == CarIndex{4});
        REQUIRE(wanted.unseenSteps == step);
    }
    stepWanted(wanted, {.player = {91.0F, 0.0F}, .carNow = 4, .tick = 1091});
    CHECK(wanted.phase == ChasePhase::Search);
    CHECK(wanted.lastSeen.x == 90.0F); // step 91 is hidden for real
    CHECK(wanted.lastSeenTick == 1090);
    CHECK(wanted.policeArrived);
    CHECK(wanted.unseenSteps == 91);
}

TEST_CASE("a look in the last step of the memory starts it again") {
    Wanted wanted = chaseAt(1);
    runSteps(wanted, 90, {.tick = 1090});
    stepWanted(wanted, {.seen = true, .tick = 1091});
    runSteps(wanted, 90, {.tick = 1181});
    CHECK(wanted.phase == ChasePhase::Chase);
    stepWanted(wanted, {.tick = 1182});
    CHECK(wanted.phase == ChasePhase::Search);
}

TEST_CASE("each level has its own hiding time, counted from the last look") {
    constexpr std::array<int, 5> kSeconds{10, 15, 20, 30, 40};
    int level = 1;
    for (const int seconds : kSeconds) {
        CAPTURE(level);
        Wanted wanted = chaseAt(level);
        REQUIRE(wanted.level() == level);
        CHECK(stepsUntilFree(wanted, {}) == seconds * 60);
        CHECK(wanted.points == 0);
        CHECK(wanted.level() == 0);
        CHECK(wanted.lastSeenTick == 0);
        ++level;
    }
}

TEST_CASE("the hiding time waits for the police") {
    Wanted wanted;
    learnOf(wanted, crimeAt({}, 1000));
    runSteps(wanted, 1000, {});
    CHECK(wanted.unseenSteps == 0);
    CHECK(wanted.arrivalSteps == 1000);

    stepWanted(wanted, {.policeAtScene = true});
    CHECK(wanted.policeArrived);
    CHECK(wanted.unseenSteps == 1);
    // They may drive on. They were there, so the time goes on.
    CHECK(stepsUntilFree(wanted, {}) == 599);
}

TEST_CASE("the hiding time starts after 30 s without police") {
    Wanted wanted;
    learnOf(wanted, crimeAt({}, 1000));
    runSteps(wanted, 1799, {});
    CHECK_FALSE(wanted.policeArrived);
    CHECK(wanted.unseenSteps == 0);
    stepWanted(wanted, {});
    CHECK(wanted.policeArrived);
    CHECK(wanted.unseenSteps == 1);
    CHECK(stepsUntilFree(wanted, {}) == 599);
}

TEST_CASE("a newer crime makes the search wait for the police again") {
    Wanted wanted;
    learnOf(wanted, crimeAt({}, 1000));
    runSteps(wanted, 1000, {});
    REQUIRE(wanted.arrivalSteps == 1000);
    learnOf(wanted, crimeAt({50.0F, 0.0F}, 2000));
    CHECK(wanted.lastSeen.x == 50.0F);
    CHECK(wanted.arrivalSteps == 0);
    runSteps(wanted, 1799, {});
    CHECK_FALSE(wanted.policeArrived); // the full 30 s, from the newer crime
    stepWanted(wanted, {});
    CHECK(wanted.policeArrived);
}

TEST_CASE("police at the scene count also while no more police can come") {
    Wanted wanted;
    learnOf(wanted, crimeAt({}, 1000));
    stepWanted(wanted, {.policeAtScene = true, .policeBlocked = true});
    CHECK(wanted.policeArrived);
    CHECK(wanted.unseenSteps == 0); // but the hiding time still waits
    CHECK(stepsUntilFree(wanted, {}) == 600);
}

TEST_CASE("no clock of a search runs while no police can come") {
    Wanted wanted;
    learnOf(wanted, crimeAt({}, 1000));
    runSteps(wanted, 5000, {.policeBlocked = true});
    CHECK(wanted.phase == ChasePhase::Search);
    CHECK(wanted.arrivalSteps == 0);
    CHECK_FALSE(wanted.policeArrived);

    runSteps(wanted, 1000, {});
    runSteps(wanted, 5000, {.policeBlocked = true});
    CHECK(wanted.arrivalSteps == 1000); // it stops, and it does not start again

    Wanted hiding = searchAt(1);
    const int before = hiding.unseenSteps;
    runSteps(hiding, 5000, {.policeBlocked = true, .carNow = 4});
    CHECK(hiding.phase == ChasePhase::Search);
    CHECK(hiding.unseenSteps == before);
    CHECK(stepsUntilFree(hiding, {}) == 600 - before);
}

TEST_CASE("the police forget after 1.5 s, also while no police can come") {
    Wanted wanted = chaseAt(1);
    runSteps(wanted, 90, {.policeBlocked = true});
    CHECK(wanted.phase == ChasePhase::Chase);
    runSteps(wanted, 500, {.policeBlocked = true});
    CHECK(wanted.phase == ChasePhase::Search);
    CHECK(wanted.unseenSteps == 90); // from here on it is hiding, and that waits
}

TEST_CASE("a crime of a higher level makes the rest of the search longer") {
    Wanted wanted = searchAt(1);
    runSteps(wanted, 500 - wanted.unseenSteps, {});
    learnOf(wanted, crimeAt({}, 900, CrimeKind::KillOfficer)); // too old to move the search
    CHECK(wanted.level() == 3);
    CHECK(stepsUntilFree(wanted, {}) == 1200 - 500);
}

// --- Another car ----------------------------------------------------------------------

TEST_CASE("another car halves the rest of the time") {
    Wanted wanted = searchAt(1, 4);
    runSteps(wanted, 300 - wanted.unseenSteps, {.carNow = 4});
    REQUIRE(wanted.unseenSteps == 300);
    Wanted onFoot = wanted;
    Wanted sameCar = wanted;
    CHECK(stepsUntilFree(wanted, {.carNow = 5}) == 150);
    CHECK(stepsUntilFree(sameCar, {.carNow = 4}) == 300);
    CHECK(stepsUntilFree(onFoot, {}) == 300); // walking is no disguise
}

TEST_CASE("with an odd rest, the last double step still ends the search") {
    Wanted wanted = searchAt(1, 4);
    runSteps(wanted, 301 - wanted.unseenSteps, {.carNow = 4});
    CHECK(stepsUntilFree(wanted, {.carNow = 5}) == 150); // 299 steps are left
}

TEST_CASE("back in the old car, the time runs at its normal speed") {
    Wanted wanted = searchAt(1, 4);
    runSteps(wanted, 300 - wanted.unseenSteps, {.carNow = 4});
    runSteps(wanted, 50, {.carNow = 5});
    CHECK(wanted.unseenSteps == 400);
    CHECK(stepsUntilFree(wanted, {.carNow = 4}) == 200);
}

TEST_CASE("a player last seen on foot is disguised in any car") {
    const Wanted wanted = searchAt(1);
    CHECK_FALSE(isDisguised(wanted, std::nullopt));
    CHECK(isDisguised(wanted, 0)); // car 0 is a real car, not "no car"
}

TEST_CASE("a change of cars during the 1.5 s of memory does not help") {
    Wanted wanted = chaseAt(1, 4);
    runSteps(wanted, 45, {.carNow = 4});
    CHECK_FALSE(isDisguised(wanted, 5));
    // The police still know what the player does. So they know the new car.
    CHECK(stepsUntilFree(wanted, {.carNow = 5}) == 555);
}

TEST_CASE("a seen crime in the new car ends the disguise") {
    Wanted wanted = searchAt(1, 4);
    REQUIRE(isDisguised(wanted, 5));
    learnOf(wanted, crimeAt({}, 1200, CrimeKind::HitCar, 5));
    CHECK_FALSE(isDisguised(wanted, 5));
}

TEST_CASE("the police know a disguised player only within 15 m") {
    const Wanted search = searchAt(1, 4);
    CHECK(sightCap(search, 5) == 15.0F);
    CHECK(std::isinf(sightCap(search, 4)));
    CHECK(std::isinf(sightCap(search, std::nullopt)));
    CHECK(std::isinf(sightCap(chaseAt(1, 4), 5))); // in a chase, they saw the change
    CHECK(std::isinf(sightCap(Wanted{}, 5)));
}
