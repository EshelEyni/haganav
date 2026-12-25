#include "core/art/mulberry32.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/player.hpp"
#include "core/walk_cycle.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kDt = 1.0F / 60.0F;
constexpr int kStepsPerSecond = 60;
constexpr std::uint32_t kSeed = 7;
// Rounding may put a capped speed a hair above the cap.
constexpr float kSpeedSlack = 1e-3F;

// A straight link from node `a` to node `b`.
WalkLink straightLink(const std::vector<Vec2>& nodes, std::size_t a, std::size_t b,
                      WalkLinkKind kind = WalkLinkKind::Sidewalk) {
    return {a, b, kind, {nodes[a], nodes[b]}, lengthOf(sub(nodes[b], nodes[a])), 0};
}

// One straight link from (-100, 0) to (100, 0).
WalkNetwork longLine() {
    std::vector<Vec2> nodes{{-100.0F, 0.0F}, {100.0F, 0.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1)};
    return {std::move(nodes), std::move(links)};
}

// A sidewalk east to (0, 0), a crossing north to (0, 12), and a sidewalk
// east from there.
WalkNetwork withCrossing() {
    std::vector<Vec2> nodes{{-30.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 12.0F}, {30.0F, 12.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1),
                                straightLink(nodes, 1, 2, WalkLinkKind::Crossing),
                                straightLink(nodes, 2, 3)};
    return {std::move(nodes), std::move(links)};
}

// A 5 x 5 grid of nodes 10 m apart, joined to their neighbors.
WalkNetwork grid() {
    constexpr std::size_t kSize = 5;
    std::vector<Vec2> nodes;
    for (std::size_t row = 0; row < kSize; ++row) {
        for (std::size_t column = 0; column < kSize; ++column) {
            nodes.push_back({10.0F * static_cast<float>(column), 10.0F * static_cast<float>(row)});
        }
    }
    std::vector<WalkLink> links;
    for (std::size_t row = 0; row < kSize; ++row) {
        for (std::size_t column = 0; column < kSize; ++column) {
            const std::size_t node = (row * kSize) + column;
            if (column + 1 < kSize) {
                links.push_back(straightLink(nodes, node, node + 1));
            }
            if (row + 1 < kSize) {
                links.push_back(straightLink(nodes, node, node + kSize));
            }
        }
    }
    return {std::move(nodes), std::move(links)};
}

// A person moved by plain integration: position += velocity * dt.
struct Person {
    Walker walker;
    Vec2 position;
    Mulberry32 rng{1};
    Vec2 velocity{};
    float topSpeed = 0.0F;

    void step(const WalkNetwork& network, const WalkerSurroundings& around = {}) {
        velocity = stepWalker(walker, network, position, around, rng, kDt);
        topSpeed = std::max(topSpeed, lengthOf(velocity));
        position = add(position, scaled(velocity, kDt));
    }
};

Person personOn(const WalkNetwork& network, std::size_t link, float station, bool forward,
                std::uint32_t rngSeed = 1) {
    Person person{makeWalker(kSeed, network, link, station, forward), {}, Mulberry32(rngSeed)};
    person.position = placeOf(person.walker, network).value_or(Vec2{});
    return person;
}

// The way a straight link runs, as the person walks it.
Vec2 travel(const WalkNetwork& network, std::size_t link, bool forward) {
    const WalkLink& l = network.links()[link];
    const Vec2 along = sub(network.nodes()[l.to], network.nodes()[l.from]);
    return scaled(along, (forward ? 1.0F : -1.0F) / lengthOf(along));
}

} // namespace

TEST_CASE("a pedestrian's legs follow the pedestrian gait") {
    CHECK(strideAt(kPedestrianGaitWalkSpeed, kPedestrianGait) == doctest::Approx(1.0F));
    CHECK(strideAt(kPedestrianRunSpeed, kPedestrianGait) == doctest::Approx(kRunStride));
    CHECK(cycleMeters(1.0F, kPedestrianGait) == doctest::Approx(kPedestrianWalkCycleMeters));
    CHECK(cycleMeters(kPedestrianRunSpeed, kPedestrianGait) ==
          doctest::Approx(kPedestrianRunCycleMeters));
    // The player's default is today's gait.
    CHECK(strideAt(kWalkSpeed) == strideAt(kWalkSpeed, kPlayerGait));
    CHECK(cycleMeters(kRunSpeed) == cycleMeters(kRunSpeed, kPlayerGait));
}

TEST_CASE("each person walks at 1.3 to 1.9 m/s, picked from their seed") {
    float slowest = std::numeric_limits<float>::infinity();
    float fastest = 0.0F;
    for (std::uint32_t seed = 0; seed < 200; ++seed) {
        slowest = std::min(slowest, walkSpeedOf(seed));
        fastest = std::max(fastest, walkSpeedOf(seed));
    }
    CHECK(slowest >= kPedestrianMinWalkSpeed);
    CHECK(fastest < kPedestrianMinWalkSpeed + kPedestrianWalkSpeedRange);
    CHECK(fastest - slowest > 0.5F);
    CHECK(walkSpeedOf(kSeed) == walkSpeedOf(kSeed));
}

TEST_CASE("a person walks a straight link at their speed, 0.4 m right of the line") {
    const WalkNetwork network = longLine();
    for (const bool forward : {true, false}) {
        Person person = personOn(network, 0, 100.0F, forward);
        const float speed = person.walker.speed;
        for (int i = 0; i < 3 * kStepsPerSecond; ++i) {
            person.step(network);
            // Floats near x = 100 are about 8 micrometers apart. That is
            // a few parts in ten thousand of one step, so allow 1 percent.
            CHECK(lengthOf(person.velocity) == doctest::Approx(speed).epsilon(0.01));
            // Walking east, right is south. Walking west, right is north.
            CHECK(person.position.y == doctest::Approx(forward ? -kKeepRight : kKeepRight));
        }
        CHECK(person.walker.state == WalkerState::Walk);
        CHECK(person.position.x == doctest::Approx((forward ? 3.0F : -3.0F) * speed).epsilon(1e-3));
        CHECK(person.walker.facing == doctest::Approx(std::atan2(0.0F, forward ? 1.0F : -1.0F)));
        CHECK(person.walker.walk.stride ==
              doctest::Approx(strideAt(speed, kPedestrianGait)).epsilon(0.01));
    }
}

TEST_CASE("at the nodes of a grid a person turns every way but straight back") {
    const WalkNetwork network = grid();
    Person person = personOn(network, 0, 5.0F, true);
    int nodes = 0;
    int back = 0;
    std::array<int, 3> fourWayTurns{}; // left, straight on, right
    while (nodes < 200) {
        const std::size_t link = person.walker.link;
        const bool forward = person.walker.forward;
        person.step(network);
        REQUIRE(person.walker.state == WalkerState::Walk); // never pushed off its place
        if (person.walker.link == link && person.walker.forward == forward) {
            continue; // still on the same link: no node yet
        }
        ++nodes;
        if (person.walker.link == link) {
            ++back; // the same link, the other way: straight back
            continue;
        }
        const WalkLink& old = network.links()[link];
        const std::size_t node = forward ? old.to : old.from;
        const Vec2 before = travel(network, link, forward);
        const Vec2 after = travel(network, person.walker.link, person.walker.forward);
        const float turn = (before.x * after.y) - (before.y * after.x); // > 0: left
        if (dot(before, after) < -0.5F) {
            ++back;
        } else if (network.linksAt(node).size() == 4) {
            ++fourWayTurns[turn > 0.5F ? 0 : (turn < -0.5F ? 2 : 1)];
        }
    }
    CHECK(back == 0);
    for (const int count : fourWayTurns) {
        CHECK(count > 0);
    }
    CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
}

TEST_CASE("a small push is made up at the catch-up speed, while the person walks on") {
    const WalkNetwork network = longLine();
    Person person = personOn(network, 0, 100.0F, true);
    person.step(network);
    person.position.y += 0.5F; // less than kOffPlaceDistance, so no Return
    person.step(network);
    CHECK(person.walker.state == WalkerState::Walk);
    // The walk east goes on at the person's speed. The way back south would
    // be 0.5 m in one step, about 30 m/s. The cap holds it to kCatchUpSpeed.
    // Floats near x = 100 are coarse, so allow 1 percent.
    CHECK(person.velocity.x == doctest::Approx(person.walker.speed).epsilon(0.01));
    CHECK(person.velocity.y == doctest::Approx(-kCatchUpSpeed));
    for (int i = 0; i < kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK(person.walker.state == WalkerState::Walk);
    CHECK(person.position.y == doctest::Approx(-kKeepRight).epsilon(1e-3));
}

TEST_CASE("at a dead end a person turns back calmly") {
    std::vector<Vec2> nodes{{0.0F, 0.0F}, {20.0F, 0.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    Person person = personOn(network, 0, 10.0F, true);
    int turns = 0;
    for (int i = 0; i < 60 * kStepsPerSecond; ++i) {
        const bool forward = person.walker.forward;
        person.step(network);
        REQUIRE(person.walker.state == WalkerState::Walk);
        REQUIRE(person.walker.link == 0);
        turns += person.walker.forward != forward ? 1 : 0;
        CHECK(person.position.x > -kKeepRight);
        CHECK(person.position.x < 20.0F + kKeepRight);
        CHECK(std::abs(person.position.y) <= kKeepRight + 1e-3F);
    }
    CHECK(turns >= 4);
    CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
}

TEST_CASE("a person waits at a crossing until it is clear, then crosses") {
    const WalkNetwork network = withCrossing();
    Person person = personOn(network, 0, 25.0F, true);
    WalkerSurroundings around;
    around.crossingClear = false;
    for (int i = 0; i < 10 * kStepsPerSecond && person.walker.state == WalkerState::Walk; ++i) {
        person.step(network, around);
    }
    REQUIRE(person.walker.state == WalkerState::WaitToCross);
    CHECK(person.walker.link == 1);
    CHECK(lengthOf(person.position) == doctest::Approx(kKeepRight).epsilon(1e-3)); // at the curb

    const Vec2 waitedAt = person.position;
    for (int i = 0; i < 5 * kStepsPerSecond; ++i) {
        person.step(network, around);
        CHECK(person.velocity.x == 0.0F);
        CHECK(person.velocity.y == 0.0F);
    }
    CHECK(person.walker.state == WalkerState::WaitToCross);
    CHECK(person.position.x == waitedAt.x);
    CHECK(person.position.y == waitedAt.y);

    around.crossingClear = true;
    int steps = 0;
    while (person.walker.state == WalkerState::WaitToCross && steps < 2 * kStepsPerSecond) {
        person.step(network, around);
        ++steps;
    }
    CHECK(person.walker.state == WalkerState::Cross);
    CHECK(steps <= kStepsPerSecond);

    // Across at 1.2 times the walk speed, then on along the far sidewalk.
    while (person.walker.link == 1) {
        person.step(network, around);
        if (person.walker.station > 4.0F && person.walker.station < 8.0F) {
            CHECK(lengthOf(person.velocity) ==
                  doctest::Approx(kCrossSpeedFactor * person.walker.speed).epsilon(1e-3));
        }
    }
    CHECK(person.walker.link == 2);
    CHECK(person.walker.state == WalkerState::Walk);
    for (int i = 0; i < 3 * kStepsPerSecond; ++i) {
        person.step(network, around);
    }
    CHECK(person.position.x > 3.0F);
    CHECK(person.position.y == doctest::Approx(12.0F - kKeepRight).epsilon(1e-3));
    CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
}

TEST_CASE("a person waits at least half a second at a clear crossing") {
    const WalkNetwork network = withCrossing();
    Person person = personOn(network, 0, 29.0F, true);
    int waited = 0;
    for (int i = 0; i < 3 * kStepsPerSecond && person.walker.state != WalkerState::Cross; ++i) {
        person.step(network);
        waited += person.walker.state == WalkerState::WaitToCross ? 1 : 0;
    }
    CHECK(person.walker.state == WalkerState::Cross);
    CHECK(static_cast<float>(waited) * kDt >= kMinWaitSeconds - kDt);
}

TEST_CASE("a person steps out of the path of a car") {
    const WalkNetwork network = longLine();
    // One car comes across the sidewalk, one comes along it, head on.
    const std::array<Threat, 2> cars{{{{0.0F, 15.0F - kKeepRight}, {0.0F, -10.0F}, 2.4F},
                                      {{15.0F, -kKeepRight}, {-10.0F, 0.0F}, 2.4F}}};
    for (const Threat& start : cars) {
        Person person = personOn(network, 0, 100.0F, true); // at (0, -0.4), walking east
        Threat car = start;
        float closest = std::numeric_limits<float>::infinity();
        bool dodged = false;
        for (int i = 0; i < 4 * kStepsPerSecond; ++i) {
            const std::array<Threat, 1> threats{car};
            person.step(network, {threats, true, false});
            car.position = add(car.position, scaled(car.velocity, kDt));
            closest = std::min(closest, lengthOf(sub(car.position, person.position)));
            dodged = dodged || person.walker.state == WalkerState::Dodge;
        }
        CHECK(dodged);
        CHECK(closest >= car.radius + kPedestrianRadius);
        CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
        for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
            person.step(network);
        }
        CHECK(person.walker.state == WalkerState::Walk); // back on the sidewalk
    }
}

TEST_CASE("a car that passes far away or stands still is no threat") {
    const WalkNetwork network = longLine();
    Person person = personOn(network, 0, 100.0F, true);
    const std::array<Threat, 2> threats{{{{0.0F, 10.0F}, {10.0F, 0.0F}, 2.4F}, // 10 m off
                                         {{2.0F, 1.0F}, {0.0F, 0.0F}, 2.4F}}}; // parked
    for (int i = 0; i < kStepsPerSecond; ++i) {
        person.step(network, {threats, true, false});
        REQUIRE(person.walker.state == WalkerState::Walk);
    }
}

TEST_CASE("a knocked person lies still for 3 s, gets up and walks on") {
    const WalkNetwork network = longLine();
    Person person = personOn(network, 0, 100.0F, true);
    person.step(network, {{}, true, true}); // the knock
    const Vec2 fellAt = person.position;
    const int fallSteps = static_cast<int>(std::ceil(kFallSeconds / kDt)) + 1;
    int down = 1;
    for (; person.walker.state == WalkerState::Down; ++down) {
        person.step(network);
        CHECK(person.velocity.x == 0.0F);
        CHECK(person.velocity.y == 0.0F);
        if (down >= fallSteps) {
            CHECK(downAmount(person.walker) == 1.0F);
        }
    }
    CHECK(static_cast<float>(down) * kDt == doctest::Approx(kDownSeconds).epsilon(0.01));
    int gettingUp = 0;
    for (; person.walker.state == WalkerState::GetUp; ++gettingUp) {
        CHECK(downAmount(person.walker) > 0.0F);
        person.step(network);
    }
    CHECK(static_cast<float>(gettingUp) * kDt == doctest::Approx(kGetUpSeconds).epsilon(0.05));
    CHECK(downAmount(person.walker) == 0.0F);
    CHECK(person.position.x == fellAt.x);
    CHECK(person.position.y == fellAt.y);
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK(person.walker.state == WalkerState::Walk);
    CHECK(person.position.x > fellAt.x + 2.0F);
    CHECK(person.position.y == doctest::Approx(-kKeepRight));
}

TEST_CASE("a person pushed 2 m off the network is back on it within 3 s") {
    const WalkNetwork network = longLine();
    for (const float push : {2.0F, -2.0F}) {
        Person person = personOn(network, 0, 100.0F, true);
        person.step(network);
        person.position.y += push;
        int steps = 0;
        bool back = false;
        for (; steps < 3 * kStepsPerSecond && !back; ++steps) {
            person.step(network);
            const Vec2 place = placeOf(person.walker, network).value_or(Vec2{});
            back = person.walker.state == WalkerState::Walk &&
                   lengthOf(sub(place, person.position)) < 0.01F;
        }
        CHECK(back);
        CHECK(person.position.y == doctest::Approx(-kKeepRight).epsilon(1e-3));
        CHECK(person.walker.forward); // still on the way east
    }
}

TEST_CASE("a person held back on their line turns back after 3 s, and walks away") {
    SUBCASE("on a sidewalk") {
        const WalkNetwork network = longLine();
        Person person = personOn(network, 0, 100.0F, true); // at (0, -0.4), walking east
        // Something they cannot pass stands just ahead, as a car that
        // stands across the sidewalk. The test holds the body where it is.
        const Vec2 heldAt = person.position;
        int steps = 0;
        while (person.walker.forward && steps < 10 * kStepsPerSecond) {
            person.step(network);
            person.position = heldAt;
            ++steps;
        }
        CHECK_FALSE(person.walker.forward);
        CHECK(static_cast<float>(steps) * kDt >= kStuckSeconds);
        CHECK(static_cast<float>(steps) * kDt <= kStuckSeconds + (2.0F * kDt));
        // Let go, they walk back west, the way they came.
        for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
            person.step(network);
        }
        CHECK(person.walker.state == WalkerState::Walk);
        CHECK(person.position.x < heldAt.x - 2.0F);
        CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
    }
    SUBCASE("in Return, when the spot they walk back to is blocked") {
        const WalkNetwork network = longLine();
        Person person = personOn(network, 0, 100.0F, true); // at (0, -0.4), walking east
        person.step(network);
        // Pushed 0.9 m north, across the line: they walk back to their place
        // south of it. A car stands in between, so the test holds them.
        person.position.y += 0.9F;
        const Vec2 heldAt = person.position;
        for (int i = 0; i < 10 * kStepsPerSecond && person.walker.forward; ++i) {
            person.step(network);
            person.position = heldAt;
        }
        // They gave up on that spot. They walk west on the north side.
        CHECK_FALSE(person.walker.forward);
        CHECK(person.walker.state == WalkerState::Walk);
        for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
            person.step(network);
            CHECK(person.walker.state == WalkerState::Walk);
        }
        CHECK(person.position.x < heldAt.x - 2.0F);
    }
    SUBCASE("on a crossing") {
        const WalkNetwork network = withCrossing();
        Person person = personOn(network, 1, 5.0F, true); // crossing north
        REQUIRE(person.walker.state == WalkerState::Cross);
        const Vec2 heldAt = person.position;
        for (int i = 0; i < 4 * kStepsPerSecond; ++i) {
            person.step(network);
            person.position = heldAt;
        }
        CHECK_FALSE(person.walker.forward);
        // Back to the curb they came from, and on along that sidewalk.
        for (int i = 0; i < 6 * kStepsPerSecond; ++i) {
            person.step(network);
        }
        CHECK(person.walker.link == 0);
        CHECK(person.walker.state == WalkerState::Walk);
        CHECK(person.position.x < -2.0F);
    }
}

TEST_CASE("a person who waits at a crossing for a long time is never stuck") {
    // A wait is on purpose. The person keeps waiting, and crosses once it
    // is clear.
    const WalkNetwork network = withCrossing();
    Person person = personOn(network, 0, 29.0F, true);
    WalkerSurroundings around;
    around.crossingClear = false;
    for (int i = 0; i < 20 * kStepsPerSecond; ++i) {
        person.step(network, around);
    }
    REQUIRE(person.walker.state == WalkerState::WaitToCross);
    CHECK(person.walker.link == 1);
    CHECK(person.walker.forward);
    around.crossingClear = true;
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network, around);
    }
    CHECK(person.walker.state == WalkerState::Cross);
    CHECK(person.position.y > 1.0F);
}

TEST_CASE("the same seed gives the same walk") {
    const WalkNetwork network = grid();
    Person a = personOn(network, 0, 5.0F, true, 3);
    Person b = personOn(network, 0, 5.0F, true, 3);
    Person c = personOn(network, 0, 5.0F, true, 4);
    for (int i = 0; i < 60 * kStepsPerSecond; ++i) {
        a.step(network);
        b.step(network);
        c.step(network);
        REQUIRE(a.position.x == b.position.x);
        REQUIRE(a.position.y == b.position.y);
    }
    CHECK(lengthOf(sub(a.position, c.position)) > 1.0F);
}

TEST_CASE("bad input and a lost person give no motion") {
    const WalkNetwork network = longLine();
    Person person = personOn(network, 0, 100.0F, true);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const Vec2 v = stepWalker(person.walker, network, {nan, 0.0F}, {}, person.rng, kDt);
    CHECK(v.x == 0.0F);
    CHECK(v.y == 0.0F);
    // More than kReturnReach from any link: stand still.
    Person lost = personOn(network, 0, 100.0F, true);
    lost.position = {0.0F, 40.0F};
    for (int i = 0; i < kStepsPerSecond; ++i) {
        lost.step(network);
        CHECK(lengthOf(lost.velocity) == 0.0F);
    }
    CHECK(lost.walker.state == WalkerState::Return);
    // A person on no network at all looks for it, and stands still.
    const WalkNetwork empty;
    Person nowhere{makeWalker(kSeed, empty, 0, 0.0F, true), {5.0F, 5.0F}};
    nowhere.step(empty);
    CHECK(lengthOf(nowhere.velocity) == 0.0F);
}

// A soak test on the real city. It is skipped by default, because it reads
// a big file. Run it with:
//   haganav_tests --no-skip --test-case="*walkers roam the whole city*"
TEST_CASE("walkers roam the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const WalkNetwork network = buildWalkNetwork(map, makeCollisionMap(map, placeCityProps(map)));
    int walkers = 0;
    int returns = 0;
    int turnsBack = 0;
    int crossings = 0;
    float topSpeed = 0.0F;
    const std::size_t links = network.links().size();
    for (std::size_t i = 0; i < links; i += 25) {
        Person person = personOn(network, i, 0.0F, i % 2 == 0, static_cast<std::uint32_t>(i));
        ++walkers;
        for (int s = 0; s < 120 * kStepsPerSecond; ++s) {
            const bool forward = person.walker.forward;
            const std::size_t link = person.walker.link;
            const bool waiting = person.walker.state == WalkerState::WaitToCross;
            person.step(network);
            REQUIRE(isFinite(person.position));
            returns += person.walker.state == WalkerState::Return ? 1 : 0;
            turnsBack += (link == person.walker.link && forward != person.walker.forward) ? 1 : 0;
            crossings += (waiting && person.walker.state == WalkerState::Cross) ? 1 : 0;
        }
        topSpeed = std::max(topSpeed, person.topSpeed);
    }
    MESSAGE(walkers << " walkers, 120 s each: " << returns << " steps in Return, " << turnsBack
                    << " turns back, " << crossings << " crossings, top speed " << topSpeed
                    << " m/s");
    CHECK(topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
}
