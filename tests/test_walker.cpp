#include "core/art/mulberry32.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp" // kSidewalkReach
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
#include <optional>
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

// What a person sees in a step in which they hear a shot at `shot`.
WalkerSurroundings heard(Vec2 shot) {
    WalkerSurroundings around;
    around.danger = shot;
    return around;
}

// How far `p` is from the network, in meters. Endless if it is far away.
float offNetwork(const WalkNetwork& network, Vec2 p) {
    const std::optional<NetworkPoint> point = network.nearest(p, 50.0F);
    return point ? point->distance : std::numeric_limits<float>::infinity();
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

TEST_CASE("a person runs away from a shot, and walks at their own speed after 8 s") {
    const WalkNetwork network = longLine();
    for (const bool forward : {true, false}) {
        for (const float side : {10.0F, -10.0F}) { // the shot is east or west of them
            CAPTURE(forward);
            CAPTURE(side);
            Person person = personOn(network, 0, 100.0F, forward); // at x = 0
            const Vec2 start = person.position;
            const Vec2 shot{side, 0.0F};
            person.step(network, heard(shot)); // one shot, heard for one step
            // They run the other way, whichever way they walked before.
            const bool away = side < 0.0F; // true: east, along the link
            CHECK(person.walker.forward == away);
            float widest = 0.0F;
            for (int i = 1; i < 5 * kStepsPerSecond; ++i) {
                person.step(network);
                REQUIRE(person.walker.state == WalkerState::Walk);
                widest = std::max(widest, offNetwork(network, person.position));
            }
            CHECK(widest <= kSidewalkReach);
            CHECK(lengthOf(sub(person.position, shot)) > lengthOf(sub(start, shot)) + 15.0F);
            CHECK(lengthOf(person.velocity) == doctest::Approx(kFleeSpeed).epsilon(0.01));
            // Up to the last step of the 8 s, and then no more.
            for (int i = 5 * kStepsPerSecond; i < 8 * kStepsPerSecond - 1; ++i) {
                person.step(network);
            }
            CHECK(lengthOf(person.velocity) == doctest::Approx(kFleeSpeed).epsilon(0.01));
            for (int i = 0; i < 3; ++i) {
                person.step(network);
            }
            CHECK(person.walker.fleeTimer == 0.0F);
            CHECK(lengthOf(person.velocity) == doctest::Approx(person.walker.speed).epsilon(0.01));
            // They walk on the way they ran.
            CHECK(person.walker.forward == away);
            CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
        }
    }
}

TEST_CASE("a scared person does not run past a gun close in front of them") {
    // Only 3 m of sidewalk are behind them, and a long street is ahead. So the
    // street past the gun would take them farther away. They turn back anyway.
    std::vector<Vec2> nodes{{0.0F, 0.0F}, {200.0F, 0.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    for (const float ahead : {1.0F, 1.5F, 2.0F, 3.0F}) {
        CAPTURE(ahead);
        Person person = personOn(network, 0, 3.0F, true);
        const Vec2 start = person.position;
        const Vec2 shot = add(start, {ahead, 0.0F});
        for (int i = 0; i < 4 * kStepsPerSecond; ++i) {
            person.step(network, i % 6 == 0 ? heard(shot) : WalkerSurroundings{});
            REQUIRE(person.position.x < start.x + 0.1F);
        }
        CHECK(person.position.x < 0.1F); // at the end behind them
    }
}

TEST_CASE("each new shot starts the 8 s again, and a gun that keeps firing turns nobody twice") {
    const WalkNetwork network = longLine();
    Person person = personOn(network, 0, 100.0F, true);
    int turns = 0;
    // 10 shots a second for 6 s, from a spot that shakes by 1 m.
    for (int i = 0; i < 6 * kStepsPerSecond; ++i) {
        const bool forward = person.walker.forward;
        const Vec2 shot{i % 12 == 0 ? 9.5F : 10.5F, 0.0F};
        person.step(network, i % 6 == 0 ? heard(shot) : WalkerSurroundings{});
        turns += person.walker.forward != forward ? 1 : 0;
    }
    CHECK(turns == 1);
    CHECK(person.walker.fleeTimer > kFleeSeconds - 0.2F);

    // The gunman runs past them and fires again. Now they turn back.
    const float x = person.position.x;
    person.step(network, heard({x - 10.0F, 0.0F}));
    CHECK(person.walker.forward);
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK(person.position.x > x + 5.0F);
}

TEST_CASE("a gun that fires beside a person and moves a little turns them once at most") {
    // The gun stands 5 m beside the street. It steps 2 m east and west, so it is
    // now a little ahead of the person, now a little behind.
    const WalkNetwork network = longLine();
    Person person = personOn(network, 0, 100.0F, true);
    int turns = 0;
    for (int i = 0; i < 4 * kStepsPerSecond; ++i) {
        const bool forward = person.walker.forward;
        const Vec2 shot{i % 12 == 0 ? 1.0F : -1.0F, 5.0F};
        person.step(network, i % 6 == 0 ? heard(shot) : WalkerSurroundings{});
        turns += person.walker.forward != forward ? 1 : 0;
    }
    CHECK(turns == 1);
    CHECK(person.position.x < -10.0F);
}

TEST_CASE("a scared person takes the link that leads away at each node") {
    const WalkNetwork network = grid();
    // They walk east into the middle of the grid, node (20, 20). The shot is
    // behind them, or behind them and to one side.
    const std::size_t middle = 12;
    std::size_t west = 0;
    while (network.links()[west].to != middle ||
           network.nodes()[network.links()[west].from].y != 20.0F) {
        ++west;
    }
    struct Case {
        Vec2 shot;
        Vec2 expected; // the way they go on from the node
    };
    const std::array<Case, 3> cases{{{{8.0F, 20.0F}, {1.0F, 0.0F}},     // behind: straight on
                                     {{16.0F, 8.0F}, {0.0F, 1.0F}},     // from the south: north
                                     {{16.0F, 32.0F}, {0.0F, -1.0F}}}}; // from the north: south
    for (const Case& c : cases) {
        CAPTURE(c.shot.y);
        Person person = personOn(network, west, 9.0F, true);
        const std::uint32_t nextRandom = Mulberry32(person.rng).nextU32();
        person.step(network, heard(c.shot));
        while (person.walker.link == west) {
            person.step(network);
        }
        const Vec2 way = travel(network, person.walker.link, person.walker.forward);
        CHECK(way.x == doctest::Approx(c.expected.x));
        CHECK(way.y == doctest::Approx(c.expected.y));
        // They picked it without a random number.
        CHECK(Mulberry32(person.rng).nextU32() == nextRandom);
    }
}

TEST_CASE("a scared person does not pick a street that leads past the danger") {
    // They walk east into the node (0, 0). A long street goes on east, right
    // past the danger at (4, 1). After 10 m it is farther from the danger than
    // the end of the short street north. North is still the way out.
    std::vector<Vec2> nodes{{-1.0F, 0.0F}, {0.0F, 0.0F}, {200.0F, 0.0F}, {0.0F, 3.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1), straightLink(nodes, 1, 2),
                                straightLink(nodes, 1, 3)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    const Vec2 danger{4.0F, 1.0F};
    Person person = personOn(network, 0, 0.5F, true);
    person.step(network, heard(danger));
    for (int i = 0; i < 5 * kStepsPerSecond; ++i) {
        person.step(network);
        REQUIRE(person.walker.link != 1);
        REQUIRE(lengthOf(sub(person.position, danger)) > 3.0F);
    }
}

TEST_CASE("a scared person does not count on a crossing farther on") {
    // They walk east into the node (0, 0), and the shot is behind them. East, a
    // crossing starts after 2 m. It leads farthest away, but it may not be
    // clear when they get there. So they take the street north.
    std::vector<Vec2> nodes{
        {-5.0F, 0.0F}, {0.0F, 0.0F}, {2.0F, 0.0F}, {14.0F, 0.0F}, {0.0F, 30.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1), straightLink(nodes, 1, 2),
                                straightLink(nodes, 2, 3, WalkLinkKind::Crossing),
                                straightLink(nodes, 1, 4)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    Person person = personOn(network, 0, 4.0F, true);
    person.step(network, heard({-10.0F, 0.0F}));
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK(person.walker.link == 3);
}

TEST_CASE("a scared person looks past links that are only a few centimeters long") {
    // They walk east into the node (0, 0), and the shot is behind them. Two very
    // short links lead to a long street north. The ends of the short links are
    // hardly farther from the shot, so only a look past them finds the way out.
    std::vector<Vec2> nodes{
        {-5.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 0.05F}, {0.0F, 0.1F}, {0.0F, 30.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1), straightLink(nodes, 1, 2),
                                straightLink(nodes, 2, 3), straightLink(nodes, 3, 4)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    Person person = personOn(network, 0, 4.0F, true);
    person.step(network, heard({-10.0F, 0.0F}));
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK(person.walker.link == 3);
}

TEST_CASE("a scared person does not run for a few centimeters") {
    // The street north is 2 m long. Its end is only 0.2 m farther from the shot
    // than the node (0, 0). So they stand at the node.
    std::vector<Vec2> nodes{{-5.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 2.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1), straightLink(nodes, 1, 2)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    Person person = personOn(network, 0, 4.0F, true);
    person.step(network, heard({-10.0F, 0.0F}));
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK(person.walker.link == 0);
    CHECK(lengthOf(person.velocity) == doctest::Approx(0.0F));
}

TEST_CASE("a scared person does not cross a street for a few centimeters") {
    // They already wait at a crossing when the shot comes from behind them. The
    // other side is only 0.2 m farther from the shot. So they stay at the curb,
    // even when the crossing is clear.
    std::vector<Vec2> nodes{{-5.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 2.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1),
                                straightLink(nodes, 1, 2, WalkLinkKind::Crossing)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    Person person = personOn(network, 0, 4.0F, true);
    WalkerSurroundings closed;
    closed.crossingClear = false;
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network, closed);
    }
    REQUIRE(person.walker.state == WalkerState::WaitToCross);
    person.step(network, heard({-10.0F, 0.0F}));
    for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
        person.step(network);
        REQUIRE(person.walker.state == WalkerState::WaitToCross);
    }
}

TEST_CASE("a scared person stays close to the network, also around corners") {
    // A street that zigzags: 90 degrees left, 90 degrees right, and a sharp
    // bend of 135 degrees. Then the grid, with its many corners.
    std::vector<Vec2> bends{{0.0F, 0.0F},  {10.0F, 0.0F},  {10.0F, 6.0F},
                            {16.0F, 6.0F}, {12.0F, 10.0F}, {12.0F, 30.0F}};
    float length = 0.0F;
    for (std::size_t i = 0; i + 1 < bends.size(); ++i) {
        length += lengthOf(sub(bends[i + 1], bends[i]));
    }
    std::vector<Vec2> ends{bends.front(), bends.back()};
    const WalkNetwork zigzag(std::move(ends),
                             {{0, 1, WalkLinkKind::Sidewalk, std::move(bends), length, 0}});
    const WalkNetwork blocks = grid();
    const std::array<const WalkNetwork*, 2> networks{&zigzag, &blocks};
    for (const WalkNetwork* network : networks) {
        for (std::size_t link = 0; link < network->links().size(); ++link) {
            for (int k = 0; k < 8; ++k) {
                const float angle = static_cast<float>(k) * 0.785F; // 45 degrees
                Person person = personOn(*network, link, 4.0F, k % 2 == 0);
                const Vec2 shot =
                    add(person.position, {10.0F * std::cos(angle), 10.0F * std::sin(angle)});
                CAPTURE(link);
                CAPTURE(k);
                const float before = lengthOf(sub(person.position, shot));
                float widest = 0.0F;
                bool onPlace = true;
                for (int i = 0; i < 8 * kStepsPerSecond; ++i) {
                    person.step(*network, i == 0 ? heard(shot) : WalkerSurroundings{});
                    widest = std::max(widest, offNetwork(*network, person.position));
                    onPlace = onPlace && person.walker.state == WalkerState::Walk;
                }
                CHECK(widest <= kSidewalkReach);
                CHECK(onPlace); // never so far behind that they had to go back
                CHECK(person.topSpeed <= kPedestrianRunSpeed + kSpeedSlack);
                // Nobody ends up nearer to the shot than they started.
                CHECK(lengthOf(sub(person.position, shot)) > before);
            }
        }
    }
}

TEST_CASE("a scared person at a dead end stays there until the 8 s are over") {
    std::vector<Vec2> nodes{{0.0F, 0.0F}, {20.0F, 0.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    Person person = personOn(network, 0, 10.0F, true);
    person.step(network, heard({0.0F, 0.0F})); // the only way out is past the shot
    for (int i = 1; i < 8 * kStepsPerSecond; ++i) {
        person.step(network);
        CHECK(person.walker.forward);
        if (i > 4 * kStepsPerSecond) {
            CHECK(person.position.x == doctest::Approx(20.0F));
        }
    }
    for (int i = 0; i < 3 * kStepsPerSecond; ++i) {
        person.step(network);
    }
    CHECK_FALSE(person.walker.forward);
    CHECK(person.position.x < 17.0F); // on their way back
}

TEST_CASE("a scared person waits at a crossing that is not clear, then runs across") {
    const WalkNetwork network = withCrossing();
    Person person = personOn(network, 0, 25.0F, true);
    WalkerSurroundings closed = heard({-20.0F, 0.0F}); // behind them
    closed.crossingClear = false;
    person.step(network, closed);
    closed.danger.reset();
    for (int i = 0; i < 4 * kStepsPerSecond; ++i) {
        person.step(network, closed);
        REQUIRE(person.walker.state != WalkerState::Cross);
    }
    // The crossing is the only way out, so they stand at the curb.
    CHECK(person.walker.state == WalkerState::WaitToCross);
    CHECK(lengthOf(person.position) == doctest::Approx(kKeepRight).epsilon(1e-3));
    int across = 0;
    for (int i = 0; i < 3 * kStepsPerSecond; ++i) {
        person.step(network);
        if (person.walker.state == WalkerState::Cross && person.walker.station > 4.0F &&
            person.walker.station < 8.0F) {
            CHECK(lengthOf(person.velocity) == doctest::Approx(kFleeSpeed).epsilon(1e-3));
            ++across;
        }
    }
    CHECK(across > 0);
}

TEST_CASE("a scared person takes a sidewalk that leads away if the crossing is not clear") {
    // A crossing north and a sidewalk south meet at (0, 0).
    std::vector<Vec2> nodes{{-30.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 12.0F}, {0.0F, -30.0F}};
    std::vector<WalkLink> links{straightLink(nodes, 0, 1),
                                straightLink(nodes, 1, 2, WalkLinkKind::Crossing),
                                straightLink(nodes, 1, 3)};
    const WalkNetwork network(std::move(nodes), std::move(links));
    // The shot is a little south of west, so the crossing leads away best.
    const Vec2 shot{-10.0F, -4.0F};
    for (const bool clear : {true, false}) {
        CAPTURE(clear);
        Person person = personOn(network, 0, 29.0F, true);
        WalkerSurroundings around = heard(shot);
        around.crossingClear = clear;
        bool crossed = false;
        for (int i = 0; i < 3 * kStepsPerSecond; ++i) {
            person.step(network, around);
            around.danger.reset();
            crossed = crossed || person.walker.state == WalkerState::Cross;
        }
        CHECK(crossed == clear);
        CHECK(person.walker.link == (clear ? 1 : 2));
    }
    // A person who waits there already does not cross toward a shot, even
    // when the crossing is clear. They turn to a sidewalk.
    Person person = personOn(network, 0, 29.9F, true);
    WalkerSurroundings closed;
    closed.crossingClear = false;
    while (person.walker.link != 1) {
        person = personOn(network, 0, 29.9F, true, person.rng.nextU32()); // try another turn
        for (int i = 0; i < kStepsPerSecond; ++i) {
            person.step(network, closed);
        }
    }
    REQUIRE(person.walker.state == WalkerState::WaitToCross);
    person.step(network, heard({0.0F, 14.0F}));
    CHECK(person.walker.state == WalkerState::Walk);
    CHECK(person.walker.link != 1);
}

TEST_CASE("a knock and a dodge come before running away") {
    const WalkNetwork network = longLine();
    const Vec2 shot{10.0F, 0.0F};
    SUBCASE("a scared person who is knocked down lies for 3 s, and then runs on") {
        Person person = personOn(network, 0, 100.0F, true);
        WalkerSurroundings both = heard(shot);
        both.knocked = true;
        person.step(network, both);
        while (person.walker.state == WalkerState::Down ||
               person.walker.state == WalkerState::GetUp) {
            person.step(network);
            CHECK(lengthOf(person.velocity) == 0.0F);
        }
        // About 4.4 s of the 8 s are left. They heard the shot as they fell,
        // so they still turn round.
        CHECK(person.walker.fleeTimer ==
              doctest::Approx(kFleeSeconds - kDownSeconds - kGetUpSeconds).epsilon(0.02));
        for (int i = 0; i < 2 * kStepsPerSecond; ++i) {
            person.step(network);
        }
        CHECK(person.walker.state == WalkerState::Walk);
        CHECK(person.position.x < -5.0F);
    }
    SUBCASE("a scared person still steps out of the way of a car") {
        Person person = personOn(network, 0, 100.0F, true);
        person.step(network, heard(shot));
        const std::array<Threat, 1> car{
            {{add(person.position, {0.0F, 10.0F}), {0.0F, -10.0F}, 2.4F}}};
        WalkerSurroundings around;
        around.threats = car;
        person.step(network, around);
        CHECK(person.walker.state == WalkerState::Dodge);
        CHECK(lengthOf(person.velocity) == doctest::Approx(kPedestrianRunSpeed));
    }
}

TEST_CASE("a person who hears no shot walks as before") {
    // The links they took before shots were added. The person picks each one
    // with a random number, so one number more or less changes the list.
    const std::array<std::size_t, 20> before{3,  9,  10, 19, 28, 36, 37, 38, 34, 33,
                                             26, 17, 8,  6,  4,  2,  0,  1,  9,  12};
    const WalkNetwork network = grid();
    // A shot at a place that is not a number is no shot.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const WalkerSurroundings& around : {WalkerSurroundings{}, heard({nan, 0.0F})}) {
        Person person = personOn(network, 0, 5.0F, true);
        std::size_t link = person.walker.link;
        for (const std::size_t expected : before) {
            for (int i = 0; i < 20 * kStepsPerSecond && person.walker.link == link; ++i) {
                person.step(network, around);
            }
            link = person.walker.link;
            REQUIRE(link == expected);
        }
        CHECK(person.position.x == doctest::Approx(10.0252F).epsilon(1e-3));
        CHECK(person.position.y == doctest::Approx(9.6222F).epsilon(1e-3));
        CHECK(person.walker.fleeTimer == 0.0F);
    }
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

// The same city, with shots. Run it with:
//   haganav_tests --no-skip --test-case="*scared walkers*"
TEST_CASE("scared walkers keep to the sidewalks of the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const WalkNetwork network = buildWalkNetwork(map, makeCollisionMap(map, placeCityProps(map)));
    Mulberry32 random(5);
    int walkers = 0;
    int nearer = 0;
    int cornered = 0;
    float widest = 0.0F;
    for (std::size_t i = 0; i < network.links().size(); i += 3) {
        const float station = network.links()[i].length * random.nextFloat();
        Person person = personOn(network, i, station, i % 2 == 0, static_cast<std::uint32_t>(i));
        // A gun fires 10 times a second for 8 s, 5 to 25 m from the person.
        const float angle = 6.28F * random.nextFloat();
        const float distance = 5.0F + (20.0F * random.nextFloat());
        const Vec2 shot =
            add(person.position, {distance * std::cos(angle), distance * std::sin(angle)});
        for (int s = 0; s < 8 * kStepsPerSecond; ++s) {
            WalkerSurroundings around = s % 6 == 0 ? heard(shot) : WalkerSurroundings{};
            around.crossingClear = (s / 90) % 2 == 0; // open and closed in turn
            const bool crossing = person.walker.state == WalkerState::Cross;
            person.step(network, around);
            REQUIRE(person.walker.state != WalkerState::Return);
            const bool starts = !crossing && person.walker.state == WalkerState::Cross;
            REQUIRE_FALSE((starts && !around.crossingClear));
            widest = std::max(widest, offNetwork(network, person.position));
        }
        ++walkers;
        nearer += lengthOf(sub(person.position, shot)) < distance ? 1 : 0;
        cornered += lengthOf(person.velocity) < 0.01F ? 1 : 0;
    }
    MESSAGE(walkers << " scared walkers: " << nearer << " end nearer to the shot, " << cornered
                    << " stand still at the end, at most " << widest << " m off the network");
    CHECK(widest <= kSidewalkReach);
    CHECK(nearer < walkers / 50);
}
