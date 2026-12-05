#include "core/art/mulberry32.hpp"
#include "core/camera_rig.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/spawn_ring.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <set>
#include <vector>

using namespace haganav::core;

namespace {

using Lines = std::vector<std::vector<Vec2>>;

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// The point `station` meters along a polyline, from its first point.
Vec2 pointAtStation(const std::vector<Vec2>& line, float station) {
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const float length = distanceBetween(line[i], line[i + 1]);
        if (station <= length || i + 2 == line.size()) {
            return lerp(line[i], line[i + 1], station / length);
        }
        station -= length;
    }
    return line.front();
}

// True if `direction` is the direction of some segment of `line` that
// passes through `p`. At a corner, either segment counts.
bool followsLine(const std::vector<Vec2>& line, Vec2 p, Vec2 direction) {
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        const Vec2 a = line[i];
        const Vec2 b = line[i + 1];
        if (distanceBetweenSegments(p, p, a, b) > 0.001F) {
            continue;
        }
        const float length = distanceBetween(a, b);
        const Vec2 along{(b.x - a.x) / length, (b.y - a.y) / length};
        if (std::abs(direction.x - along.x) < 1e-4F && std::abs(direction.y - along.y) < 1e-4F) {
            return true;
        }
    }
    return false;
}

// A street grid 25 m apart, from -300 to 300 m. East-west lines run east.
// North-south lines run south. Their points are 37 m apart, so segments do
// not line up with the sampler's 32 m cells. One zigzag line adds turns.
Lines streetGrid() {
    Lines lines;
    for (float across = -300.0F; across <= 300.0F; across += 25.0F) {
        std::vector<Vec2> eastward;
        std::vector<Vec2> southward;
        for (float along = -300.0F; along <= 300.0F; along += 37.0F) {
            eastward.push_back({along, across});
            southward.push_back({across, -along});
        }
        lines.push_back(eastward);
        lines.push_back(southward);
    }
    lines.push_back({{-250.0F, -250.0F},
                     {-100.0F, -150.0F},
                     {50.0F, -250.0F},
                     {200.0F, -120.0F},
                     {80.0F, 160.0F}});
    return lines;
}

// Two lines that lie fully inside a 50 to 150 m ring around the origin.
// The second (in two segments) is twice as long as the first.
Lines shortAndLong() {
    return {{{60.0F, -20.0F}, {60.0F, 20.0F}}, {{-60.0F, -40.0F}, {-60.0F, 0.0F}, {-60.0F, 40.0F}}};
}

} // namespace

TEST_CASE("the view radius is half the diagonal of the ground in view") {
    // 1.01 times the camera distance, as the issue says.
    CHECK(viewRadius(45.0F) == doctest::Approx(45.488F).epsilon(0.001));
    CHECK(viewRadius(81.0F) == doctest::Approx(81.878F).epsilon(0.001));
    // A broken distance counts as the closest zoom.
    CHECK(viewRadius(std::numeric_limits<float>::quiet_NaN()) == viewRadius(kCameraMinDistance));
}

TEST_CASE("the traffic ring at the start, driving and far zooms") {
    const SpawnRing start = trafficRing(45.0F);
    CHECK(start.inner == doctest::Approx(70.0F));
    CHECK(start.outer == doctest::Approx(150.0F));
    CHECK(start.despawn == doctest::Approx(180.0F));

    // 81 m is the zoom at the car's top speed.
    const SpawnRing driving = trafficRing(81.0F);
    CHECK(driving.inner == doctest::Approx(101.878F).epsilon(0.001));
    CHECK(driving.outer == doctest::Approx(181.878F).epsilon(0.001));
    CHECK(driving.despawn == doctest::Approx(211.878F).epsilon(0.001));

    const SpawnRing far = trafficRing(1500.0F);
    CHECK(far.inner == doctest::Approx(300.0F));
    CHECK(far.outer == doctest::Approx(380.0F));
    CHECK(far.despawn == doctest::Approx(410.0F));
}

TEST_CASE("the pedestrian ring at the start, driving and far zooms") {
    const SpawnRing start = pedestrianRing(45.0F);
    CHECK(start.inner == doctest::Approx(55.488F).epsilon(0.001));
    CHECK(start.outer == doctest::Approx(100.488F).epsilon(0.001));
    CHECK(start.despawn == doctest::Approx(120.488F).epsilon(0.001));

    const SpawnRing driving = pedestrianRing(81.0F);
    CHECK(driving.inner == doctest::Approx(91.878F).epsilon(0.001));
    CHECK(driving.outer == doctest::Approx(136.878F).epsilon(0.001));
    CHECK(driving.despawn == doctest::Approx(156.878F).epsilon(0.001));

    const SpawnRing far = pedestrianRing(1500.0F);
    CHECK(far.inner == doctest::Approx(300.0F));
    CHECK(far.outer == doctest::Approx(345.0F));
    CHECK(far.despawn == doctest::Approx(365.0F));
}

TEST_CASE("at play zooms, both rings start outside the view") {
    for (float distance = kCameraMinDistance; distance <= 280.0F; distance += 5.0F) {
        CAPTURE(distance);
        CHECK(trafficRing(distance).inner >= viewRadius(distance));
        CHECK(pedestrianRing(distance).inner >= viewRadius(distance));
    }
}

TEST_CASE("picks lie in the ring and on a line, and point along it") {
    const Lines lines = streetGrid();
    const SpawnSampler sampler{lines};
    Mulberry32 rng{7U};
    const Vec2 player{10.0F, -5.0F};
    const SpawnRing ring = trafficRing(45.0F);

    std::set<std::size_t> linesUsed;
    for (int i = 0; i < 1000; ++i) {
        const std::optional<SpawnSpot> spot = sampler.pick(player, ring.inner, ring.outer, rng, {});
        REQUIRE(spot.has_value());
        CAPTURE(i);
        CAPTURE(spot->point.x);
        CAPTURE(spot->point.y);

        const float d = distanceBetween(player, spot->point);
        CHECK(d >= ring.inner - 0.001F);
        CHECK(d <= ring.outer + 0.001F);

        REQUIRE(spot->line < lines.size());
        const std::vector<Vec2>& line = lines[spot->line];
        // The station leads back to the same point.
        const Vec2 there = pointAtStation(line, spot->station);
        CHECK(distanceBetween(there, spot->point) < 0.01F);

        CHECK(std::hypot(spot->direction.x, spot->direction.y) == doctest::Approx(1.0F));
        CHECK(followsLine(line, spot->point, spot->direction));
        linesUsed.insert(spot->line);
    }
    // The picks spread over many lines, not just one or two.
    CHECK(linesUsed.size() > 15);
}

TEST_CASE("a line twice as long gets about twice the picks") {
    const Lines lines = shortAndLong();
    const SpawnSampler sampler{lines};
    Mulberry32 rng{2024U};
    int shortPicks = 0;
    int longPicks = 0;
    for (int i = 0; i < 2000; ++i) {
        const std::optional<SpawnSpot> spot = sampler.pick({0.0F, 0.0F}, 50.0F, 150.0F, rng, {});
        REQUIRE(spot.has_value());
        if (spot->line == 0) {
            ++shortPicks;
        } else {
            ++longPicks;
        }
    }
    REQUIRE(shortPicks > 0);
    const double ratio = static_cast<double>(longPicks) / static_cast<double>(shortPicks);
    CAPTURE(shortPicks);
    CAPTURE(longPicks);
    CHECK(ratio >= 2.0 * 0.85);
    CHECK(ratio <= 2.0 * 1.15);
}

TEST_CASE("a pick gives up after 16 tries when every spot is blocked") {
    const Lines lines = shortAndLong();
    const SpawnSampler sampler{lines};
    Mulberry32 rng{5U};
    int asked = 0;
    const auto blockEverything = [&asked](Vec2 /*spot*/) {
        ++asked;
        return true;
    };
    CHECK_FALSE(sampler.pick({0.0F, 0.0F}, 50.0F, 150.0F, rng, blockEverything).has_value());
    // Both lines lie fully in the ring, so every try reaches `blocked`.
    CHECK(asked == kSpawnPickTries);
    CHECK(kSpawnPickTries == 16);
}

TEST_CASE("a ring with no lines in it gives no spot") {
    Mulberry32 rng{9U};

    SUBCASE("every line is far away") {
        const Lines lines{{{1000.0F, 0.0F}, {1100.0F, 0.0F}}};
        const SpawnSampler sampler{lines};
        CHECK_FALSE(sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, rng, {}).has_value());
    }
    SUBCASE("every line is inside the inner edge") {
        const Lines lines{{{0.0F, -10.0F}, {0.0F, 10.0F}}};
        const SpawnSampler sampler{lines};
        CHECK_FALSE(sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, rng, {}).has_value());
    }
    SUBCASE("there are no lines") {
        const SpawnSampler sampler{Lines{}};
        CHECK_FALSE(sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, rng, {}).has_value());
    }
    SUBCASE("lines with fewer than two points, or two equal points, have no length") {
        const Lines lines{{}, {{100.0F, 0.0F}}, {{100.0F, 0.0F}, {100.0F, 0.0F}}};
        const SpawnSampler sampler{lines};
        CHECK_FALSE(sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, rng, {}).has_value());
    }
    SUBCASE("a broken player position") {
        const SpawnSampler sampler{shortAndLong()};
        const float nan = std::numeric_limits<float>::quiet_NaN();
        CHECK_FALSE(sampler.pick({nan, 0.0F}, 50.0F, 150.0F, rng, {}).has_value());
    }
}

TEST_CASE("the same seed gives the same picks") {
    const Lines lines = streetGrid();
    const SpawnSampler sampler{lines};
    Mulberry32 first{1234U};
    Mulberry32 second{1234U};
    for (int i = 0; i < 200; ++i) {
        const std::optional<SpawnSpot> a = sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, first, {});
        const std::optional<SpawnSpot> b = sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, second, {});
        REQUIRE(a.has_value());
        REQUIRE(b.has_value());
        CHECK(a->line == b->line);
        CHECK(a->station == b->station);
        CHECK(a->point.x == b->point.x);
        CHECK(a->point.y == b->point.y);
        CHECK(a->direction.x == b->direction.x);
        CHECK(a->direction.y == b->direction.y);
    }

    // A different seed gives different picks.
    Mulberry32 other{4321U};
    Mulberry32 again{1234U};
    const std::optional<SpawnSpot> c = sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, other, {});
    const std::optional<SpawnSpot> d = sampler.pick({0.0F, 0.0F}, 70.0F, 150.0F, again, {});
    REQUIRE(c.has_value());
    REQUIRE(d.has_value());
    CHECK((c->point.x != d->point.x || c->point.y != d->point.y));
}

TEST_CASE("shouldDespawn removes things past the despawn radius") {
    const SpawnRing ring = trafficRing(45.0F); // despawn at 180 m
    const Vec2 player{1000.0F, 1000.0F};

    // Inside and right at the radius, a thing stays.
    CHECK_FALSE(shouldDespawn(player, player, ring));
    CHECK_FALSE(shouldDespawn({1100.0F, 1100.0F}, player, ring)); // about 141 m
    CHECK_FALSE(shouldDespawn({1180.0F, 1000.0F}, player, ring)); // exactly 180 m
    CHECK_FALSE(shouldDespawn({1000.0F, 820.0F}, player, ring));  // exactly 180 m south

    // Past it, a thing goes.
    CHECK(shouldDespawn({1180.5F, 1000.0F}, player, ring));
    CHECK(shouldDespawn({1000.0F, 700.0F}, player, ring));
    CHECK(shouldDespawn({1130.0F, 1130.0F}, player, ring)); // about 184 m

    // A broken position goes too.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    CHECK(shouldDespawn({nan, 1000.0F}, player, ring));
    CHECK(shouldDespawn({1000.0F, nan}, player, ring));
    CHECK(shouldDespawn({inf, 1000.0F}, player, ring));
    CHECK(shouldDespawn(player, {nan, nan}, ring));
}
