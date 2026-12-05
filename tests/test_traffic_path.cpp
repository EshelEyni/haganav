#include "core/traffic/path.hpp"

#include <doctest/doctest.h>

#include <limits>
#include <optional>
#include <span>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// An L-shaped path: 10 m east, then 5 m north. The caps fall from 10 to
// 4 m/s on the way.
const std::vector<PathPoint> kElbow{
    {.point = {0.0F, 0.0F}, .maxSpeed = 10.0F},
    {.point = {10.0F, 0.0F}, .maxSpeed = 6.0F},
    {.point = {10.0F, 5.0F}, .maxSpeed = 4.0F},
};

void checkPoint(Vec2 actual, Vec2 expected) {
    CHECK(actual.x == doctest::Approx(expected.x));
    CHECK(actual.y == doctest::Approx(expected.y));
}

} // namespace

TEST_CASE("pathLength adds up the segments") {
    CHECK(pathLength(kElbow) == doctest::Approx(15.0F));
    CHECK(pathLength(std::span<const PathPoint>{}) == 0.0F);
    CHECK(pathLength(std::span(kElbow).first(1)) == 0.0F);
}

TEST_CASE("pointAlongPath walks the segments and goes on straight past the ends") {
    checkPoint(pointAlongPath(kElbow, 0.0F), {0.0F, 0.0F});
    checkPoint(pointAlongPath(kElbow, 4.0F), {4.0F, 0.0F});
    checkPoint(pointAlongPath(kElbow, 12.0F), {10.0F, 2.0F});
    checkPoint(pointAlongPath(kElbow, 15.0F), {10.0F, 5.0F});
    // Past the last point, along the last segment (north).
    checkPoint(pointAlongPath(kElbow, 18.0F), {10.0F, 8.0F});
    // Before the first point, back along the first segment (west).
    checkPoint(pointAlongPath(kElbow, -2.0F), {-2.0F, 0.0F});
}

TEST_CASE("pointAlongPath copes with paths that have no length") {
    checkPoint(pointAlongPath(std::span<const PathPoint>{}, 3.0F), {0.0F, 0.0F});
    const std::vector<PathPoint> one{{.point = {2.0F, 3.0F}, .maxSpeed = 5.0F}};
    checkPoint(pointAlongPath(one, 3.0F), {2.0F, 3.0F});
    // A repeated point makes a segment with no length. It is skipped.
    const std::vector<PathPoint> repeated{
        {.point = {0.0F, 0.0F}, .maxSpeed = 5.0F},
        {.point = {0.0F, 0.0F}, .maxSpeed = 5.0F},
        {.point = {0.0F, 4.0F}, .maxSpeed = 5.0F},
        {.point = {0.0F, 4.0F}, .maxSpeed = 5.0F},
    };
    checkPoint(pointAlongPath(repeated, 1.0F), {0.0F, 1.0F});
    checkPoint(pointAlongPath(repeated, 6.0F), {0.0F, 6.0F});
    checkPoint(pointAlongPath(repeated, -1.0F), {0.0F, -1.0F});
}

TEST_CASE("closestOnPath gives the distance, the side and the cap") {
    // 1 m north of the first segment: on the left, looking east.
    const std::optional<PathProjection> left = closestOnPath(kElbow, {4.0F, 1.0F});
    REQUIRE(left);
    checkPoint(left->point, {4.0F, 0.0F});
    CHECK(left->distance == doctest::Approx(4.0F));
    CHECK(left->lateralError == doctest::Approx(1.0F));
    // The cap 40% of the way from 10 to 6 m/s.
    CHECK(left->maxSpeed == doctest::Approx(8.4F));

    // East of the second segment: on the right, looking north.
    const std::optional<PathProjection> right = closestOnPath(kElbow, {12.0F, 3.0F});
    REQUIRE(right);
    checkPoint(right->point, {10.0F, 3.0F});
    CHECK(right->distance == doctest::Approx(13.0F));
    CHECK(right->lateralError == doctest::Approx(-2.0F));
}

TEST_CASE("closestOnPath goes on straight past the path's ends") {
    // 3 m past the last point, and 1 m to the west (the left).
    const std::optional<PathProjection> past = closestOnPath(kElbow, {9.0F, 8.0F});
    REQUIRE(past);
    CHECK(past->distance == doctest::Approx(18.0F));
    CHECK(past->lateralError == doctest::Approx(1.0F));
    CHECK(past->maxSpeed == doctest::Approx(4.0F));

    // 2 m before the first point.
    const std::optional<PathProjection> before = closestOnPath(kElbow, {-2.0F, 0.0F});
    REQUIRE(before);
    CHECK(before->distance == doctest::Approx(-2.0F));
    CHECK(before->lateralError == doctest::Approx(0.0F));
    CHECK(before->maxSpeed == doctest::Approx(10.0F));
}

TEST_CASE("closestOnPath with a range looks only in that stretch of the path") {
    // A hairpin: 10 m east, 2 m north, and 10 m back west.
    const std::vector<PathPoint> hairpin{
        {.point = {0.0F, 0.0F}, .maxSpeed = 5.0F},
        {.point = {10.0F, 0.0F}, .maxSpeed = 5.0F},
        {.point = {10.0F, 2.0F}, .maxSpeed = 5.0F},
        {.point = {0.0F, 2.0F}, .maxSpeed = 5.0F},
    };
    // 1.2 m north of the first leg is 0.8 m south of the way back. The
    // whole path puts it on the way back, 17 m along.
    const Vec2 position{5.0F, 1.2F};
    const std::optional<PathProjection> whole = closestOnPath(hairpin, position);
    REQUIRE(whole);
    CHECK(whole->distance == doctest::Approx(17.0F));
    // A search from 3 to 8 m keeps it on the first leg, 1.2 m to the left.
    const std::optional<PathProjection> local =
        closestOnPath(hairpin, position, {.from = 3.0F, .to = 8.0F});
    REQUIRE(local);
    checkPoint(local->point, {5.0F, 0.0F});
    CHECK(local->distance == doctest::Approx(5.0F));
    CHECK(local->lateralError == doctest::Approx(1.2F));

    // The closest point stays inside the range, even when the position is
    // beyond it.
    const std::optional<PathProjection> clamped =
        closestOnPath(hairpin, position, {.from = 0.0F, .to = 2.0F});
    REQUIRE(clamped);
    checkPoint(clamped->point, {2.0F, 0.0F});
    CHECK(clamped->distance == doctest::Approx(2.0F));

    // A range past an end takes in the straight line past that end.
    const std::optional<PathProjection> past =
        closestOnPath(kElbow, {9.0F, 8.0F}, {.from = 16.0F, .to = 20.0F});
    REQUIRE(past);
    CHECK(past->distance == doctest::Approx(18.0F));
    const std::optional<PathProjection> before =
        closestOnPath(kElbow, {-2.0F, 0.0F}, {.from = -5.0F, .to = -1.0F});
    REQUIRE(before);
    CHECK(before->distance == doctest::Approx(-2.0F));

    // An empty range, or one with a NaN end, finds nothing.
    CHECK_FALSE(closestOnPath(kElbow, {4.0F, 1.0F}, {.from = 5.0F, .to = 4.0F}));
    CHECK_FALSE(closestOnPath(kElbow, {4.0F, 1.0F}, {.from = kNaN, .to = 4.0F}));
    CHECK_FALSE(closestOnPath(kElbow, {4.0F, 1.0F}, {.from = 0.0F, .to = kNaN}));
}

TEST_CASE("closestOnPath gives nothing for a path with no direction or a NaN") {
    CHECK_FALSE(closestOnPath(std::span<const PathPoint>{}, {0.0F, 0.0F}));
    const std::vector<PathPoint> one{{.point = {2.0F, 3.0F}, .maxSpeed = 5.0F}};
    CHECK_FALSE(closestOnPath(one, {0.0F, 0.0F}));
    const std::vector<PathPoint> same{
        {.point = {2.0F, 3.0F}, .maxSpeed = 5.0F},
        {.point = {2.0F, 3.0F}, .maxSpeed = 5.0F},
    };
    CHECK_FALSE(closestOnPath(same, {0.0F, 0.0F}));
    CHECK_FALSE(closestOnPath(kElbow, {kNaN, 0.0F}));
    std::vector<PathPoint> broken = kElbow;
    broken[1].point.y = kNaN;
    CHECK_FALSE(closestOnPath(broken, {4.0F, 1.0F}));
}

TEST_CASE("closestOnPath gives nothing for a speed cap that is not finite") {
    // The cap between two points is lerp(a, b, t) = a + (b - a) * t. With an
    // infinite cap, b - a is inf - inf, which is NaN. So caps must be finite.
    for (const float badCap : {kNaN, kInf, -kInf}) {
        CAPTURE(badCap);
        std::vector<PathPoint> broken = kElbow;
        broken[1].maxSpeed = badCap;
        CHECK_FALSE(closestOnPath(broken, {4.0F, 1.0F}));
    }
}

TEST_CASE("closestOnPath gives nothing for a position too far away to measure") {
    // The squared distance, about 1e60, does not fit in a float.
    CHECK_FALSE(closestOnPath(kElbow, {1e30F, 1e30F}));
}
