#include "core/map/street_index.hpp"
#include "core/text/bidi.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

Road road(std::string name, std::vector<Vec2> points) {
    Road r;
    r.kind = "residential";
    r.width = 6.0F;
    r.drivable = true;
    r.nameHe = std::move(name);
    r.points = std::move(points);
    return r;
}

const std::string kHerzl = encodeUtf8(U"הרצל");
const std::string kZayit = encodeUtf8(U"זית");

// The nearest named road, found the slow way: test every segment.
// Ties go to the lower road index, the same rule StreetIndex uses.
std::optional<NearestStreet> bruteForce(const CityMap& map, Vec2 p, float maxDistance) {
    std::optional<NearestStreet> best;
    for (std::size_t i = 0; i < map.roads.size(); ++i) {
        if (map.roads[i].nameHe.empty()) {
            continue;
        }
        const std::vector<Vec2>& pts = map.roads[i].points;
        for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
            const float d = distanceToSegment(p, pts[j], pts[j + 1]);
            const bool better =
                !best || d < best->distance || (d == best->distance && i < best->road);
            if (d <= maxDistance && better) {
                best = NearestStreet{i, d};
            }
        }
    }
    return best;
}

} // namespace

TEST_CASE("distance to a segment uses the closest point, ends included") {
    const Vec2 a{0, 0};
    const Vec2 b{10, 0};
    CHECK(distanceToSegment({5, 3}, a, b) == doctest::Approx(3.0));  // beside the middle
    CHECK(distanceToSegment({-3, 4}, a, b) == doctest::Approx(5.0)); // past the start
    CHECK(distanceToSegment({13, 4}, a, b) == doctest::Approx(5.0)); // past the end
    CHECK(distanceToSegment({5, 0}, a, b) == doctest::Approx(0.0));  // on it
    // A segment with no length is just a point.
    CHECK(distanceToSegment({3, 4}, a, a) == doctest::Approx(5.0));
}

TEST_CASE("a point on a street finds that street") {
    CityMap map;
    map.roads.push_back(road(kHerzl, {{0, 0}, {100, 0}, {100, 100}}));
    const StreetIndex index(map);
    CHECK(index.segmentCount() == 2);

    const std::optional<NearestStreet> onFirst = index.nearest({40, 0}, kStreetNearbyDistance);
    REQUIRE(onFirst);
    CHECK(onFirst->road == 0);
    CHECK(onFirst->distance == doctest::Approx(0.0));

    const std::optional<NearestStreet> nearCorner = index.nearest({98, 60}, kStreetNearbyDistance);
    REQUIRE(nearCorner);
    CHECK(nearCorner->distance == doctest::Approx(2.0));
}

TEST_CASE("between two streets, the closer one wins") {
    CityMap map;
    map.roads.push_back(road(kHerzl, {{0, 0}, {200, 0}}));   // along y = 0
    map.roads.push_back(road(kZayit, {{0, 30}, {200, 30}})); // along y = 30
    const StreetIndex index(map);

    const std::optional<NearestStreet> low = index.nearest({50, 10}, kStreetNearbyDistance);
    REQUIRE(low);
    CHECK(low->road == 0);
    CHECK(low->distance == doctest::Approx(10.0));

    const std::optional<NearestStreet> high = index.nearest({50, 21}, kStreetNearbyDistance);
    REQUIRE(high);
    CHECK(high->road == 1);
    CHECK(high->distance == doctest::Approx(9.0));

    // Exactly halfway, the lower road index wins, so the answer is stable.
    const std::optional<NearestStreet> middle = index.nearest({50, 15}, kStreetNearbyDistance);
    REQUIRE(middle);
    CHECK(middle->road == 0);
}

TEST_CASE("no named street nearby gives no answer") {
    CityMap map;
    map.roads.push_back(road(kHerzl, {{0, 0}, {100, 0}}));
    // An unnamed road right under the point does not count.
    map.roads.push_back(road("", {{0, 200}, {100, 200}}));
    const StreetIndex index(map);
    CHECK(index.segmentCount() == 1);

    CHECK_FALSE(index.nearest({50, 200}, kStreetNearbyDistance));
    CHECK_FALSE(index.nearest({50, kStreetNearbyDistance + 1.0F}, kStreetNearbyDistance));
    // Far outside the grid, in every direction.
    CHECK_FALSE(index.nearest({-5000, -5000}, kStreetNearbyDistance));
    CHECK_FALSE(index.nearest({5000, 5000}, kStreetNearbyDistance));
    // But a wider search reaches the named road.
    const std::optional<NearestStreet> wide = index.nearest({50, 200}, 250.0F);
    REQUIRE(wide);
    CHECK(wide->road == 0);
}

TEST_CASE("a point just outside the grid still finds a street at its edge") {
    CityMap map;
    map.roads.push_back(road(kHerzl, {{0, 0}, {100, 0}}));
    const StreetIndex index(map);
    const std::optional<NearestStreet> south = index.nearest({50, -20}, kStreetNearbyDistance);
    REQUIRE(south);
    CHECK(south->distance == doctest::Approx(20.0));
    const std::optional<NearestStreet> west = index.nearest({-30, 0}, kStreetNearbyDistance);
    REQUIRE(west);
    CHECK(west->distance == doctest::Approx(30.0));
}

TEST_CASE("a long segment is found far from both of its ends") {
    CityMap map;
    // 2 km long and diagonal, so it crosses many grid cells.
    map.roads.push_back(road(kHerzl, {{0, 0}, {2000, 2000}}));
    // A short street far away makes the grid big.
    map.roads.push_back(road(kZayit, {{0, 1900}, {10, 1900}}));
    const StreetIndex index(map);
    const std::optional<NearestStreet> found = index.nearest({1003, 997}, kStreetNearbyDistance);
    REQUIRE(found);
    CHECK(found->road == 0);
    CHECK(found->distance == doctest::Approx(std::sqrt(18.0)).epsilon(0.001));
}

TEST_CASE("an empty map or a bad query finds nothing") {
    const CityMap empty;
    const StreetIndex none(empty);
    CHECK(none.segmentCount() == 0);
    CHECK_FALSE(none.nearest({0, 0}, 1000.0F));

    CityMap map;
    map.roads.push_back(road(kHerzl, {{0, 0}, {100, 0}}));
    const StreetIndex index(map);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(index.nearest({nan, 0}, kStreetNearbyDistance));
    CHECK_FALSE(index.nearest({50, 0}, nan));
    CHECK_FALSE(index.nearest({50, 0}, -1.0F));
    // An endless search radius is fine: it just checks every cell.
    const std::optional<NearestStreet> all =
        index.nearest({50, 900}, std::numeric_limits<float>::infinity());
    REQUIRE(all);
    CHECK(all->distance == doctest::Approx(900.0));
}

TEST_CASE("the grid gives the same answers as checking every segment") {
    // A small fake town: a grid of streets, some of them unnamed, at odd angles.
    CityMap map;
    for (int i = 0; i < 12; ++i) {
        const auto offset = static_cast<float>(i) * 83.0F;
        map.roads.push_back(road(i % 3 == 0 ? "" : kHerzl, {{0, offset}, {900, offset + 40}}));
        map.roads.push_back(road(i % 4 == 0 ? "" : kZayit, {{offset, 0}, {offset - 30, 950}}));
    }
    const StreetIndex index(map, 37.0F);

    // A fixed-seed pseudo-random walk over the town (a linear congruential
    // generator), so the test is the same on every run.
    std::uint32_t state = 12345;
    const auto next = [&state] {
        state = (state * 1664525U) + 1013904223U;
        return static_cast<float>(state >> 8U) / static_cast<float>(1U << 24U);
    };
    for (int i = 0; i < 500; ++i) {
        const Vec2 p{(next() * 1100.0F) - 100.0F, (next() * 1100.0F) - 100.0F};
        const float maxDistance = next() * 80.0F;
        const std::optional<NearestStreet> fast = index.nearest(p, maxDistance);
        const std::optional<NearestStreet> slow = bruteForce(map, p, maxDistance);
        REQUIRE(fast.has_value() == slow.has_value());
        if (fast) {
            // Both use distanceToSegment on the same numbers, so the
            // distances match exactly, and so does the tie rule.
            CHECK(fast->road == slow->road);
            CHECK(fast->distance == slow->distance);
        }
    }
}
