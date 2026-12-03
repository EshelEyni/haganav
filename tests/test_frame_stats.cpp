#include "core/frame_stats.hpp"

#include <doctest/doctest.h>

#include <limits>
#include <vector>

using haganav::core::computeFrameStats;
using haganav::core::FrameStats;
using haganav::core::toJson;

TEST_CASE("frame stats of an empty list are all zero") {
    const FrameStats stats = computeFrameStats({});
    CHECK(stats.frames == 0);
    CHECK(stats.medianMs == 0.0);
    CHECK(stats.p95Ms == 0.0);
    CHECK(stats.maxMs == 0.0);
}

TEST_CASE("one frame is its own median, p95 and max") {
    const std::vector<double> ms{4.5};
    const FrameStats stats = computeFrameStats(ms);
    CHECK(stats.frames == 1);
    CHECK(stats.medianMs == doctest::Approx(4.5));
    CHECK(stats.p95Ms == doctest::Approx(4.5));
    CHECK(stats.maxMs == doctest::Approx(4.5));
}

TEST_CASE("the median does not depend on the input order") {
    // An odd count: the middle value after sorting.
    const std::vector<double> odd{9.0, 1.0, 5.0};
    CHECK(computeFrameStats(odd).medianMs == doctest::Approx(5.0));
    // An even count: the mean of the two middle values.
    const std::vector<double> even{8.0, 2.0, 6.0, 4.0};
    CHECK(computeFrameStats(even).medianMs == doctest::Approx(5.0));
}

TEST_CASE("p95 uses the nearest rank") {
    // 1, 2, ..., 100 ms. Rank ceil(0.95 * 100) = 95 holds 95 ms.
    std::vector<double> hundred;
    for (int i = 1; i <= 100; ++i) {
        hundred.push_back(static_cast<double>(i));
    }
    const FrameStats stats = computeFrameStats(hundred);
    CHECK(stats.frames == 100);
    CHECK(stats.p95Ms == doctest::Approx(95.0));
    CHECK(stats.maxMs == doctest::Approx(100.0));
    CHECK(stats.medianMs == doctest::Approx(50.5));

    // 1, 2, ..., 20 ms. Rank ceil(0.95 * 20) = 19 holds 19 ms.
    const std::vector<double> twenty(hundred.begin(), hundred.begin() + 20);
    CHECK(computeFrameStats(twenty).p95Ms == doctest::Approx(19.0));

    // 1, 2, ..., 21 ms. Rank ceil(0.95 * 21) = ceil(19.95) = 20 holds 20 ms.
    const std::vector<double> twentyOne(hundred.begin(), hundred.begin() + 21);
    CHECK(computeFrameStats(twentyOne).p95Ms == doctest::Approx(20.0));
}

TEST_CASE("one slow frame shows in max and p95, not in the median") {
    std::vector<double> ms(19, 2.0);
    ms.push_back(50.0); // a hitch
    const FrameStats stats = computeFrameStats(ms);
    CHECK(stats.medianMs == doctest::Approx(2.0));
    CHECK(stats.p95Ms == doctest::Approx(2.0)); // rank 19 of 20 is still a fast frame
    CHECK(stats.maxMs == doctest::Approx(50.0));
}

TEST_CASE("frame times that are not finite are skipped") {
    const std::vector<double> ms{3.0, std::numeric_limits<double>::quiet_NaN(), 1.0,
                                 std::numeric_limits<double>::infinity()};
    const FrameStats stats = computeFrameStats(ms);
    CHECK(stats.frames == 2);
    CHECK(stats.medianMs == doctest::Approx(2.0));
    CHECK(stats.maxMs == doctest::Approx(3.0));
}

TEST_CASE("frame stats are written as one line of JSON") {
    FrameStats stats;
    stats.frames = 600;
    stats.medianMs = 2.1;
    stats.p95Ms = 2.875;
    stats.maxMs = 14.25;
    CHECK(toJson(stats) == R"({"frames":600,"median_ms":2.100,"p95_ms":2.875,"max_ms":14.250})");
}
