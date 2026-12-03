#include "core/frame_stats.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>
#include <vector>

namespace haganav::core {

FrameStats computeFrameStats(std::span<const double> frameMs) {
    // Sort a copy. The span is only a view of the caller's numbers, and the
    // caller may still want them in the order the frames were drawn.
    std::vector<double> sorted;
    sorted.reserve(frameMs.size());
    // NaN breaks sorting: it is neither smaller nor larger than any number.
    std::ranges::copy_if(frameMs, std::back_inserter(sorted),
                         [](double ms) { return std::isfinite(ms); });

    FrameStats stats;
    stats.frames = sorted.size();
    if (sorted.empty()) {
        return stats;
    }
    std::ranges::sort(sorted);

    const std::size_t count = sorted.size();
    const std::size_t middle = count / 2;
    stats.medianMs =
        (count % 2 == 1) ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2.0;

    // The rank is ceil(0.95 * count), done in whole numbers. Floating-point
    // math can land a hair above a whole number, and ceil() would then pick
    // one rank too far. Adding 99 before dividing by 100 rounds up instead.
    const std::size_t rank = ((95 * count) + 99) / 100;
    stats.p95Ms = sorted[rank - 1]; // ranks count from 1, indexes from 0
    stats.maxMs = sorted.back();
    return stats;
}

std::string toJson(const FrameStats& stats) {
    // In std::format, "{{" and "}}" print a plain "{" and "}".
    return std::format(R"({{"frames":{},"median_ms":{:.3f},"p95_ms":{:.3f},"max_ms":{:.3f}}})",
                       stats.frames, stats.medianMs, stats.p95Ms, stats.maxMs);
}

} // namespace haganav::core
