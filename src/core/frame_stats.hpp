#pragma once

#include <cstddef>
#include <span>
#include <string>

namespace haganav::core {

// A summary of measured frame times, in milliseconds.
// `--bench` prints it, so agents can compare the speed of two builds.
struct FrameStats {
    std::size_t frames = 0; // how many frame times the summary uses
    double medianMs = 0.0;  // half the frames were faster, half were slower
    double p95Ms = 0.0;     // 95% of the frames took this long or less
    double maxMs = 0.0;     // the slowest frame
};

// Summarizes a list of frame times in milliseconds.
// Values that are not finite (NaN or infinity) are skipped. An empty list
// gives all zeros.
// - The median is the middle value after sorting. With an even count, it is
//   the mean of the two middle values.
// - p95 uses the "nearest rank" rule: sort the n values and take the one at
//   rank ceil(0.95 * n), counting from 1. It is always a measured value.
[[nodiscard]] FrameStats computeFrameStats(std::span<const double> frameMs);

// One line of JSON, for example
// {"frames":600,"median_ms":2.104,"p95_ms":2.871,"max_ms":4.502}
[[nodiscard]] std::string toJson(const FrameStats& stats);

} // namespace haganav::core
