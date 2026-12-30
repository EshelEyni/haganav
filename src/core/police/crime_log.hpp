#pragma once

// A second count of the player's crimes (#410). World adds each crime here in
// the same moment as it writes it down for the police. The wanted rules never
// read this log. So the checks can compare two counts that do not know each
// other, and a mistake in one of them cannot hide in the other.

#include "core/police/crime.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <numeric>

namespace haganav::core {

class CrimeLog {
public:
    void note(CrimeKind kind) { ++counts_.at(static_cast<std::size_t>(kind)); }

    // How many crimes of this kind there have been since the world began.
    [[nodiscard]] std::uint64_t count(CrimeKind kind) const {
        return counts_.at(static_cast<std::size_t>(kind));
    }
    // How many there have been of all kinds together. Nobody has to know about
    // a crime for it to count here.
    [[nodiscard]] std::uint64_t total() const {
        return std::accumulate(counts_.begin(), counts_.end(), std::uint64_t{0});
    }

private:
    // One number for each kind. The index is the CrimeKind value.
    std::array<std::uint64_t, kCrimeKindCount> counts_{};
};

} // namespace haganav::core
