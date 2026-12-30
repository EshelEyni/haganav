#pragma once

// A second count of the player's crimes (#410). World adds each crime here in
// the same moment as it writes it down for the police. The wanted rules never
// read this log. So the checks can compare two counts that do not know each
// other, and a mistake in one of them cannot hide in the other.
//
// Since #416, it also counts what became of each crime (see CrimeFate), and the
// points that the police gave in the chase that runs now.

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

    // What became of a crime that note() counted. Call it once for each.
    void settle(CrimeKind kind, CrimeFate fate) {
        ++fates_.at(static_cast<std::size_t>(fate));
        if (fate == CrimeFate::Seen) {
            chasePoints_ += ruleOf(kind).points;
        }
    }
    // The call about a crime landed, so the police know about it now.
    void callLanded(CrimeKind kind) {
        ++landed_;
        chasePoints_ += ruleOf(kind).points;
    }
    [[nodiscard]] std::uint64_t count(CrimeFate fate) const {
        return fates_.at(static_cast<std::size_t>(fate));
    }
    [[nodiscard]] std::uint64_t callsLanded() const { return landed_; }

    // All the points since the chase began. Unlike Wanted::points, this sum
    // has no upper limit. 0 while no chase runs.
    [[nodiscard]] int chasePoints() const { return chasePoints_; }
    // A chase that starts with these points and without a crime (see
    // World::startWanted()).
    void startChase(int points) { chasePoints_ = points; }
    void endChase() { chasePoints_ = 0; }

private:
    // One number for each kind. The index is the CrimeKind value.
    std::array<std::uint64_t, kCrimeKindCount> counts_{};
    std::array<std::uint64_t, kCrimeFateCount> fates_{}; // the index is the CrimeFate value
    std::uint64_t landed_ = 0;
    int chasePoints_ = 0;
};

} // namespace haganav::core
