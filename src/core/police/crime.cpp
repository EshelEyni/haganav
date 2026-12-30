#include "core/police/crime.hpp"

#include <algorithm>

namespace haganav::core {

namespace {

struct CrimeRow {
    CrimeKind kind = CrimeKind::Shooting;
    CrimeRule rule;
};

// The numbers are from the plan of the milestone (#400).
constexpr std::array<CrimeRow, kCrimeKindCount> kCrimeRows{{
    {.kind = CrimeKind::Shooting,
     .rule = {.points = 10, .known = KnownBy::PoliceOrCaller, .repeatSteps = 5 * kSimHz}},
    {.kind = CrimeKind::HitCar,
     .rule = {.points = 5, .known = KnownBy::PoliceOrCaller, .repeatSteps = 2 * kSimHz}},
    {.kind = CrimeKind::HurtPerson, .rule = {.points = 15, .known = KnownBy::PoliceOrCaller}},
    {.kind = CrimeKind::KillPerson, .rule = {.points = 30, .known = KnownBy::PoliceOrCaller}},
    {.kind = CrimeKind::StealCar, .rule = {.points = 10, .known = KnownBy::PoliceOnly}},
    {.kind = CrimeKind::HurtOfficer, .rule = {.points = 40, .known = KnownBy::Always}},
    {.kind = CrimeKind::KillOfficer, .rule = {.points = 120, .known = KnownBy::Always}},
}};

// An enum class does not turn into a number by itself. The cast says that we
// want its place in the list.
constexpr std::size_t indexOf(CrimeKind kind) {
    return static_cast<std::size_t>(kind);
}

// ruleOf() finds a row by its place. So the rows must stand in the order of
// the enum. The compiler checks that here: a wrong order does not build.
constexpr bool rowsAreInOrder() {
    for (std::size_t i = 0; i < kCrimeRows.size(); ++i) {
        if (indexOf(kCrimeRows.at(i).kind) != i) {
            return false;
        }
    }
    return true;
}
static_assert(rowsAreInOrder());

} // namespace

CrimeRule ruleOf(CrimeKind kind) {
    return kCrimeRows.at(indexOf(kind)).rule;
}

bool RepeatTimes::counts(CrimeKind kind, std::uint64_t tick) const {
    const std::optional<std::uint64_t> last = last_.at(indexOf(kind));
    // Add to the old step instead of subtracting from the new one. These
    // numbers are unsigned: a difference below zero would become a huge one.
    return !last || tick >= *last + static_cast<std::uint64_t>(ruleOf(kind).repeatSteps);
}

void RepeatTimes::note(CrimeKind kind, std::uint64_t tick) {
    last_.at(indexOf(kind)) = tick;
}

void RepeatTimes::forget(const Crime& lost) {
    // A newer crime may have started the time again. Then it goes on.
    std::optional<std::uint64_t>& last = last_.at(indexOf(lost.kind));
    if (last == lost.tick) {
        last.reset();
    }
}

std::vector<std::uint32_t> closestWitnesses(std::span<const Witness> witnesses) {
    // Always sorted, and never longer than kMaxCallers + 1. That is less work
    // than sorting everybody on the street to use only three of them.
    std::vector<Witness> closest;
    for (const Witness& witness : witnesses) {
        // Go in front of the first one who is farther away. "<" and not "<="
        // keeps those with the same distance in the order of the list.
        const auto place = std::ranges::find_if(
            closest, [&](const Witness& other) { return witness.distance < other.distance; });
        closest.insert(place, witness);
        if (closest.size() > kMaxCallers) {
            closest.pop_back();
        }
    }

    std::vector<std::uint32_t> ids;
    ids.reserve(closest.size());
    for (const Witness& witness : closest) {
        ids.push_back(witness.id);
    }
    return ids;
}

bool Calls::add(const Crime& crime, std::span<const std::uint32_t> callers) {
    if (callers.empty()) {
        return false;
    }
    if (calls_.size() >= kMaxCalls) {
        ++refused_;
        return false;
    }
    const auto first = callers.first(std::min(callers.size(), kMaxCallers));
    calls_.push_back({.crime = crime, .callers = {first.begin(), first.end()}});
    return true;
}

std::vector<Crime> Calls::personDied(std::uint32_t id) {
    std::vector<Crime> lost;
    // The same person can be in more than one call.
    for (Call& call : calls_) {
        std::erase(call.callers, id);
        if (call.callers.empty()) {
            lost.push_back(call.crime);
        }
    }
    std::erase_if(calls_, [](const Call& call) { return call.callers.empty(); });
    stopped_ += static_cast<int>(lost.size());
    return lost;
}

int Calls::drop(CrimeKind kind) {
    const auto count = static_cast<int>(
        std::erase_if(calls_, [kind](const Call& call) { return call.crime.kind == kind; }));
    removed_ += count;
    return count;
}

void Calls::clear() {
    removed_ += static_cast<int>(calls_.size());
    calls_.clear();
}

std::vector<Crime> Calls::step() {
    std::vector<Crime> landed;
    for (Call& call : calls_) {
        --call.stepsLeft;
        if (call.stepsLeft <= 0) {
            landed.push_back(call.crime);
        }
    }
    std::erase_if(calls_, [](const Call& call) { return call.stepsLeft <= 0; });
    return landed;
}

CrimeFate judgeCrime(const Crime& crime, bool policeSaw, std::span<const Witness> witnesses,
                     Calls& calls, RepeatTimes& repeats) {
    const CrimeRule rule = ruleOf(crime.kind);
    if (policeSaw || rule.known == KnownBy::Always) {
        // The police see a shot, and a call about a shot just before it still
        // waits. Both are the same burst, so the call goes and this shot takes
        // its place. Without a repeat time, every crime is one of its own. A
        // killing that the police see must not wipe out the call about another.
        const bool replacesCall = rule.repeatSteps > 0 && calls.drop(crime.kind) > 0;
        if (!replacesCall && !repeats.counts(crime.kind, crime.tick)) {
            return CrimeFate::Repeated;
        }
        repeats.note(crime.kind, crime.tick);
        return CrimeFate::Seen;
    }
    if (!repeats.counts(crime.kind, crime.tick)) {
        return CrimeFate::Repeated;
    }
    if (rule.known == KnownBy::PoliceOnly || witnesses.empty()) {
        return CrimeFate::Unseen; // the repeat time does not start (see note())
    }
    // A refused call never lands. So the next crime of this kind must count.
    if (calls.add(crime, closestWitnesses(witnesses))) {
        repeats.note(crime.kind, crime.tick);
    }
    return CrimeFate::Called;
}

} // namespace haganav::core
