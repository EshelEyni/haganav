#include "core/police/wanted.hpp"

#include <algorithm>
#include <limits>

namespace haganav::core {

namespace {

// levelOf() stops at the first level that is too high. So the points must
// rise from level to level. The compiler checks that here.
static_assert(std::ranges::is_sorted(kLevelPoints));

// The police know that the player was here in this step, and in which car.
void setLastSeen(Wanted& wanted, Vec2 place, std::optional<std::size_t> car, std::uint64_t tick) {
    wanted.lastSeen = place;
    wanted.lastSeenTick = tick;
    wanted.car = car;
}

// A search around the place of a crime. No police are there yet.
void startSearch(Wanted& wanted, const Crime& crime) {
    wanted.phase = ChasePhase::Search;
    setLastSeen(wanted, crime.at, crime.car, crime.tick);
    wanted.unseenSteps = 0;
    wanted.policeArrived = false;
    wanted.arrivalSteps = 0;
}

// One step of a search in which nobody sees the player.
void stepSearch(Wanted& wanted, const WantedInput& input) {
    if (input.policeAtScene) {
        wanted.policeArrived = true;
    }
    if (input.policeBlocked) {
        return;
    }
    if (!wanted.policeArrived) {
        ++wanted.arrivalSteps;
        wanted.policeArrived = wanted.arrivalSteps >= kArrivalSteps;
    }
    if (wanted.policeArrived) {
        wanted.unseenSteps += isDisguised(wanted, input.carNow) ? 2 : 1;
    }
    // ">=" and not "==": two at a time can jump over the exact number.
    if (wanted.unseenSteps >= atLevel(kHidingSteps, wanted.level())) {
        wanted = Wanted{}; // the player got away
    }
}

} // namespace

int levelOf(int points) {
    int level = 0;
    while (level < kMaxLevel && points >= atLevel(kLevelPoints, level + 1)) {
        ++level;
    }
    return level;
}

int atLevel(const LevelTable& table, int level) {
    return table.at(static_cast<std::size_t>(std::clamp(level, 0, kMaxLevel)));
}

void learnOf(Wanted& wanted, const Crime& crime) {
    wanted.points = std::min(wanted.points + ruleOf(crime.kind).points, kMaxPoints);
    const bool isNews = wanted.phase == ChasePhase::Search && crime.tick > wanted.lastSeenTick;
    if (wanted.phase == ChasePhase::None || isNews) {
        startSearch(wanted, crime);
    }
}

void stepWanted(Wanted& wanted, const WantedInput& input) {
    if (wanted.phase == ChasePhase::None) {
        return;
    }
    if (input.seen) {
        wanted.phase = ChasePhase::Chase;
        wanted.unseenSteps = 0;
        setLastSeen(wanted, input.player, input.carNow, input.tick);
        return;
    }
    if (wanted.phase == ChasePhase::Chase) {
        // This is what the police remember, and no hiding yet. So it runs also
        // while policeBlocked is true. Else they would follow the player for
        // good, with nobody left to look.
        if (wanted.unseenSteps < kSightMemorySteps) {
            ++wanted.unseenSteps;
            // The tick moves along with the place. So a call about a crime
            // from these steps cannot pull the search back to an older place.
            setLastSeen(wanted, input.player, input.carNow, input.tick);
            return;
        }
        wanted.phase = ChasePhase::Search;
        wanted.policeArrived = true; // they were just there
    }
    stepSearch(wanted, input);
}

bool isDisguised(const Wanted& wanted, std::optional<std::size_t> carNow) {
    return wanted.phase == ChasePhase::Search && carNow.has_value() && carNow != wanted.car;
}

float sightCap(const Wanted& wanted, std::optional<std::size_t> carNow) {
    return isDisguised(wanted, carNow) ? kDisguisedSight : std::numeric_limits<float>::infinity();
}

} // namespace haganav::core
