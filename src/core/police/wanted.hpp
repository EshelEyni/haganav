#pragma once

// The wanted level, and how a chase starts, turns into a search, and ends
// (#407). A crime adds points, and the points give a level from 1 to 5. The
// player gets away by staying out of the police's sight for long enough.
//
// This is pure logic with no Box2D, no raylib and no random numbers. The world
// finds out who sees the player. These rules say what follows.

#include "core/fixed_timestep.hpp"
#include "core/math.hpp"
#include "core/police/crime.hpp"
#include "core/police/orders.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace haganav::core {

// --- The levels ---------------------------------------------------------------------

inline constexpr int kMaxLevel = 5;

// One number for each level. The first one is for level 0: nobody is wanted.
using LevelTable = std::array<int, kMaxLevel + 1>;

inline constexpr LevelTable kLevelPoints{0, 1, 40, 120, 240, 400}; // where a level starts
inline constexpr LevelTable kChaseCars{0, 1, 2, 3, 5, 7};          // police cars that chase
inline constexpr LevelTable kMaxShooters{0, 0, 0, 2, 3, 4};        // officers who may shoot at once
// How long the player must stay out of sight. It counts from the last look, so
// the steps of kSightMemorySteps are part of it.
inline constexpr LevelTable kHidingSteps{0,           10 * kSimHz, 15 * kSimHz,
                                         20 * kSimHz, 30 * kSimHz, 40 * kSimHz};

inline constexpr int kMaxPoints = kLevelPoints.back(); // the points stop here

[[nodiscard]] int levelOf(int points);

// The entry of a table for a level. A level below 0 counts as 0, and one above
// kMaxLevel as kMaxLevel.
[[nodiscard]] int atLevel(const LevelTable& table, int level);

// --- The chase ----------------------------------------------------------------------

// So long after they lost sight, the police still know where the player is.
inline constexpr int kSightMemorySteps = 3 * kSimHz / 2;
// A search waits this long for the first police to come. Then the player's
// hiding time runs also without them.
inline constexpr int kArrivalSteps = 30 * kSimHz;
// The police know a player in another car only from this close, in meters.
inline constexpr float kDisguisedSight = 15.0F;

// What the police know, and how long the player has been hiding. `Wanted{}`
// means that nobody looks for the player.
struct Wanted {
    int points = 0;
    ChasePhase phase = ChasePhase::None;
    // The last place that the police know of. In a chase, it follows the player.
    Vec2 lastSeen;
    std::uint64_t lastSeenTick = 0;
    std::optional<std::size_t> car; // what the player drove there, if anything
    int unseenSteps = 0;            // since the last look. Two a step while disguised.
    bool policeArrived = false;     // at lastSeen. Only then does hiding count.
    int arrivalSteps = 0;           // how long the search has waited for them

    [[nodiscard]] int level() const { return levelOf(points); }
};

// What the world tells stepWanted() about this step.
struct WantedInput {
    bool seen = false;          // some police see the player. The world uses sightCap() for it.
    bool policeAtScene = false; // some police are close to lastSeen
    // Every police slot is taken by a car without a crew, so no police can
    // come. Then no hiding time runs. Else a player could end a chase by
    // killing crews and standing still.
    bool policeBlocked = false;
    Vec2 player;
    std::optional<std::size_t> carNow; // the car the player sits in, if any
    std::uint64_t tick = 0;
};

// The police learn of a crime: they saw it, or a call landed. It adds the
// points. If nobody looked for the player yet, a search starts there. In a
// search, a crime newer than the last look moves the search to its place, and
// the hiding starts again. An old call never moves it. In a chase, the police
// know where the player is, so the place does not matter.
void learnOf(Wanted& wanted, const Crime& crime);

// Runs one simulation step. It does nothing while nobody looks for the player.
void stepWanted(Wanted& wanted, const WantedInput& input);

// True in a search while the player sits in a car that the police do not look
// for. Getting out to walk is no disguise: the police know the player's face.
[[nodiscard]] bool isDisguised(const Wanted& wanted, std::optional<std::size_t> carNow);

// How far the police can know the player, in meters: kDisguisedSight, or
// infinity if there is no limit but their own eyes.
[[nodiscard]] float sightCap(const Wanted& wanted, std::optional<std::size_t> carNow);

} // namespace haganav::core
