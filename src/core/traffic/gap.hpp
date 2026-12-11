#pragma once

// Gap keeping (#197): an AI car keeps a safe gap to whatever stands ahead of
// it: another car (AI, parked, or the player's), the player on foot, or a
// pedestrian.
//
// The car looks along its own path window (agent.hpp), not along its lane.
// The window holds the turns and lanes ahead, so the car also sees what
// waits around the next corner. And a car that is a little off its lane
// still looks where it will really drive.
//
// The "corridor" is the strip of ground the car will drive over: every
// point within kGapCorridorHalfWidth of the path, from the front bumper to
// gapLookAhead() meters ahead of it. Something counts as ahead when a part
// of it is inside the corridor. The "gap" is the distance along the path
// from the front bumper to the nearest such part.
//
// The speed rule: the car must always be able to stop kStandstillGap short
// of that part, where it is now. The traffic passes gap - kStandstillGap to
// the agent as its stop distance, and the driver (driver.hpp) slows down
// for it at kComfortBrake. A car that is already closer than
// kStandstillGap brakes fully until it stops.
//
// This is pure logic with no raylib and no Box2D.

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/traffic/path.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- The corridor -----------------------------------------------------------------

// Half the corridor's width: half a car, plus a little room. Beside a lane,
// a parked car keeps at least 1.125 m from the lane's line (#184), so it is
// never in the corridor. A car that sticks out into the lane is.
inline constexpr float kGapSideMargin = 0.15F; // meters
inline constexpr float kGapCorridorHalfWidth = kCarHalfSize.y + kGapSideMargin;

// How far ahead of the front bumper the car looks:
//   clamp(v^2 / (2 * kComfortBrake) + kGapLookAheadExtra, kMinGapLookAhead, kMaxGapLookAhead).
// The first part is the distance the car needs to stop at its gentle brake.
// The extra keeps room for kStandstillGap and the pedals' late reaction.
inline constexpr float kGapLookAheadExtra = 15.0F; // meters
inline constexpr float kMinGapLookAhead = 20.0F;   // meters
inline constexpr float kMaxGapLookAhead = 60.0F;   // meters

// --- The speed rule ---------------------------------------------------------------

// A stopped car stands this far behind what is ahead of it, in meters. The
// driver stops about 0.4 m short of its stop point (kStopMargin), so the
// bumper-to-bumper gap at rest is about 2.9 m.
inline constexpr float kStandstillGap = 2.5F;

// --- Blocked ----------------------------------------------------------------------
// A car that stands still behind something that does not move would wait
// there forever, as behind a car the player left across the lane. Most such
// cars drive around it (detour.hpp). One that cannot counts as "blocked"
// after kBlockedSeconds, and the traffic removes it once the player cannot
// see it (like a stranded car).

inline constexpr int kBlockedSeconds = 15;
inline constexpr int kBlockedSteps = kBlockedSeconds * kSimHz;

// A car waits "behind" an obstacle when the gap to it is at most this. A
// stopped car stands about kStandstillGap + 0.4 m back.
inline constexpr float kWaitGap = kStandstillGap + 1.5F; // meters

// An obstacle that moved less than this since the wait began did not move.
// A person who lies on the road or shifts from foot to foot stays the same
// obstacle.
inline constexpr float kWaitMoveTolerance = 0.5F; // meters

// The look-ahead for a car at `speed` meters per second (see above). A
// speed below zero counts as zero, and a NaN speed gives the longest look.
[[nodiscard]] float gapLookAhead(float speed);

// How far a car's front corners reach past the side of its corridor, in
// meters. The car's center is `lateral` meters to the side of its path, and
// its nose points `headingError` radians away from the path's direction
// (see headingError() in agent.hpp). A car on its line gives
// -kGapSideMargin: its sides are well inside. The answer does not know to
// which side the nose turns, so it takes the worse case: the nose turns the
// same way the car is off. A NaN gives NaN.
[[nodiscard]] float cornersOutside(float lateral, float headingError);

// The corridor ahead of one AI car, ready to measure gaps.
class GapCorridor {
public:
    // `path` is the car's path window and `position` its center. The car's
    // spot on the path is the closest point within `search`, as the agent
    // finds it (kSearchAhead in agent.hpp). The front bumper is
    // kCarHalfSize.x past that spot.
    //
    // The corridor is empty when the car is not on the path: the path has
    // no direction, the position is not finite, and so on. Nothing counts
    // as ahead of an empty corridor. The same goes for a look-ahead that is
    // not a finite number above zero.
    GapCorridor(std::span<const PathPoint> path, Vec2 position, PathRange search, float lookAhead);

    [[nodiscard]] bool empty() const { return segments_.empty(); }

    // The box around the corridor's middle line. A thing reaches into the
    // corridor only if its center is within kGapCorridorHalfWidth plus its
    // own reach (half its diagonal, or its radius) of this box. Use it to
    // pick the things worth a closer look.
    [[nodiscard]] const GrowingBox& bounds() const { return bounds_; }

    // The gap to a box, such as a car: from the front bumper, along the
    // path, to the nearest part of the box inside the corridor. 0 when the
    // box reaches into the corridor at the front bumper itself.
    // std::nullopt when no part of the box is in the corridor, or when the
    // box has a value that is not finite.
    [[nodiscard]] std::optional<float> gapTo(const TurnedBox& box) const;

    // The same for a circle, such as a person.
    [[nodiscard]] std::optional<float> gapTo(Vec2 center, float radius) const;

private:
    // One straight piece of the corridor's middle line.
    struct Segment {
        Vec2 start;
        Vec2 direction;       // one meter long
        float length = 0.0F;  // meters
        float station = 0.0F; // meters along the path to `start`
    };

    // Where a point lies, seen from the path.
    struct Spot {
        float station = 0.0F; // meters along the path to its closest point
        float lateral = 0.0F; // meters to the side, + on the left
        float squared = 0.0F; // its distance to the path, squared
    };

    // The point's spot on segments [first, last). The first segment of the
    // corridor goes on straight backward, and its last one straight forward,
    // so every point gets a spot.
    [[nodiscard]] Spot spotOf(Vec2 p, std::size_t first, std::size_t last) const;

    // The gap to a shape whose points are `spots`, in order around it. It
    // is convex, and its edges are straight between the spots.
    [[nodiscard]] std::optional<float> gapToShape(std::span<const Spot> spots) const;

    // The gap to the stretch of stations [low, high] inside the corridor.
    [[nodiscard]] std::optional<float> gapToStretch(float low, float high) const;

    std::vector<Segment> segments_;
    GrowingBox bounds_;
    float front_ = 0.0F; // the front bumper's station
    float end_ = 0.0F;   // the station where the look-ahead ends
};

// The cell size of CarGrid, in meters.
inline constexpr float kCarGridCellSize = 16.0F;

// The active cars, filed in square cells by their centers, so an AI car
// only looks at the cars near its corridor.
//
// The city holds thousands of parked cars, and they rarely move. So the
// grid keeps each car in its cell, and update() only moves the cars that
// moved since the last update.
class CarGrid {
public:
    // A grid that covers `area`. A car outside it goes into the nearest
    // edge cell, so it is still found.
    explicit CarGrid(const GrowingBox& area);

    // Files each active car with a finite place in the cell of its center.
    // It takes out the cars that are no longer active, and moves the ones
    // whose center moved.
    void update(const Cars& cars);

    // The index of every filed car whose center lies in a cell that `box`
    // touches. A car farther than a cell from the box is never listed. The
    // list may hold cars a little outside the box: check them.
    void carsNear(const GrowingBox& box, std::vector<std::size_t>& found) const;

private:
    using Cell = std::vector<std::size_t>;

    GridIndex<Cell> grid_;
    // For each car: the place where it is filed, or std::nullopt if it is
    // not in the grid.
    std::vector<std::optional<Vec2>> filedAt_;
};

// The nearest thing ahead of a car.
struct Obstacle {
    float gap = 0.0F; // meters, see GapCorridor::gapTo()
    Vec2 center;      // its center, to tell whether it moves
    // Its index in Cars when it is a car, so the traffic can ask whether
    // it stands still for good (detour.hpp). std::nullopt for anything
    // else.
    std::optional<std::size_t> car;
};

// How long a car has stood still behind the same obstacle.
struct StandingWait {
    int steps = 0;   // 0 while the car is not waiting
    Vec2 obstacleAt; // where the obstacle stood when the wait began
};

// Moves the wait on by one step. `standing` is true when the car stands
// still, and `nearest` is the nearest obstacle ahead of it, if any. The car
// waits while it stands still with that obstacle within kWaitGap. The wait
// grows by a step while the obstacle stays within kWaitMoveTolerance of
// where it stood when the wait began. An obstacle that moved farther starts
// a new wait. A car that does not wait has a wait of 0 steps.
void noteWait(StandingWait& wait, bool standing, const std::optional<Obstacle>& nearest);

// True once the car has waited kBlockedSteps behind an obstacle that did
// not move.
[[nodiscard]] inline bool isBlocked(const StandingWait& wait) {
    return wait.steps >= kBlockedSteps;
}

} // namespace haganav::core
