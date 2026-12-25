#pragma once

// A traffic agent: the mind of one AI car. It keeps a path ahead of the car,
// picks the next road at each junction (routes.hpp), and turns the path
// into pedals with the traffic driver (driver.hpp).
//
// The path is a "window": a short stretch of the car's route, from a little
// behind the car to a good way ahead of it. As the car drives on, the agent
// drops the path behind it and adds the next turn and lane ahead. So the
// path never runs out, and it never grows long.
//
// When something knocks the car off its lane, the agent gives up: the car
// is "stranded". A stranded car holds still. It drives back onto its lane
// when the way is clear (detour.hpp, #236). Otherwise the world removes it
// once the player cannot see it (#195).
//
// This is pure logic with no raylib and no Box2D.

#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/input.hpp"
#include "core/math.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- The path window ----------------------------------------------------------

// The window keeps this much path behind the car. It drops points farther back.
inline constexpr float kWindowBehind = 10.0F; // meters

// The window reaches kWindowAheadBase + kWindowAheadPerSpeed * speed ahead of
// the car, and never less than kMinWindowAhead. A car at 30 m/s needs about
// 130 m to brake to a stop at kComfortBrake, and this gives it 140 m. The
// junction rules may ask for more (growWindow()).
inline constexpr float kMinWindowAhead = 60.0F;     // meters
inline constexpr float kWindowAheadBase = 20.0F;    // meters
inline constexpr float kWindowAheadPerSpeed = 4.0F; // meters per (m/s), so seconds

// --- The car's spot on the path -----------------------------------------------
// Each step, the agent looks for the car on the path only near its spot from
// the step before: from kSearchBehind behind it to kSearchAhead ahead of it.
// On a small block, the window can loop back through the junction the car
// is on. A search of the whole window could then put the car on the later
// pass, a lap ahead, and the agent would drop the lap in between. A car at
// top speed moves about 0.5 m in a step, so the search has room to spare.
inline constexpr float kSearchBehind = 2.0F; // meters
inline constexpr float kSearchAhead = 5.0F;  // meters

// --- Stranded -----------------------------------------------------------------
// A car is stranded when it is more than kStrandedOffset from its spot on the
// path, or its nose points more than kStrandedHeadingDegrees away from the
// path's direction. Most of the time that offset is the sideways error. It
// is more when something moved the car past the search in one step. A car
// that stopped with its front bumper less than kStrandedEndGap from the end
// of a path with no way on is stranded too.
inline constexpr float kStrandedOffset = 2.0F; // meters
inline constexpr float kStrandedHeadingDegrees = 60.0F;
inline constexpr float kStrandedEndGap = 2.0F; // meters

// Why an agent gave up. A test or a debug view can count them.
enum class StrandCause : std::uint8_t {
    None,       // not stranded
    BadInput,   // no lane to follow, or a car that is not a finite number
    OffPath,    // more than kStrandedOffset from its spot on the path
    TurnedAway, // the nose more than kStrandedHeadingDegrees from the path
    DeadEnd,    // stopped at the end of a path with no way on
    GaveUp,     // stood too long on a detour (see leaveDetour())
};

// A lane in the window, after the one the car is on.
struct WindowLane {
    std::size_t edge = 0;
    // The index in TrafficAgent::path where the car counts as on this lane.
    // For a lane with a real path, that is where its lane path starts. A
    // one-point lane has no path of its own: a turn drives through it (see
    // WayOn). Its first point is the turn's point closest to the lane's
    // middle point.
    std::size_t firstPoint = 0;
};

struct TrafficAgent {
    // The edge whose lane the car follows now. It moves on to the next lane
    // in lanesAhead once the car reaches that lane's first point. So on a
    // turn, it is still the edge the car came from. On a turn through
    // one-point lanes, it steps through each of them part way along the
    // turn, and then on to the lane after them at the turn's end. While
    // `edge` is a one-point lane, the car is on the turn's curve, between
    // that lane's middle point and the next lane. It may be several meters
    // from that lane's own line.
    std::size_t edge = 0;
    // The path window around and ahead of the car. It joins lane paths and
    // turn paths end to start, so its points are at most kPathStep apart.
    std::vector<PathPoint> path;
    // The car's spot on the path after the last step, in meters along it.
    // The next step searches around it (see kSearchAhead).
    float along = 0.0F;
    // The lanes in the window after `edge`, in driving order.
    std::vector<WindowLane> lanesAhead;
    Mulberry32 rng{0};         // this car's own choices. startAgent() seeds it.
    float lateralError = 0.0F; // from the last step, meters, left is +
    // True once the last lane in the window has no way on. Then the path
    // ends there for good, and the car stops at its end.
    bool pathEnds = false;
    bool stranded = false;
    StrandCause strandCause = StrandCause::None; // why `stranded` is true
    // While the car drives a detour (detour.hpp): the station on the path
    // where the detour ends. The path is moved to the side before it, and
    // back on the lane after it. The agent moves it back with the path when
    // it drops the path behind the car, and clears it once the car's center
    // is past it.
    std::optional<float> detourEnd;
    // While the car drives a detour: the path as it was before the detour
    // moved it. So lane[i] is the lane's own point for path[i]. The two drop
    // their points behind the car together. Points that the path adds ahead
    // lie on the lane anyway, so they are only in `path`. Empty when the car
    // is on no detour.
    std::vector<PathPoint> lane;
};

// Starts an agent for a car that stands on `edge`, `station` meters along
// the edge's lane (Lane::points) from its first point. That is the same
// measure as LaneTrim and SpawnSpot::station. The window covers
// kWindowBehind behind that spot and at least kMinWindowAhead ahead of it.
//
// Each agent has its own Mulberry32, seeded with `seed`. So one car's
// choices never change another car's, and the same seed gives the same
// route.
//
// An edge with no lane path (Routes left it out, or a bad index) gives a
// stranded agent with an empty path. The edge does not need to be usable:
// a car on a road with no way on drives to its end and stops there.
[[nodiscard]] TrafficAgent startAgent(const Routes& routes, std::size_t edge, float station,
                                      std::uint32_t seed);

// One step of the agent. `now` and `position` are the car's motion and its
// center, as the game reads them from the car's body. `stopDistance` is how
// far ahead along the path the front bumper must stop. Infinity means "no
// stop".
//
// - It finds the car's spot on the path near its last spot (see
//   kSearchAhead).
// - It moves `edge` on to the lane the car has reached, drops the path more
//   than kWindowBehind behind the car, and adds turns and lanes ahead until
//   the window is long enough (see kMinWindowAhead).
// - It drives with drivePath() and keeps the driver's lateral error. When
//   the path ends, the car also stops at the path's end: the stop is the
//   nearer of that and `stopDistance`.
// - A stranded car holds both pedals, now and on every later step. A car
//   whose position or motion is not a finite number is stranded too.
[[nodiscard]] DriveInput stepAgent(TrafficAgent& agent, const Routes& routes, const CarMotion& now,
                                   Vec2 position, float stopDistance);

// Grows the window until it reaches `ahead` meters past the car, or the path
// ends. The agent picks the same roads it would pick later on its own, only
// sooner. A window that already reaches that far stays as it is.
void growWindow(TrafficAgent& agent, const Routes& routes, float ahead);

// How far a car's nose, at `heading`, turns away from the path's direction
// at `along`, in radians: 0 when it points along the path, pi when it
// points back.
[[nodiscard]] float headingError(std::span<const PathPoint> path, float along, float heading);

// Puts the agent on a detour: it follows `moved` from now on, up to station
// `end` (see TrafficAgent::detourEnd). `moved` is its own path, moved to the
// side by offsetPath() (detour.hpp), so it has the same points in the same
// order. The moved path runs through the car, so the car is on its line now.
// The agent keeps its old path, for leaveDetour().
void takeDetour(TrafficAgent& agent, std::vector<PathPoint> moved, float end);

// The car at `position` gives up its detour. The agent gets its lane's own
// path back, and it is stranded there (StrandCause::GaveUp). From then on,
// `along` and `lateralError` are measured from the lane, not from the moved
// path. An agent on no detour stays as it is.
void leaveDetour(TrafficAgent& agent, Vec2 position);

// Finds the car's spot again after it backed up (detour.hpp). stepAgent()
// only looks for the car ahead of its last spot, and it moves the path on.
// This looks behind the spot too, and it leaves the path as it is. It sets
// `along` and `lateralError`. If it cannot find the car, both stay as they
// were.
void trackBackward(TrafficAgent& agent, Vec2 position);

} // namespace haganav::core
