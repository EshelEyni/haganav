#pragma once

// Detours (#236): ways around a still car, and back onto a lane.
//
// Some cars stand still in an AI lane for good: a car the player left in
// the road, or an AI car that something knocked off its lane ("stranded",
// agent.hpp). Before, the AI cars behind such a car waited until it was out
// of the player's view. A player who stayed close could watch a queue stand
// for minutes. Now the cars deal with it the way real drivers do:
// - A car that waits behind a still car drives around it. It pulls out to
//   one side, passes, and pulls back in. If it stands too close to steer
//   out, it first backs up a little.
// - A stranded car drives back onto its lane.
// Nothing vanishes in view, and no new driving skill is needed. A U-turn or
// a long drive in reverse would need both.
//
// Both moves are a "detour": the car's own path window (agent.hpp), moved
// sideways by an offset that changes smoothly along the path (OffsetShape).
// The driver follows the moved path as it follows any path. So the rest
// works as before: the gap keeping (gap.hpp) looks along the moved path,
// and the car's lane error is measured from it.
//
// This file holds the geometry. The traffic (traffic.cpp) decides when a car
// may take a detour. The moved way must be clear of cars and solids, and of
// people who stand still or are near the car (see kDetourStillPerson). No
// other AI car may be on its way into it. While the car drives it, the other
// AI cars stop short of it. A way that runs into a junction or bend zone
// must take its turn there, like any car (#246, see kDetourTurnLine in
// traffic.hpp).
//
// This is pure logic with no raylib and no Box2D.

#include "core/car.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/traffic/path.hpp"

#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- When a car takes a detour ------------------------------------------------------

// A car that stood still this long behind a still car looks for a way
// around it. A stranded car that stood this long looks for a way back onto
// its lane. Two seconds is long enough to see that nothing moves on.
inline constexpr int kDetourWaitSteps = 2 * kSimHz;

// A try that finds no clear way waits this long before the next one. A try
// checks many cars and solids, so a car does not try in every step.
inline constexpr int kDetourRetrySteps = kSimHz / 2;

// A car stops this far behind a still car, not kStandstillGap (gap.hpp).
// Then it has room to steer out around it (see detourRoom()). The driver
// stops about 0.4 m short of its stop point, so the bumper gap is about
// 4.9 m.
inline constexpr float kDetourStandoff = 4.5F; // meters

// --- The shape of a pass ------------------------------------------------------------

// A passing car keeps this much room between its side and the still car.
inline constexpr float kDetourSideGap = 0.4F; // meters

// The passing car tries the least offset that keeps kDetourSideGap on each
// side, and then this much farther out. No offset may be bigger than
// kMaxDetourOffset: farther out than that, the car is not on the street.
inline constexpr float kDetourExtraOffset = 1.0F; // meters
inline constexpr float kMaxDetourOffset = 5.0F;   // meters

// How much room the car needs in front of it to steer out by `offset` before
// its front bumper reaches the still car: kDetourRoomBase plus
// kDetourRoomPerMeter for each meter of offset. A car turns no tighter than
// a circle of about 3.7 m (kCarWheelbase over the tangent of
// kCarMaxSteerAngle). So a short room still lets it get its nose out of the
// way in time.
inline constexpr float kDetourRoomBase = 1.0F;     // meters
inline constexpr float kDetourRoomPerMeter = 1.5F; // meters of room per meter of offset

// The car holds the full offset until its rear bumper is this far past the
// still car. The driver aims a few meters ahead (kMinLookAhead), so it
// starts to turn back a little before the path does.
inline constexpr float kDetourPastGap = 2.0F; // meters

// It then steers back over kDetourFallBase plus kDetourFallPerMeter for
// each meter of offset.
inline constexpr float kDetourFallBase = 4.0F;     // meters
inline constexpr float kDetourFallPerMeter = 2.0F; // meters of path per meter of offset

// A car on a detour drives no faster than this. It is close to other cars
// and to people, and it may be on the wrong side of the road.
inline constexpr float kDetourSpeed = 3.0F; // meters per second

// Still cars that stand closer than this to each other, one after the
// other in the lane, are passed in one go. Between them there is no room to
// pull back in.
inline constexpr float kDetourMergeGap = 12.0F; // meters

// A car that stands too close to the still car backs up, but by no more
// than this.
inline constexpr float kMaxBackUp = 4.0F; // meters

// --- Back onto the lane -------------------------------------------------------------

// A stranded car may drive back onto its lane only when its nose points no
// more than this far from the lane's direction. The driver only drives
// forward, and a sharper turn would take it off the road first.
inline constexpr float kMaxRejoinDegrees = 45.0F;

// --- The geometry -------------------------------------------------------------------

// How far a detour moves the path to the side, along the path. Stations are
// meters along the path, as in path.hpp. Offsets are meters to the left of
// the path (right is below zero):
// - before `start`:            startOffset
// - from start to riseEnd:     from startOffset to `offset`, in a smooth S
// - from riseEnd to fallStart: `offset`
// - from fallStart to `end`:   from `offset` back to 0, in a smooth S
// - after `end`:               0
// The stations must come in that order: start <= riseEnd <= fallStart <= end.
struct OffsetShape {
    float start = 0.0F;
    float startOffset = 0.0F;
    float riseEnd = 0.0F;
    float offset = 0.0F;
    float fallStart = 0.0F;
    float end = 0.0F;
};

// The shape's offset at `station`.
[[nodiscard]] float offsetAt(const OffsetShape& shape, float station);

// The path, moved by the shape. Each point moves along the path's left
// normal at that point. From `start` to `end`, a point's speed cap is at
// most kDetourSpeed. The moved path has the same points in the same order,
// so an index into one is an index into the other.
//
// It gives an empty path when the path has fewer than two points, or a
// point with no direction. It also gives one when a moved segment points
// backward: the path bends too sharply for this offset, and the moved path
// would fold over itself.
[[nodiscard]] std::vector<PathPoint> offsetPath(std::span<const PathPoint> path,
                                                const OffsetShape& shape);

// Where a box lies, seen from a path: the stations of its nearest and its
// farthest corner, and how far to the left (+) and to the right (-) of the
// path its corners reach.
struct PathExtent {
    float near = 0.0F;
    float far = 0.0F;
    float right = 0.0F;
    float left = 0.0F;
};

// The extent of `box`, with each corner found on the path within `search`
// (see closestOnPath()). std::nullopt if a corner finds no spot.
[[nodiscard]] std::optional<PathExtent> extentOnPath(std::span<const PathPoint> path,
                                                     const TurnedBox& box, PathRange search);

// The extent that covers both.
[[nodiscard]] PathExtent merged(const PathExtent& a, const PathExtent& b);

// How much room a car needs in front of it to pull out by `offset` (see
// kDetourRoomBase).
[[nodiscard]] float detourRoom(float offset);

// The offsets worth a try for a pass around `still`, for a car `lateral`
// meters left of its path now. On each side: the least offset that keeps
// kDetourSideGap between the car's side and `still`, and that plus
// kDetourExtraOffset. A car that a push left far enough to one side
// already may also stay where it is: `lateral` itself is the first try then.
// An offset must point to its side, and none is bigger than
// kMaxDetourOffset. The one nearest `lateral` comes first, so the car steers
// the least. On a tie the left one comes first: on a road where cars keep
// right, the left is the usual side to pass on.
[[nodiscard]] std::vector<float> passOffsets(const PathExtent& still, float lateral);

// The shape of a pass around `still` at `offset`, for a car at station
// `along`, `lateral` meters left of its path. The car's center starts to
// pull out at `start`, detourRoom() plus half a car before `still`. It is
// out by the whole offset when its front bumper reaches `still`. It pulls
// back in once its rear bumper is kDetourPastGap past `still`. A car whose
// center is ahead of `start` must back up to it first.
// A car that is out by `offset` already needs no room to pull out. Its
// shape starts at `along`.
[[nodiscard]] OffsetShape passShape(const PathExtent& still, float offset, float along,
                                    float lateral);

// The shape that brings a car back onto its path. The car's center is at
// `along` on the path, `lateral` meters to its left. The shape keeps that
// offset for `hold` meters, and then steers back onto the path.
[[nodiscard]] OffsetShape rejoinShape(float along, float lateral, float hold);

// --- The car's own sweep ------------------------------------------------------------

// A detour's checks look along the moved path, with boxes that face along
// it. But a car may point away from the path when it starts: a stranded car
// up to kMaxRejoinDegrees. It cannot turn on the spot. It drives on along
// its nose while it turns, so its corners swing out of the path's corridor
// first (#236 review). sweptBoxes() follows the car as the driver steers
// it, so a check also sees that swing.

// The model moves the car this far in each step.
inline constexpr float kSweepStep = 0.25F; // meters

// The boxes of a car that starts at `position`, facing `heading`, and drives
// `distance` meters along `path`. It steers as the driver does at a crawl:
// pure pursuit toward the point kMinLookAhead ahead on the path
// (driver.hpp), with the wheel at most maxSteerAngle(kMinTurnSpeed). With
// kCarMaxSteerAngle, the wheel lock of a car that stands still, the model
// turned tighter than the real car can (#277). The model is the
// bicycle model of core/car.hpp, with no slip. There is a box every
// kSweepStep meters. The first one is where the car stands now. `search` is
// where the car's spot on the path may be at the start (see
// closestOnPath()). If the model loses the path, the boxes stop there.
[[nodiscard]] std::vector<TurnedBox> sweptBoxes(std::span<const PathPoint> path, Vec2 position,
                                                float heading, PathRange search, float distance);

} // namespace haganav::core
