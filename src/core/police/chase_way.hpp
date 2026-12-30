#pragma once

// How a police car in a chase follows its way: how fast it may go, and where
// it must steer.
//
// The AI cars have their own driver (traffic/driver.hpp). It drives gently, and
// it keeps to a lane. A police car in a chase drives harder: it takes corners
// faster, it brakes later, and it may leave the lane.
//
// This is pure logic with no raylib and no Box2D.

#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/math.hpp"

#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- The speed before a corner ------------------------------------------------
// The way is a line of straight pieces, so a corner has no radius of its own.
// So the turn is measured at spots along the way. It is the angle between the
// kTurnReach meters before the spot and the kTurnReach meters after it.
// The radius is then about kTurnReach / turn.

inline constexpr float kTurnReach = 4.0F;      // meters
inline constexpr float kTurnSpotStep = 3.0F;   // meters from one spot to the next
inline constexpr float kTurnLookAhead = 70.0F; // meters. Enough to brake from top speed.
// Less turn than this is a straight street.
inline constexpr float kStraightTurn = 0.03F; // radians

// How hard a police car takes a corner. A car on a circle needs a sideways
// push of speed * speed / radius. The tires can give kCarGrip (9).
inline constexpr float kChaseLateral = 6.0F;      // m/s per second
inline constexpr float kChaseMinTurnSpeed = 4.0F; // m/s, for the sharpest corners

// The car plans to brake this hard. It could brake harder (kCarBrakeDeceleration),
// and that leaves some room for mistakes.
inline constexpr float kChaseBrake = 9.0F; // m/s per second
// It is down to a corner's speed this far before the corner.
inline constexpr float kChaseBrakeMargin = 2.0F; // meters

// --- The stop before a player on foot -----------------------------------------

inline constexpr float kStopShort = 6.0F;      // meters from the car's center to the player
inline constexpr float kStopShortSlack = 0.5F; // this much earlier, the car already holds
inline constexpr float kStopShortBrake = 7.0F; // m/s per second

// --- The wheel ----------------------------------------------------------------
// The car steers for a point on the way ahead of it ("pure pursuit"). A faster
// car looks farther ahead, so it steers more smoothly.

inline constexpr float kChaseLookAheadBase = 4.0F;      // meters
inline constexpr float kChaseLookAheadPerSpeed = 0.55F; // meters per (m/s), so seconds
inline constexpr float kChaseMinLookAhead = 5.0F;       // meters
inline constexpr float kChaseMaxLookAhead = 20.0F;      // meters

// --- The way ------------------------------------------------------------------

// A longer way counts as broken. Real ways are about 90 m long. The limit
// keeps a wild number from asking for a huge amount of memory.
inline constexpr float kMaxWayLength = 10'000.0F; // meters

// Where a place is, seen from the way.
struct WayPlace {
    float station = 0.0F;  // meters along the way, to the closest point on it
    float distance = 0.0F; // meters from the place to that point, never negative
};

// A line of points for a car to follow. A "station" is a distance along it, in
// meters. The first point has station 0.
//
// Past the last point, the way goes on straight. It also goes on straight
// before the first one. So a car that is a little too far still has a line to
// follow.
class ChaseWay {
public:
    // A way with no points. A car on it stops (see speedCap()).
    ChaseWay() = default;

    // Points closer than 1 cm to the one before them are left out. A way with
    // a value that is not finite, or longer than kMaxWayLength, is broken. It
    // becomes a way with no points.
    explicit ChaseWay(std::span<const Vec2> points);

    [[nodiscard]] std::span<const Vec2> points() const { return points_; }
    [[nodiscard]] float length() const { return stations_.empty() ? 0.0F : stations_.back(); }

    // The point at a station. A way of one point always gives that point, and
    // a way with no points gives (0, 0). `station` must be finite.
    [[nodiscard]] Vec2 at(float station) const;

    // The closest place on the way. Where the way comes back near itself, only
    // the distance counts, and the earlier part wins a tie.
    // The straight lines past the two ends only count for a place that is
    // closest to that end anyway. Otherwise a car at the start of a way around
    // the block could end up on the line past its last point.
    // std::nullopt for a way with no points, or a place that is not finite.
    [[nodiscard]] std::optional<WayPlace> project(Vec2 place) const;

    // The speed for the turn at every kTurnSpotStep meters, from station 0 to
    // the last spot that can still see a corner. Every spot after that is
    // straight. Empty for a way with fewer than two points.
    [[nodiscard]] std::span<const float> turnSpeeds() const { return turnSpeeds_; }

private:
    std::vector<Vec2> points_;
    std::vector<float> stations_; // one for each point
    std::vector<float> turnSpeeds_;
};

// How fast a car at `station` may go now, in m/s. It looks at the turns up to
// kTurnLookAhead meters ahead, and it leaves enough room to brake for each.
//
// The spots stand still on the way. They do not move along with the car. And the
// last spot behind the car counts until the car passes the next one. So
// the cap never rises toward a corner. With spots that move along with the car,
// it rose by up to 0.7 m/s: the sharpest part of the corner slipped in between
// two spots.
//
// 0 for a way with fewer than two points: that car has arrived, or it knows no
// way. Also 0 for a station that is not finite.
[[nodiscard]] float speedCap(const ChaseWay& way, float station);

// How fast a car may go toward a player on foot who is `distance` meters away
// from its center. It stops kStopShort meters before them. So it does not
// run them over, and the officers have room to get out.
// 0 for NaN.
[[nodiscard]] float stopShortCap(float distance);

// The point on the way that a car at `station` steers for. A faster car looks
// farther ahead. `speed` is the forward speed. Both must be finite.
[[nodiscard]] Vec2 steeringPoint(const ChaseWay& way, float station, float speed);

// The wheel for a car that drives forward along the way, from -1 (left) to +1
// (right), as in DriveInput::steer. `position` is the car's center, and
// `station` is its place on the way (see ChaseWay::project()).
// The car cuts corners: it drives up to about 1.8 m inside a right angle.
// A point behind the car gives the full lock to its side. Straight behind,
// that is the left.
// 0 for a way with no points, or for a value that is not finite.
[[nodiscard]] float steerAlong(const ChaseWay& way, float station, Vec2 position,
                               const CarMotion& motion);

// True if a car can drive straight from one point to the other: the strip
// between them, as wide as a car, is free of buildings and garden walls and
// inside the city. Trunks and poles do not count, because cars drive
// through them. The strip ends at the two points, so a wall right behind the
// player does not count either.
// False for a value that is not finite.
[[nodiscard]] bool straightIsFree(const CollisionMap& solids, Vec2 from, Vec2 to);

} // namespace haganav::core
