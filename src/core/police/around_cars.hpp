#pragma once

// The way around cars that stand in the way of an officer on foot.
//
// The trail (trail.hpp) leads around walls. It knows no cars, because cars
// come and go. So a player behind a parked car would be out of reach: the
// officer would run against the side of the car, and stay there.
//
// The shortest way around some boxes always turns at their corners. So this
// looks only at the corners of the cars that are in the way, and not at every
// place on the ground. That keeps it cheap: there are seldom more than two.
//
// This is pure logic with no raylib and no Box2D.

#include "core/collision_map.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// The center of an officer stays this far from a car they run past: their own
// radius, and 2 cm to spare. So they do not try a gap that is too narrow.
inline constexpr float kCarPassDistance = kPedestrianRadius + 0.02F; // meters
// They turn at a spot this far out from both sides of a car's corner. It is a
// little more, so the way from corner to corner never touches the car.
inline constexpr float kCarTurnDistance = kPedestrianRadius + 0.05F; // meters

// Cars farther away than this from the officer do not matter yet.
inline constexpr float kCarsInWayReach = 30.0F; // meters, to the car's center
// The way goes around this many cars at most. The limit keeps one search cheap.
inline constexpr std::size_t kMaxCarsAround = 8;

// An officer goes on around the end of a car that they chose, until the way
// around another end is this much shorter. Without that, a player who steps from
// side to side behind a car would make them turn round again and again.
inline constexpr float kOtherWayGain = 2.0F; // meters

// The way around cars: the spots where an officer has to turn, without the
// start and the goal. It is empty if the straight way is free.
struct WayAround {
    std::vector<Vec2> turns;
    float length = 0.0F; // meters, from the start to the goal
};

// True if an officer who runs straight from `from` to `to` hits a car.
//
// Two kinds of cars never count:
// - One that `from` or `to` lies inside. The player may sit in it, or it may
//   stand on the officer. There is no way around such a car.
// - One with a value that is not finite.
// A car that the officer or the goal already touches counts only if the way
// leads deeper into it. So an officer can run along its side.
[[nodiscard]] bool carInWay(std::span<const TurnedBox> cars, Vec2 from, Vec2 to);

// True if nobody can stand at `spot`, because a car is on it or right next to it.
[[nodiscard]] bool carCovers(std::span<const TurnedBox> cars, Vec2 spot);

// The shortest way from `from` to `goal` around the cars. No part of it goes
// through a car or a solid. It turns only at cars. So it does not find the way
// around a wall.
// std::nullopt if there is no such way, or if it goes around more than
// kMaxCarsAround cars.
[[nodiscard]] std::optional<WayAround>
wayAroundCars(const CollisionMap& solids, std::span<const TurnedBox> cars, Vec2 from, Vec2 goal);

// The spot where an officer at `from` has to turn next on the way to `goal`.
// `turn` is the one they run to now, if any. They keep to that side of the car
// (see kOtherWayGain).
// std::nullopt if there is no way around, or if the straight way is free.
[[nodiscard]] std::optional<Vec2> nextTurnAroundCars(const CollisionMap& solids,
                                                     std::span<const TurnedBox> cars, Vec2 from,
                                                     Vec2 goal, std::optional<Vec2> turn);

} // namespace haganav::core
