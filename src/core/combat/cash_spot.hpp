#pragma once

// Where a dead person's cash lies on the ground (#394). At their feet, the
// legs of the lying figure would hide it. So it lies a little past the feet.
//
// This is pure logic with no raylib.

#include "core/collision_map.hpp"
#include "core/combat/fallen.hpp"
#include "core/math.hpp"

#include <functional>

namespace haganav::core {

// How far from the feet the cash lies, in meters. That is far enough to be
// clear of the drawn legs. It is also less than kCashReach, so a player who
// walks to the feet still takes the cash.
inline constexpr float kCashAside = 0.8F;

// Answers one question: does a car stand on this spot?
using UnderCar = std::function<bool(Vec2)>;

// The spot for the cash of `person`, kCashAside from the feet. It is on the
// side away from the body, the way the body really lies (see keepFallClear()).
// If that spot is not free, the cash goes more and more to one side, until it
// lies beside the feet.
//
// A free spot has room for the player to stand there. So the notes, which are
// a little smaller, never stick into a wall. And nothing solid is between the
// spot and the feet. So cash never lands behind a garden wall.
//
// A spot with no car on it comes first. If a car is on every free spot, the
// first free one is still the answer: the car that hit the person drives on.
// With no free spot at all, the answer is the feet.
[[nodiscard]] Vec2 cashSpot(const FallenPerson& person, const CollisionMap& solids,
                            const UnderCar& underCar);

} // namespace haganav::core
