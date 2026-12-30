#pragma once

// Who can see whom. The police use it to see the player, and so do people
// who watch a crime.
//
// This is pure logic with no raylib and no Box2D.

#include "core/collision_map.hpp"
#include "core/math.hpp"

namespace haganav::core {

// True if an eye at `eye` sees the point `target`: it is at most `range`
// meters away, and no solid is on the straight line between the two.
//
// Everything in the CollisionMap blocks the view: buildings, garden walls,
// the city edge, and also trunks and poles. The same things stop a bullet.
// So one rule holds for eyes and bullets. A thin trunk hides a walking player
// only for a moment. Cars and people are not in the CollisionMap, so they
// never block the view.
//
// A line that only grazes a wall is free (see CollisionMap::lengthInside()).
// There is no view cone: an eye looks all around.
// A value that is not finite gives false, except an infinite range: that one
// means "as far as you like".
[[nodiscard]] bool canSee(const CollisionMap& solids, Vec2 eye, Vec2 target, float range);

} // namespace haganav::core
