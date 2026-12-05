#pragma once

// How big a pedestrian is, and how long its steps are.
//
// These numbers have their own small header, like core/player_scale.hpp.
// The figure code draws a pedestrian at this size. The pedestrian brain
// (#192) needs the circle and the step lengths, but not the meshes.
//
// This is pure logic with no raylib.

#include "core/art/person_mesh.hpp"
#include "core/walk_cycle.hpp"

namespace haganav::core {

// A pedestrian's physics circle: a life-size person seen from above. Its
// shoulders, with the arms, are kPersonShoulderWidth across, so the circle
// is half that: 0.3 m.
inline constexpr float kPedestrianRadius = kPersonShoulderWidth / 2.0F;

// The figure is drawn this much larger than the circle, so a person reads
// on screen. It is the same draw factor as the player's (kPlayerDrawScale).
// The shoulders are then 0.78 m across, about 13 pixels at the 45 m start
// zoom. The player is a bigger person to begin with (1.95 times life size,
// in an orange shirt), so it stays clearly bigger than everyone else.
inline constexpr float kPedestrianDrawScale = 1.3F;

// The whole scale from buildPersonMesh() to a drawn pedestrian. The first
// factor is 1: the circle matches a life-size person. So this is 1.3.
inline constexpr float kPedestrianFigureScale =
    (2.0F * kPedestrianRadius / kPersonShoulderWidth) * kPedestrianDrawScale;

// One walk cycle of a pedestrian, in meters: about 1.8 m walking and 2.6 m
// running. The figure is drawn bigger than life, so its legs are longer, and
// so are its steps. With these lengths the feet do not slide on the ground.
inline constexpr float kPedestrianWalkCycleMeters = kPersonWalkCycleMeters * kPedestrianFigureScale;
inline constexpr float kPedestrianRunCycleMeters = kPersonRunCycleMeters * kPedestrianFigureScale;

} // namespace haganav::core
