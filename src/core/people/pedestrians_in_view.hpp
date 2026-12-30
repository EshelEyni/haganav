#pragma once

// The pedestrians as they are drawn in one frame (#196): who is in view,
// and how each one stands between the last two simulation steps. The dead
// people on the street and the police officers on foot (#428) are among them.
// See "People on the street", "Dead people" and "Officers" in
// docs/art-direction.md.
//
// This is pure logic with no raylib. The raylib layer turns the poses into
// one mesh (buildPedestrianFigures()) and sends it to the GPU.

#include "core/art/person_mesh.hpp"
#include "core/collision_map.hpp"
#include "core/combat/fallen.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/police/officers.hpp" // kMaxOfficers
#include "core/world.hpp"

#include <cstddef>
#include <vector>

namespace haganav::core {

// The most people drawn in one frame, walkers and dead people together. If
// more are in view, only the ones closest to the middle of it are drawn. A dead
// officer counts as a dead person. The living officers come on top: all of them
// are drawn, because the player must see every one.
inline constexpr std::size_t kMaxDrawnPedestrians = 60;

// The most triangles that all these people can have: a full list, and every
// officer on the street with a gun. The renderer sizes its GPU buffer with it.
inline constexpr std::size_t kMaxPeopleTriangles =
    (kMaxDrawnPedestrians * kPersonTriangles) + (kMaxOfficers * (kPersonTriangles + kGunTriangles));

// What an officer holds at this wanted level: the gun from the first level at
// which officers may shoot (kMaxShooters), and nothing below it. So the player
// sees when it gets dangerous.
[[nodiscard]] Hands officerHands(int level);

// When the view is taller than this many meters, no pedestrian is drawn.
// It is the same height as kFarCarViewHeight. A person is then under 3
// pixels wide in the 800-pixel-tall window, so nobody misses them.
// There is a second reason. A view this tall means a camera about 280 m
// up. From about 295 m up, a figure in a corner of the view reaches past
// the inner edge of the spawn ring, which stops at 300 m (see
// pedestrianRing()). People would then appear and vanish in plain view.
inline constexpr float kMaxPedestrianViewHeight = 300.0F;

// A drawn person lying flat on its back covers a strip of ground. It runs
// from the feet back to the top of the head, and it is as wide as the body
// without the arms: 0.41 m in the person mesh. The arms may still reach a
// few centimeters into a wall, as a standing figure's do.
inline constexpr float kPersonBodyHalfWidth = 0.41F / 2.0F;                   // in the person mesh
inline constexpr float kLyingLength = kPersonHeight * kPedestrianFigureScale; // about 2.3 m
inline constexpr float kLyingHalfWidth =
    kPersonBodyHalfWidth * kPedestrianFigureScale; // about 0.27 m

// A drawn person fits in a square this far around its feet, in meters:
// standing, falling or lying, at any facing.
inline constexpr float kPedestrianFigureReach = 2.5F;

// The square around a person's feet that holds the whole drawn figure.
[[nodiscard]] GroundBox pedestrianFigureBounds(Vec2 feet);

// The strip of ground under a person at `feet`, turned to `facing`, who has
// fallen `down` of the way (0 standing, 1 lying flat). The figure tips
// backward, so the strip runs back from the feet, away from `facing`. Its
// length grows with the fall, up to kLyingLength. That is for a pedestrian.
// Pass another `scale` for a figure that is drawn at another size.
[[nodiscard]] TurnedBox fallStrip(Vec2 feet, float facing, float down,
                                  float scale = kPedestrianFigureScale);

// A person knocked down next to a wall would lie with the head inside the
// building. This changes the pose so the figure stays clear of `solids`:
// - It tries the person's own way first, then ways turned 45, 90, 135 and
//   180 degrees, the smaller turns first. The first way where the lying
//   strip is clear wins. The figure turns that way as it falls, and turns
//   back as it gets up, in step with `down`.
// - If no way is clear, the person only tips as far as fits.
// A standing person (down 0) comes back unchanged. `scale` is the size of the
// figure, as in fallStrip(). The player is bigger, so they need more room.
[[nodiscard]] PedestrianPose keepFallClear(const PedestrianPose& pose, const CollisionMap& solids,
                                           float scale = kPedestrianFigureScale);

// How long the stain under a dead person grows, in seconds. It starts when
// the person lies flat. So it never shows under someone who still stands.
inline constexpr float kStainGrowSeconds = 1.0F;

// The stain lies this far to one side of the body's middle line, in meters.
// An arm of the drawn body reaches 0.38 m out, and a grown stain about 0.7 m.
// So up to half of the stain shows past the body.
inline constexpr float kStainAside = 0.4F;

// The width of the stain under a dead person, from 0 up to kStainWidth.
[[nodiscard]] float stainWidth(const FallenPerson& person);

// The stain of the person in `pose`, `width` meters wide. It lies next to the
// chest, partly under the body. The person's look picks the side. If the
// stain would reach into a solid there, it takes the other side, so it never
// comes out on the far side of a garden wall. (With solids on both sides, it
// stays where it was.) `solids` may be null: the test scene has none.
[[nodiscard]] Stain placeStain(const PedestrianPose& pose, float width, const CollisionMap* solids);

// The people to draw at `alpha` of the way from the previous simulation step
// to the current one (0 to 1): each officer on foot, each active pedestrian,
// and each dead person, whose figure bounds touch `view`. The position, facing
// and walk of the living are blended between the two steps. A dead person does
// not move, and has a stain. A person who is down keeps clear of the city's
// solids (keepFallClear()).
// If more than `maxCount` pedestrians and dead people are in view, only the
// ones closest to the middle of `view` are kept. The officers do not count for
// `maxCount`, and none is ever left out.
// The officers come first, in slot order. Then come the pedestrians in index
// order, and then the dead, oldest first. So the same people come in the same
// order every frame.
// A view taller than kMaxPedestrianViewHeight gets none.
[[nodiscard]] std::vector<PedestrianPose>
pedestriansInView(const World& world, float alpha, GroundBox view,
                  std::size_t maxCount = kMaxDrawnPedestrians);

} // namespace haganav::core
