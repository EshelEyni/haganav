#pragma once

// The pedestrians as they are drawn in one frame (#196): who is in view,
// and how each one stands between the last two simulation steps. See
// "People on the street" in docs/art-direction.md.
//
// This is pure logic with no raylib. The raylib layer turns the poses into
// one mesh (buildPedestrianFigures()) and sends it to the GPU.

#include "core/art/person_mesh.hpp"
#include "core/collision_map.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/world.hpp"

#include <cstddef>
#include <vector>

namespace haganav::core {

// The most pedestrians drawn in one frame. It matches the pool
// (kMaxPedestrians), so today everyone in view is drawn. If the pool grows,
// only the ones closest to the middle of the view are drawn.
inline constexpr std::size_t kMaxDrawnPedestrians = 60;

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
inline constexpr float kLyingLength = kPersonHeight * kPedestrianFigureScale;     // about 2.3 m
inline constexpr float kLyingHalfWidth = (0.41F / 2.0F) * kPedestrianFigureScale; // about 0.27 m

// A drawn person fits in a square this far around its feet, in meters:
// standing, falling or lying, at any facing.
inline constexpr float kPedestrianFigureReach = 2.5F;

// The square around a person's feet that holds the whole drawn figure.
[[nodiscard]] GroundBox pedestrianFigureBounds(Vec2 feet);

// The strip of ground under a person at `feet`, turned to `facing`, who has
// fallen `down` of the way (0 standing, 1 lying flat). The figure tips
// backward, so the strip runs back from the feet, away from `facing`. Its
// length grows with the fall, up to kLyingLength.
[[nodiscard]] TurnedBox fallStrip(Vec2 feet, float facing, float down);

// A person knocked down next to a wall would lie with the head inside the
// building. This changes the pose so the figure stays clear of `solids`:
// - It tries the person's own way first, then ways turned 45, 90, 135 and
//   180 degrees, the smaller turns first. The first way where the lying
//   strip is clear wins. The figure turns that way as it falls, and turns
//   back as it gets up, in step with `down`.
// - If no way is clear, the person only tips as far as fits.
// A standing person (down 0) comes back unchanged.
[[nodiscard]] PedestrianPose keepFallClear(const PedestrianPose& pose, const CollisionMap& solids);

// The pedestrians to draw at `alpha` of the way from the previous
// simulation step to the current one (0 to 1): each active pedestrian whose
// figure bounds touch `view`. The position, facing and walk are blended
// between the two steps. A person who is down keeps clear of the city's
// solids (keepFallClear()).
// If more than `maxCount` are in view, only the ones closest to the middle
// of `view` are kept. The poses come back in pedestrian index order, so the
// same people come in the same order every frame.
// A view taller than kMaxPedestrianViewHeight gets none.
[[nodiscard]] std::vector<PedestrianPose>
pedestriansInView(const World& world, float alpha, GroundBox view,
                  std::size_t maxCount = kMaxDrawnPedestrians);

} // namespace haganav::core
