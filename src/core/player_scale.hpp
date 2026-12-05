#pragma once

// How big the player's figure is drawn, next to a life-size person.
//
// These numbers live in their own small header because two parts need them.
// player_figure.hpp draws the figure at this size. walk_cycle.hpp sets the
// length of a step from it, so the feet do not slide. walk_cycle.hpp cannot
// include player_figure.hpp: that header includes world.hpp, which includes
// walk_cycle.hpp again. A header that includes itself in a loop does not
// compile, so the shared numbers sit here instead.
//
// This is pure logic with no raylib.

#include "core/art/person_mesh.hpp"
#include "core/player.hpp"

namespace haganav::core {

// The player is a bigger person than buildPersonMesh() makes. That person's
// shoulders are as wide as a 0.3 m circle. The player's circle is
// kPlayerRadius, so the figure grows by the same factor: 0.45 / 0.3 = 1.5.
// Its shoulders then match the circle that stops it at walls.
inline constexpr float kPlayerSizeScale = 2.0F * kPlayerRadius / kPersonShoulderWidth;

// On top of that, the figure is drawn this much larger, so it reads clearly
// on screen. PR #146 tried 2.6, but the user found that too big, so #148 set
// it back to 1.3. The physics circle does not grow with this factor. So
// the drawn shoulders are much wider than the circle, and they overlap a
// wall a little when the player touches it. That is accepted: a bigger
// circle would no longer fit through 1.2 m garden gates.
inline constexpr float kPlayerDrawScale = 1.3F;

// The whole scale from buildPersonMesh() to the drawn player: 1.5 * 1.3,
// about 1.95. At the start zoom (45 m) the shoulders are about 20 pixels
// across on a 1280 x 800 window.
inline constexpr float kPlayerFigureScale = kPlayerSizeScale * kPlayerDrawScale;

} // namespace haganav::core
