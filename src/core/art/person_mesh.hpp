#pragma once

// A person on foot, built from simple shapes in code: two legs with shoes,
// a body, two arms, a neck and a head. Seen from straight above, it shows
// the shoulders, the head, and the arms and feet as they swing. See
// "Player on foot" in docs/art-direction.md.
//
// This is pure geometry with no raylib, so the tests can check it.

#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

namespace haganav::core {

// The person's size, in meters. The shoulders, with the arms, are as wide
// as a circle of 0.3 m radius, about a person seen from above. The player
// is drawn bigger than this (see kPlayerFigureScale in core/player_scale.hpp).
inline constexpr float kPersonHeight = 1.75F;
inline constexpr float kPersonShoulderWidth = 0.6F;

// The colors of one person.
struct PersonColors {
    Rgba shirt;    // the body and the sleeves
    Rgba trousers; // the legs
    Rgba shoes;
    Rgba skin; // the hands, the neck and the face
    Rgba hair; // the top and back of the head
};

// The player's colors. The shirt is the player accent, the same orange as
// the minimap arrow, so the player is easy to spot. The rest is muted.
inline constexpr PersonColors kPlayerColors{
    .shirt = {200, 100, 28, 255},   // #c8641c, the player accent
    .trousers = {62, 85, 104, 255}, // #3e5568, faded denim
    .shoes = {42, 42, 46, 255},     // #2a2a2e
    .skin = {168, 126, 96, 255},    // #a87e60, a muted tan
    .hair = {63, 49, 40, 255},      // #3f3128, dark brown
};

// Builds the person at `walkPhase` in the walk cycle, with the limbs
// swinging by `stride` (see WalkState in core/walk_cycle.hpp).
//
// The mesh is in the person's own space, in render axes: the person faces
// east (+x), up is +y, and the feet stand on height 0 around the origin.
// placeMesh() then puts it in the world. Every triangle is counter-clockwise
// seen from outside, so the GPU draws its outer side. A stride of 0 gives
// the neutral pose: standing straight, arms down.
[[nodiscard]] MeshData buildPersonMesh(float walkPhase, float stride, const PersonColors& colors);

// The same person, tipped backward by `tipBack` radians. It turns around
// the line across the feet: the line that runs left to right through the
// origin, on the ground. Then it is lifted, so its lowest point rests on
// the ground. At pi/2 the person lies on its back, with the feet at the
// origin and the head behind them. A tip of 0 gives exactly
// buildPersonMesh().
//
// The light is baked in after the turn. So a face that now looks up is
// drawn at full brightness, as on a standing person.
[[nodiscard]] MeshData buildTippedPersonMesh(float walkPhase, float stride,
                                             const PersonColors& colors, float tipBack);

// Puts a mesh from a person's own space into the world: grown by `scale`,
// turned to `facing` and moved to stand at `position`. Facing is in
// radians: 0 points east and pi/2 points north. The colors stay the same.
[[nodiscard]] MeshData placeMesh(const MeshData& mesh, Vec2 position, float facing, float scale);

} // namespace haganav::core
