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

#include <cstddef>
#include <cstdint>

namespace haganav::core {

// The person's size, in meters. The shoulders, with the arms, are as wide
// as a circle of 0.3 m radius, about a person seen from above. The player
// is drawn bigger than this (see kPlayerFigureScale in core/player_scale.hpp).
inline constexpr float kPersonHeight = 1.75F;
inline constexpr float kPersonShoulderWidth = 0.6F;

// How many triangles one person has: 12 for each of the 8 box-shaped parts
// (a trouser leg, a shoe, a sleeve or a forearm), and 28 for each of the 5
// eight-sided parts of the trunk and the head. A renderer can size its GPU
// buffer with it.
inline constexpr std::size_t kPersonTriangles = (8 * 12) + (5 * 28);

// What a person holds.
enum class Hands : std::uint8_t {
    Empty,
    Gun, // the submachine gun, held out in front with both hands
};

// The gun: 12 triangles for each of its 5 boxes. A person with a gun has
// this many more than kPersonTriangles.
inline constexpr std::size_t kGunTriangles = std::size_t{5} * 12;

// How far in front of the person's middle the gun ends, in meters.
inline constexpr float kGunReach = 0.8F;

// Dark metal: #2b2e36.
inline constexpr Rgba kGunColor{0x2b, 0x2e, 0x36, 255};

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

// The colors of a police officer. No pedestrian wears them. The cap takes the
// place of the hair, so it needs no shape of its own. The skin is only an
// example: each officer has their own (see officerColors()).
inline constexpr PersonColors kPoliceColors{
    .shirt = {127, 163, 199, 255}, // #7fa3c7, light blue
    .trousers = {29, 39, 64, 255}, // #1d2740, dark blue
    .shoes = {23, 24, 28, 255},    // #17181c
    .skin = {168, 126, 96, 255},   // #a87e60
    .hair = {29, 39, 64, 255},     // #1d2740, the cap
};

// Builds the person at `walkPhase` in the walk cycle, with the limbs
// swinging by `stride` (see WalkState in core/walk_cycle.hpp).
//
// The mesh is in the person's own space, in render axes: the person faces
// east (+x), up is +y, and the feet stand on height 0 around the origin.
// placeMesh() then puts it in the world. Every triangle is counter-clockwise
// seen from outside, so the GPU draws its outer side. A stride of 0 gives
// the neutral pose: standing straight, arms down.
//
// With a gun, both arms point forward and hold it. They do not swing, but the
// legs walk as before. The gun's triangles come last in the mesh.
[[nodiscard]] MeshData buildPersonMesh(float walkPhase, float stride, const PersonColors& colors,
                                       Hands hands = Hands::Empty);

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
                                             const PersonColors& colors, float tipBack,
                                             Hands hands = Hands::Empty);

// What a person looks like and how it stands: the inputs of
// buildTippedPersonMesh(), for addPlacedPerson().
struct PersonShape {
    float walkPhase = 0.0F;
    float stride = 0.0F;
    PersonColors colors;
    float tipBack = 0.0F;
    Hands hands = Hands::Empty;
};

// Where a person stands in the world: the inputs of placeMesh(), for
// addPlacedPerson().
struct PersonPlacement {
    Vec2 position;
    float facing = 0.0F;
    float scale = 1.0F;
};

// Adds a person, placed in the world, to the end of `mesh`. It adds exactly
// the triangles of placeMesh(buildTippedPersonMesh(...), ...) with the same
// inputs. But it makes no mesh in between and copies nothing. It is for a
// crowd that is built again every frame.
void addPlacedPerson(MeshData& mesh, const PersonShape& shape, const PersonPlacement& placement);

// Puts a mesh from a person's own space into the world: grown by `scale`,
// turned to `facing` and moved to stand at `position`. Facing is in
// radians: 0 points east and pi/2 points north. The colors stay the same.
[[nodiscard]] MeshData placeMesh(const MeshData& mesh, Vec2 position, float facing, float scale);

} // namespace haganav::core
