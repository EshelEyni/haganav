#pragma once

// The people on the street: how each one looks, and its mesh in one frame.
// See "People on the street" in docs/art-direction.md.
//
// A pedestrian is the same low-poly person as the player, in muted clothes,
// and drawn smaller. A car can knock one down. Then it lies flat on its
// back for a moment and gets up again, unhurt. A dead person lies the same
// way, on a small dark stain, and does not get up.
//
// A police officer on foot is drawn the same way and at the same size, in the
// police colors (#428). See "Officers" in docs/art-direction.md.
//
// Like the player, a pedestrian casts no sun shadow. A tree canopy hides a
// pedestrian, as it hides a parked car. So there is no faint copy either.
//
// This is pure logic with no raylib. The raylib layer only sends the mesh
// to the GPU.

#include "core/art/patch_mesh.hpp"
#include "core/art/person_mesh.hpp"
#include "core/color.hpp"
#include "core/combat/fallen.hpp" // Outfit
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp" // kPedestrianFigureScale: how big a person is drawn
#include "core/walk_cycle.hpp"

#include <array>
#include <cstdint>
#include <span>

namespace haganav::core {

// The colors a pedestrian can wear. They come from the palette in
// docs/art-direction.md. None of them is the player accent #c8641c, so the
// player is the only person in orange.
inline constexpr std::array<Rgba, 8> kPedestrianShirtColors{{
    {0x7a, 0x30, 0x30, 255}, // brick red
    {0xc8, 0xc4, 0xba, 255}, // off-white
    {0x3e, 0x55, 0x68, 255}, // faded denim
    {0x8a, 0x74, 0x40, 255}, // mustard
    {0x4f, 0x5a, 0x3a, 255}, // olive
    {0x4a, 0x3e, 0x58, 255}, // plum
    {0x2a, 0x2a, 0x2e, 255}, // black
    {0x6b, 0x62, 0x59, 255}, // gray brown
}};
inline constexpr std::array<Rgba, 5> kPedestrianTrouserColors{{
    {0x3e, 0x55, 0x68, 255}, // faded denim
    {0x2a, 0x2a, 0x2e, 255}, // black
    {0x4a, 0x3e, 0x58, 255}, // plum
    {0x6b, 0x62, 0x59, 255}, // gray brown
    {0x4f, 0x5a, 0x3a, 255}, // olive
}};
inline constexpr std::array<Rgba, 4> kPedestrianSkinColors{{
    {0xa8, 0x7e, 0x60, 255}, // the player's tan
    {0x8a, 0x62, 0x48, 255},
    {0xc4, 0x9a, 0x7a, 255},
    {0x6e, 0x4c, 0x38, 255},
}};
inline constexpr std::array<Rgba, 4> kPedestrianHairColors{{
    {0x3f, 0x31, 0x28, 255}, // dark brown
    {0x2a, 0x2a, 0x2e, 255}, // black
    {0x6b, 0x62, 0x59, 255}, // gray
    {0x5a, 0x4a, 0x32, 255}, // light brown
}};
inline constexpr Rgba kPedestrianShoeColor{0x2a, 0x2a, 0x2e, 255};

// Picks a pedestrian's colors from its `look`, a random number the person
// keeps for its whole life. The same look always gives the same colors.
// The trousers never match the shirt.
[[nodiscard]] PersonColors pedestrianColors(std::uint32_t look);

// The colors of an officer: kPoliceColors, with the skin that a pedestrian with
// the same look has.
[[nodiscard]] PersonColors officerColors(std::uint32_t look);

// The stain under a dead person. It is only drawn: the simulation does not
// know it.
inline constexpr Rgba kStainColor{0x3b, 0x25, 0x22, 255};
inline constexpr float kStainWidth = 0.6F; // meters, once it is fully grown
// Just above the road paint, the top one of the flat layers on the ground
// (kPaintLayerHeight in core/map/street_details.hpp).
inline constexpr float kStainHeight = 0.21F; // meters

struct Stain {
    Vec2 center;
    float width = 0.0F; // meters. 0 is no stain.
};

// Everything needed to draw one pedestrian in one frame.
struct PedestrianPose {
    Vec2 position;       // where the feet stand, in meters (x east, y north)
    float facing = 0.0F; // radians: 0 points east, pi/2 points north
    WalkState walk;      // where the limbs are in their swing
    // How far the person has fallen: 0 standing, 1 lying flat on its back.
    // A person falls backward, so the head ends up on the side away from
    // `facing`. While `down` is above 0, the person keeps the neutral pose.
    float down = 0.0F;
    std::uint32_t look = 0; // picks the colors, see pedestrianColors()
    Stain stain;            // only a dead person has one
    Outfit outfit = Outfit::Civilian;
    // What the person holds. While `down` is above 0, the hands are empty, as
    // the player's are.
    Hands hands = Hands::Empty;
};

// One pedestrian's mesh in render space, kPedestrianFigureScale times the
// size of buildPersonMesh().
[[nodiscard]] MeshData buildPedestrianFigure(const PedestrianPose& pose);

// All the pedestrians in one mesh, so the renderer draws them with one
// call. It holds the figures in the order of `poses`.
[[nodiscard]] MeshData buildPedestrianFigures(std::span<const PedestrianPose> poses);

// The same, written into `mesh`. It empties `mesh` first, but the vectors
// keep the memory they already hold. So a renderer that keeps one mesh from
// frame to frame does not ask for new memory once it has enough.
void buildPedestrianFigures(std::span<const PedestrianPose> poses, MeshData& mesh);

// The stains of the dead people in `poses`, in one mesh in render space. They
// lie flat on the ground. Each one has its own uneven edge, picked by the
// person's look. The mesh is empty when nobody in `poses` is dead.
[[nodiscard]] MeshData buildStains(std::span<const PedestrianPose> poses);

} // namespace haganav::core
