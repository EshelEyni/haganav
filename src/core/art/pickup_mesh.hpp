#pragma once

// What the player can pick up or buy, as it is drawn on the ground: the cash
// that dead people drop, and the open crate that marks each weapon spot. See
// "Weapons" and "Cash on the ground" in docs/art-direction.md.
//
// This is pure geometry with no raylib, so the tests can check it.

#include "core/color.hpp"
#include "core/combat/cash.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace haganav::core {

// --- The crate of a weapon spot -------------------------------------------------

// The crate is low on purpose. A weapon spot is in the middle of the sidewalk
// and it is not solid, so people walk right through the crate. It only comes
// up to their shins, so from above they seem to step over it.
inline constexpr float kCrateLength = 1.4F; // meters, along the street
inline constexpr float kCrateWidth = 0.9F;  // meters, across the sidewalk
inline constexpr float kCrateHeight = 0.3F; // meters

inline constexpr Rgba kCrateWood{0x7b, 0x63, 0x34, 255};
inline constexpr Rgba kCrateInside{0x5a, 0x4a, 0x32, 255};
inline constexpr Rgba kCrateStripe{0xc8, 0x64, 0x1c, 255}; // the player accent

// Where the crate of one weapon spot stands.
struct WeaponCrate {
    Vec2 position;
    float heading = 0.0F; // radians. The long side points this way: 0 is east.
};

// One crate for each spot, in the same order. Each one is turned along the
// closest street that has a sidewalk, so it does not stand askew. Without such
// a street, the crate points east.
//
// It looks at every road, so call it once and keep the result.
[[nodiscard]] std::vector<WeaponCrate> placeWeaponCrates(const CityMap& map,
                                                         std::span<const Vec2> spots);

// --- What is drawn --------------------------------------------------------------

// The cash color of the HUD.
inline constexpr Rgba kCashColor{0xe3, 0xb9, 0x4a, 255};

// When the view is taller than this many meters, no crate and no cash is
// drawn. A crate is then under 4 pixels long in the 800-pixel-tall window.
// People and full car shapes stop at the same height.
inline constexpr float kMaxPickupViewHeight = 300.0F;

// A crate or a stack of notes fits in a square this far around its middle, at
// any heading.
inline constexpr float kPickupReach = 0.9F; // meters

// Each box has 10 triangles: its underside is left out, because nobody can
// see it.
inline constexpr std::size_t kCrateTriangles = std::size_t{11} * 10;
inline constexpr std::size_t kCashTriangles = std::size_t{3} * 10;

// The crates and the cash that touch `view`, in one mesh, in render space.
// A view taller than kMaxPickupViewHeight gets none.
//
// Every stack of cash looks the same, whatever it is worth. But each one is
// turned its own way, which it keeps for as long as it lies there.
[[nodiscard]] MeshData buildPickupMesh(std::span<const WeaponCrate> crates,
                                       std::span<const CashDrop> cash, GroundBox view);

} // namespace haganav::core
