#pragma once

// Weapon spots (#346): the marked places on the sidewalks where the player
// buys the gun and ammo. A spot is only a point. It is not solid, and it never
// runs out.
//
// This is pure logic with no raylib.

#include "core/collision_map.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/weapon.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstdint>
#include <vector>

namespace haganav::core {

// --- Where they are -------------------------------------------------------------

// The game's spots come from this seed. It is their own, like every other one.
inline constexpr std::uint32_t kWeaponSpotSeed = 6;

// The city is cut into squares about this wide, and each one with a free
// sidewalk gets one spot. The minimap shows 330 m around the player, so a spot
// is usually on it.
inline constexpr float kWeaponSpotSquare = 400.0F; // meters

// Two spots are never closer than this. A square whose sidewalks are all closer
// to another spot gets none: that spot serves it too.
inline constexpr float kWeaponSpotGap = 200.0F; // meters

// One spot is this close to the player's start, so a new player finds it. It
// is not right at the start: the player should not stand on it already.
inline constexpr float kStartSpotNearest = 10.0F;  // meters
inline constexpr float kStartSpotFarthest = 30.0F; // meters

// Picks the weapon spots of a city. Each one is on a sidewalk, off every road
// for cars, and free for the player to stand on (see canStandAt() in spawn.hpp).
//
// The first one is near `start`, if there is a free sidewalk there. A spot that
// the player can walk straight to wins over one behind a wall. The other
// spots follow square by square, from the south-west. A city without sidewalks
// has none.
//
// The same map and seed always give the same spots.
[[nodiscard]] std::vector<Vec2> placeWeaponSpots(const CityMap& map, const CollisionMap& solids,
                                                 Vec2 start, std::uint32_t seed);

// --- What they sell -------------------------------------------------------------

// On foot, the player buys at a spot whose point is this close to their center.
inline constexpr float kBuyReach = 1.0F; // meters

// What a weapon spot says when the player presses the buy key.
enum class BuyAnswer : std::uint8_t {
    Bought,
    TooLittleCash,
    AmmoFull, // one more pack does not fit under kMaxAmmo
};

// Buys one thing. Without a gun, that is the gun with one pack of ammo, for
// kGunPrice. With a gun, it is one more pack, for kAmmoPrice.
// Any answer but Bought changes nothing. The player never pays for shots that
// they cannot carry, so a pack must fit as a whole.
[[nodiscard]] BuyAnswer buyGunOrAmmo(Wallet& wallet, Weapon& weapon);

} // namespace haganav::core
