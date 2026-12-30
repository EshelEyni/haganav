#pragma once

// The small phone over each person who is calling the police. It tells the
// player who is calling, so the chase lights do not come out of nowhere. See
// "The phone over a caller" in docs/art-direction.md.
//
// This is pure geometry with no raylib, so the tests can check it.

#include "core/art/box_mesh.hpp"
#include "core/collision_map.hpp"
#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"
#include "core/world.hpp"

#include <cstddef>
#include <span>
#include <vector>

namespace haganav::core {

// Much bigger than a real phone, or nobody would see it. At the closest zoom
// it is about 8 x 15 pixels.
inline constexpr float kPhoneWidth = 0.5F;  // meters, from west to east
inline constexpr float kPhoneHeight = 0.9F; // meters, from south to north

inline constexpr Rgba kPhoneBody{0x14, 0x10, 0x18, 255};
inline constexpr Rgba kPhoneScreen{0x8f, 0xd0, 0xff, 255};

// When the view is taller than this many meters, no phone is drawn. It is the
// same height as for the people under them (kMaxPedestrianViewHeight).
inline constexpr float kMaxPhoneViewHeight = 300.0F;

// Two boxes: the body, and the screen on top of it.
inline constexpr std::size_t kPhoneTriangles = 2 * kBoxTriangles;

// Where one phone is.
struct PhonePlace {
    Vec2 head;           // the middle of the phone is over this ground point
    float bottom = 0.0F; // its underside, in meters above the ground
};

// The place over the head of one caller, `alpha` of the way from the previous
// simulation step to the current one (0 to 1). A caller whom a car knocked
// down lies on the ground, and their head is about 2 m from their feet. The
// phone goes along with it. `solids` may be null. If not, it must be the same
// as for the drawn figure, because a wall can change how a person falls.
[[nodiscard]] PhonePlace phonePlace(const Caller& caller, const CollisionMap* solids, float alpha);

// One place for each person in World::callers().
[[nodiscard]] std::vector<PhonePlace> phonePlaces(const World& world, float alpha);

// The phones that touch `view`, in one mesh, in render space. They lie flat, so
// they face the camera, and their long side points north. North is always up on
// the screen, so a phone is upright, whichever way the person walks.
// A view taller than kMaxPhoneViewHeight gets none.
[[nodiscard]] MeshData buildPhoneMesh(std::span<const PhonePlace> places, GroundBox view);

} // namespace haganav::core
