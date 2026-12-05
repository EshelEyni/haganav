#pragma once

// A car, built from simple shapes in code: a lower body with a hood and a
// trunk, a narrower cabin with dark windows, four wheels, headlights and
// tail lights. See "Cars" in docs/art-direction.md. No shape, name or
// badge comes from a real car or from another game.
//
// This is pure geometry with no raylib, so the tests can check it.

#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace haganav::core {

// How tall a car is drawn, in meters. It is for drawing only: physics sees
// a car as a flat box on the ground.
inline constexpr float kCarBodyHeight = 1.45F;

// Many cars can be on screen at once, so one car stays small.
inline constexpr std::size_t kMaxCarTriangles = 300;

// The 10 body colors from the palette in docs/art-direction.md. They are
// muted, like the rest of the city.
inline constexpr std::array<Rgba, 10> kCarBodyColors{{
    {0x6e, 0x2a, 0x2a, 255}, // dark red
    {0xb9, 0xb8, 0xb2, 255}, // off-white
    {0x2f, 0x4d, 0x4a, 255}, // dark teal
    {0x33, 0x48, 0x5e, 255}, // dull blue
    {0x7b, 0x63, 0x34, 255}, // olive brown
    {0x4a, 0x42, 0x52, 255}, // plum gray
    {0x85, 0x89, 0x8c, 255}, // gray
    {0x28, 0x28, 0x2c, 255}, // black
    {0x8f, 0x87, 0x5f, 255}, // khaki
    {0xa7, 0xa4, 0x9b, 255}, // light gray
}};

// The parts that look the same on every car.
inline constexpr Rgba kCarWindow{0x27, 0x30, 0x38, 255};
inline constexpr Rgba kCarWindowReflection{0x5c, 0x6b, 0x78, 255};
inline constexpr Rgba kCarTire{0x28, 0x28, 0x2c, 255};
inline constexpr Rgba kCarHeadlight{0xff, 0xf6, 0xc8, 255};
inline constexpr Rgba kCarTailLight{0xd2, 0x30, 0x30, 255};

// The stripe on the car the player drives. It is the player accent, the
// same orange as the player's shirt, so the player is easy to spot.
inline constexpr Rgba kPlayerCarStripe{0xc8, 0x64, 0x1c, 255};

// The colors of one car. Only the body changes from car to car.
struct CarColors {
    Rgba body;
};

// Picks a parked car's colors from its `look`, a random number the car
// keeps for its whole life. The same look always gives the same colors.
[[nodiscard]] CarColors carColors(std::uint32_t look);

// Builds a car that fills a box of `halfSize` (x: half the length, y: half
// the width) and kCarBodyHeight. The wheels poke out about 2 cm past the
// sides, so they show a little from above.
// Both parts of halfSize must be above 0 and the heading must be a real
// number. If not, the mesh is empty.
//
// The mesh is in the car's own space, in render axes: the car faces east
// (+x), up is +y, the wheels stand on height 0, and the box is centered on
// the origin. placeMesh() in person_mesh.hpp then puts it in the world.
// Every triangle is counter-clockwise seen from outside, so the GPU draws
// its outer side.
//
// `heading` is where the car will face in the world, in radians: 0 is east
// and pi/2 is north. It does not turn the mesh. It only decides which sides
// the sun lights, because the sun stays in the south-west while the car
// turns. Pass the same heading to placeMesh().
//
// With `playerAccent`, a kPlayerCarStripe stripe runs along the middle of
// the hood and the roof. It is the car the player drives. Only the colors
// change: the triangles are the same with or without the stripe.
[[nodiscard]] MeshData buildCarMesh(Vec2 halfSize, float heading, const CarColors& colors,
                                    bool playerAccent);

// The car as seen from far away, where it is only a few pixels long. Its
// wheels, lamps and rounded corners would be smaller than a pixel there. So
// it is just two blocks: the body up to the hood, as big as the whole box,
// and the cabin with its leaning dark windows and its roof. That is about
// 20 triangles, not about 220, so hundreds of far cars stay cheap to draw.
// Everything else works as in buildCarMesh(): the same space, sizes,
// heading rule and sun shading. It has no stripe.
[[nodiscard]] MeshData buildFarCarMesh(Vec2 halfSize, float heading, const CarColors& colors);

} // namespace haganav::core
