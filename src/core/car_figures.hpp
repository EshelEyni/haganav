#pragma once

// The cars as they are drawn in one frame: each car's body, placed in the
// world between the last two simulation steps, and its sun shadow. See
// "Cars" in docs/art-direction.md.
//
// This is pure logic with no raylib. The raylib layer only sends the
// triangles to the GPU.

#include "core/art/car_mesh.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"
#include "core/world.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace haganav::core {

// The most cars drawn in one frame. Zoomed far out, the view can hold most
// of a city's 3000 parked cars. Then only the ones closest to the middle of
// the view are drawn. At that zoom a car is only a few pixels long, so the
// frame time matters more than the far cars.
inline constexpr std::size_t kMaxDrawnCars = 300;

// When the view is taller than this many meters, parked cars are built far
// (buildFarCarMesh). A car is then under about 12 pixels long in the
// 800-pixel-tall window, so its small parts would not show anyway. The full
// car has about 10 times as many triangles. On an Intel UHD 630, 300 full
// cars and their shadows cost about 20 ms a frame.
inline constexpr float kFarCarViewHeight = 300.0F;

// How much of a car to build.
enum class CarDetail : std::uint8_t {
    Full, // every part (buildCarMesh)
    Far,  // two blocks, for a far view (buildFarCarMesh)
};

// One car as it is drawn: its body and its sun shadow, in render space.
struct CarFigure {
    MeshData body;
    MeshData shadow; // flat on the ground, in kShadowCoverage
};

// Builds one car standing at `position`, turned to `heading` (radians: 0 is
// east, pi/2 is north), in `colors`. With `playerAccent`, it gets the stripe
// of the car the player drives. A Far car never shows that stripe, so the
// player's car is always built Full.
[[nodiscard]] CarFigure buildCarFigure(Vec2 position, float heading, const CarColors& colors,
                                       bool playerAccent, CarDetail detail = CarDetail::Full);

// A box on the ground that holds a car standing at `position`, at any
// heading, and its shadow too.
[[nodiscard]] GroundBox carFigureBounds(Vec2 position);

// The cars to draw at `alpha` of the way from the previous simulation step
// to the current one (0 to 1): each active car whose figure bounds touch
// `view`. An inactive pool car is never drawn (see World::carActive()).
// If more than `maxCars` do, only the `maxCars` closest to the middle of
// `view` are kept. The car indices come back sorted, smallest first.
[[nodiscard]] std::vector<std::size_t> carsInView(const World& world, float alpha, GroundBox view,
                                                  std::size_t maxCars = kMaxDrawnCars);

// The colors of car `car`. A police car always has the same ones. Any other
// car takes them from its look.
[[nodiscard]] CarColors carColorsOf(const World& world, std::size_t car);

// All the cars of one frame, ready to draw.
struct CarFigures {
    MeshData parked;       // every car's body but the player's car
    MeshData playerCar;    // the car the player drives. Empty on foot, or out of view.
    MeshData shadows;      // the shadows of all of them, the player's car too
    std::size_t built = 0; // cars built from scratch this frame; the rest came from memory
};

// Builds the car figures, frame after frame. In a view taller than
// kFarCarViewHeight, every car but the player's is built Far.
//
// A parked car stands still, so its figure is the same in every frame. But
// building one takes about 25 small memory allocations. So the builder keeps
// the figures of the cars it drew last frame. It builds a car again only
// when the car moved, turned, gained or lost the player's stripe, or changed
// its detail as the view zoomed in or out. A car that leaves the view is
// forgotten, so the memory stays small: at most `maxCars` figures.
class CarFigureBuilder {
public:
    explicit CarFigureBuilder(std::size_t maxCars = kMaxDrawnCars) : maxCars_(maxCars) {}

    // The cars seen in `view`, drawn at `alpha` of the way from the previous
    // simulation step to the current one. The result belongs to the
    // builder. It stays the same until the next call.
    const CarFigures& build(const World& world, float alpha, GroundBox view);

private:
    // One car's figure, with the pose, stripe and detail it was built for.
    struct Kept {
        std::size_t car = 0;
        Vec2 position;
        float heading = 0.0F;
        bool accent = false;
        CarDetail detail = CarDetail::Full;
        CarFigure figure;
    };

    std::size_t maxCars_;
    std::vector<Kept> kept_; // the cars drawn last frame, sorted by car index
    std::vector<Kept> next_; // room to sort out the next kept_, reused each frame
    CarFigures figures_;
};

} // namespace haganav::core
