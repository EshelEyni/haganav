#include "core/car_figures.hpp"

#include "core/art/person_mesh.hpp" // placeMesh
#include "core/car.hpp"             // kCarHalfSize
#include "core/map/sun_shadow.hpp"
#include "core/player.hpp" // lerpFacing

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <optional>
#include <utility>

namespace haganav::core {

namespace {

// The wheels poke 2 cm out past the sides of the car's box. This covers
// them, with room to spare.
constexpr float kWheelMargin = 0.05F;

// Where a car is drawn in one frame.
struct CarPose {
    Vec2 position;
    float heading = 0.0F;
};

CarPose poseAt(const World& world, std::size_t car, float alpha) {
    return {lerp(world.previousCarPosition(car), world.carPosition(car), alpha),
            // The short way round, so a car never spins at the -pi/pi seam.
            lerpFacing(world.previousCarHeading(car), world.carHeading(car), alpha)};
}

// Adds the triangles of `from` to the end of `to`.
void append(MeshData& to, const MeshData& from) {
    to.positions.insert(to.positions.end(), from.positions.begin(), from.positions.end());
    to.uvs.insert(to.uvs.end(), from.uvs.begin(), from.uvs.end());
    to.colors.insert(to.colors.end(), from.colors.begin(), from.colors.end());
}

// Empties a mesh. clear() keeps the memory the vectors already hold, so
// the next frame can fill them again without asking for new memory.
void clearMesh(MeshData& mesh) {
    mesh.positions.clear();
    mesh.uvs.clear();
    mesh.colors.clear();
}

} // namespace

CarFigure buildCarFigure(Vec2 position, float heading, const CarColors& colors, bool playerAccent,
                         CarDetail detail) {
    // The same heading goes to both calls. The car mesh only uses it to
    // light the sides that face the sun, and placeMesh() turns the car to it.
    // The scale is 1: the car is drawn life size, like its physics box.
    // (The car mesh does not stretch heights with the size, so a scale
    // would bend the car's shape anyway.)
    const MeshData mesh = detail == CarDetail::Far
                              ? buildFarCarMesh(kCarHalfSize, heading, colors)
                              : buildCarMesh(kCarHalfSize, heading, colors, playerAccent);
    CarFigure figure;
    figure.body = placeMesh(mesh, position, heading, 1.0F);
    figure.shadow = shadowOfMesh(figure.body);
    return figure;
}

GroundBox carFigureBounds(Vec2 position) {
    // The farthest a corner gets from the center, at any heading.
    const float reach = std::hypot(kCarHalfSize.x, kCarHalfSize.y + kWheelMargin);
    // The shadow of the roof's corner lands farthest to the north-east. A
    // light bar is a little higher than the roof. But it stands near the
    // middle of the car, so its shadow stays inside this box too.
    const Vec2 shadow = shadowPoint({}, kCarHeight);
    return {{position.x - reach, position.y - reach},
            {position.x + reach + shadow.x, position.y + reach + shadow.y}};
}

std::vector<std::size_t> carsInView(const World& world, float alpha, GroundBox view,
                                    std::size_t maxCars) {
    const Vec2 middle{(view.min.x + view.max.x) / 2.0F, (view.min.y + view.max.y) / 2.0F};
    // A car in view, and how far it is from the middle (squared: no square
    // root is needed to compare distances).
    struct Seen {
        float distanceSquared = 0.0F;
        std::size_t car = 0;
    };
    std::vector<Seen> seen;
    for (std::size_t car = 0; car < world.carCount(); ++car) {
        // An inactive pool car is out of the world, so it is never drawn.
        if (!world.carActive(car)) {
            continue;
        }
        const Vec2 at = poseAt(world, car, alpha).position;
        // A car with a broken (NaN) position fails every comparison, so it
        // is never in view.
        if (!overlaps(carFigureBounds(at), view)) {
            continue;
        }
        const float dx = at.x - middle.x;
        const float dy = at.y - middle.y;
        seen.push_back({(dx * dx) + (dy * dy), car});
    }
    if (seen.size() > maxCars) {
        // nth_element only sorts part of the list: the closest maxCars cars
        // end up in front, in no special order. That is all we need, and it
        // is faster than a full sort. Equal distances go by car index, so
        // the same world always keeps the same cars.
        const auto closer = [](const Seen& a, const Seen& b) {
            return std::pair(a.distanceSquared, a.car) < std::pair(b.distanceSquared, b.car);
        };
        const auto cut = seen.begin() + static_cast<std::ptrdiff_t>(maxCars);
        std::nth_element(seen.begin(), cut, seen.end(), closer);
        seen.erase(cut, seen.end());
    }
    std::vector<std::size_t> cars;
    cars.reserve(seen.size());
    for (const Seen& s : seen) {
        cars.push_back(s.car);
    }
    std::ranges::sort(cars);
    return cars;
}

CarColors carColorsOf(const World& world, std::size_t car) {
    return world.carIsPolice(car) ? kPoliceCarColors : carColors(world.carLook(car));
}

const CarFigures& CarFigureBuilder::build(const World& world, float alpha, GroundBox view) {
    const std::optional<std::size_t> playerCar = world.playerCar();
    const bool farView = view.max.y - view.min.y > kFarCarViewHeight;
    figures_.built = 0;
    next_.clear();
    // Both lists are sorted by car index. So one walk along kept_ finds every
    // car that was drawn last frame too.
    auto old = kept_.begin();
    for (const std::size_t car : carsInView(world, alpha, view, maxCars_)) {
        const CarPose pose = poseAt(world, car, alpha);
        const bool accent = playerCar == car;
        // The player's car keeps its full shape, so its stripe always shows.
        const CarDetail detail = farView && !accent ? CarDetail::Far : CarDetail::Full;
        while (old != kept_.end() && old->car < car) {
            ++old;
        }
        // The numbers must match exactly. A car at rest has the very same
        // position and heading in every frame, so it matches. Any change at
        // all, even a tiny one, means the car moved, and it is built again.
        const bool same = old != kept_.end() && old->car == car &&
                          old->position.x == pose.position.x &&
                          old->position.y == pose.position.y && old->heading == pose.heading &&
                          old->accent == accent && old->detail == detail;
        if (same) {
            // std::move hands the meshes over without copying them.
            next_.push_back(std::move(*old));
        } else {
            next_.push_back({.car = car,
                             .position = pose.position,
                             .heading = pose.heading,
                             .accent = accent,
                             .detail = detail,
                             .figure = buildCarFigure(pose.position, pose.heading,
                                                      carColorsOf(world, car), accent, detail)});
            ++figures_.built;
        }
    }
    // The cars that left the view stay behind in the old list. clear()
    // frees their meshes.
    kept_.swap(next_);
    next_.clear();

    clearMesh(figures_.parked);
    clearMesh(figures_.playerCar);
    clearMesh(figures_.shadows);
    for (const Kept& k : kept_) {
        append(k.accent ? figures_.playerCar : figures_.parked, k.figure.body);
        append(figures_.shadows, k.figure.shadow);
    }
    return figures_;
}

} // namespace haganav::core
