#include "core/art/person_mesh.hpp"
#include "core/car.hpp"
#include "core/combat/weapon.hpp"
#include "core/input.hpp"
#include "core/map/city_mesh.hpp"
#include "core/player.hpp"
#include "core/player_figure.hpp"
#include "core/player_scale.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>

using namespace haganav::core;

namespace {

// The middle of a mesh's points on the ground plane (x east, y north).
Vec2 groundCenter(const MeshData& mesh) {
    Vec2 sum;
    for (const Vec3 p : mesh.positions) {
        sum.x += p.x;
        sum.y -= p.z;
    }
    const auto n = static_cast<float>(mesh.positions.size());
    return {sum.x / n, sum.y / n};
}

// How far east the middle of the left shoe is. The person faces east, so
// its left side is north, which is -z in render space. Only the shoes have
// equal red and green in their colors, and the darker side faces keep that.
float leftShoeEast(const MeshData& mesh) {
    float sum = 0.0F;
    int count = 0;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        const Rgba c = mesh.colors[i];
        if (c.r == c.g && mesh.positions[i].z < 0.0F) {
            sum += mesh.positions[i].x;
            ++count;
        }
    }
    REQUIRE(count > 0);
    return sum / static_cast<float>(count);
}

} // namespace

TEST_CASE("the figure stands where the player is, 1.95 times the size of a person") {
    World world;
    InputState north;
    north.move = {0.0F, 1.0F};
    for (int i = 0; i < 30; ++i) {
        world.update(north);
    }
    const Vec2 at = world.playerPosition();
    const MeshData figure = buildPlayerFigure(world, 1.0F);
    REQUIRE(figure.triangleCount() > 0);
    const Vec2 middle = groundCenter(figure);
    CHECK(std::hypot(middle.x - at.x, middle.y - at.y) < kPlayerRadius);
    // The player is a person kPlayerSizeScale times bigger than life, so its
    // shoulders match its physics circle. It is then drawn kPlayerDrawScale
    // times larger again.
    CHECK(kPlayerSizeScale * kPersonShoulderWidth == doctest::Approx(2.0F * kPlayerRadius));
    CHECK(kPlayerFigureScale == doctest::Approx(1.95F));
    // The drawn figure is much wider than the circle, but the circle stays
    // small enough for 1.2 m garden gates (#145).
    CHECK(kPlayerRadius == doctest::Approx(0.45F));
    float top = 0.0F;
    for (const Vec3 p : figure.positions) {
        top = std::fmax(top, p.y);
    }
    CHECK(top == doctest::Approx(kPersonHeight * kPlayerFigureScale).epsilon(0.01));
}

TEST_CASE("the figure moves smoothly between two steps") {
    World world;
    InputState east;
    east.move = {1.0F, 0.0F};
    for (int i = 0; i < 20; ++i) {
        world.update(east);
    }
    const float x0 = groundCenter(buildPlayerFigure(world, 0.0F)).x;
    const float xHalf = groundCenter(buildPlayerFigure(world, 0.5F)).x;
    const float x1 = groundCenter(buildPlayerFigure(world, 1.0F)).x;
    CHECK(x0 < xHalf);
    CHECK(xHalf < x1);
    CHECK(
        x1 - x0 ==
        doctest::Approx(world.playerPosition().x - world.previousPlayerPosition().x).epsilon(0.2));
}

namespace {

// How far the player's left foot slides on the ground in one step at
// `speed`, as a fraction of the step.
//
// At phase 0.25 the left foot is furthest forward: it lands. At phase 0.75
// it is furthest back: it lifts off. In between, the player moves half a
// cycle. A foot on the ground should not move over that time. If the cycle
// were too short for the figure's size, the foot would slide back. If it
// were too long, the foot would slide forward.
float footSlide(float speed) {
    const float stride = strideAt(speed);
    const float halfCycle = cycleMeters(speed) / 2.0F;
    const MeshData lands =
        placeMesh(buildPersonMesh(0.25F, stride, kPlayerColors), {}, 0.0F, kPlayerFigureScale);
    const MeshData lifts = placeMesh(buildPersonMesh(0.75F, stride, kPlayerColors),
                                     {halfCycle, 0.0F}, 0.0F, kPlayerFigureScale);
    return (leftShoeEast(lifts) - leftShoeEast(lands)) / halfCycle;
}

} // namespace

// The swing is a smooth wave, not a real stance, so a little slide could be
// left. The cycle lengths come from the leg size, so almost none is. Less
// than a twentieth of a step is hard to see.
TEST_CASE("a walking foot stays about where it landed") {
    CHECK(std::abs(footSlide(kWalkSpeed)) < 0.05F);
}

TEST_CASE("a running foot stays about where it landed") {
    CHECK(std::abs(footSlide(kRunSpeed)) < 0.05F);
}

TEST_CASE("the figure is empty while the player sits in a car") {
    World world;
    // Stand 1 m from the side of the first test car, and get in.
    const Vec2 car = world.carPosition(0);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    CHECK_FALSE(buildPlayerFigure(world, 1.0F).positions.empty());
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar().has_value());
    CHECK(buildPlayerFigure(world, 0.0F).positions.empty());
    CHECK(buildPlayerFigure(world, 1.0F).positions.empty());
    // E again in the car at rest: the player gets out, and shows again.
    world.update(pressE);
    REQUIRE_FALSE(world.playerCar().has_value());
    CHECK_FALSE(buildPlayerFigure(world, 1.0F).positions.empty());
}

TEST_CASE("the player holds the gun only while they have one") {
    World world;
    const MeshData before = buildPlayerFigure(world, 1.0F);
    CHECK(before.triangleCount() == kPersonTriangles);
    world.giveWeapon(kAmmoPack);
    const MeshData armed = buildPlayerFigure(world, 1.0F);
    CHECK(armed.triangleCount() == kPersonTriangles + kGunTriangles);

    // The gun points the way the player faces: that is where a shot goes.
    const Vec2 at = world.playerPosition();
    const float facing = world.playerFacing();
    float reach = 0.0F;
    for (std::size_t i = 3 * kPersonTriangles; i < armed.positions.size(); ++i) {
        const Vec2 out{armed.positions[i].x - at.x, -armed.positions[i].z - at.y};
        reach = std::fmax(reach, (out.x * std::cos(facing)) + (out.y * std::sin(facing)));
    }
    CHECK(reach == doctest::Approx(kGunReach * kPlayerFigureScale));

    // Without the gun, the player looks as before.
    world.setWeapon({});
    const MeshData after = buildPlayerFigure(world, 1.0F);
    CHECK(after.colors == before.colors);
    REQUIRE(after.positions.size() == before.positions.size());
    for (std::size_t i = 0; i < after.positions.size(); ++i) {
        CHECK(after.positions[i].x == before.positions[i].x);
        CHECK(after.positions[i].y == before.positions[i].y);
        CHECK(after.positions[i].z == before.positions[i].z);
    }
}
