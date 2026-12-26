#include "core/art/person_mesh.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/combat/weapon.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp"
#include "core/player_figure.hpp"
#include "core/player_scale.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <vector>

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

namespace {

// The height of the highest point of a mesh, in meters.
float topOf(const MeshData& mesh) {
    float top = 0.0F;
    for (const Vec3 p : mesh.positions) {
        top = std::fmax(top, p.y);
    }
    return top;
}

constexpr float kStandingTop = kPersonHeight * kPlayerFigureScale;

// How far the player's figure reaches from the feet: behind them, and in front
// of them.
struct Reach {
    float back = 0.0F;
    float front = 0.0F;
};

Reach reachOf(const MeshData& mesh, const World& world) {
    const Vec2 at = world.playerPosition();
    const Vec2 ahead{std::cos(world.playerFacing()), std::sin(world.playerFacing())};
    Reach reach;
    for (const Vec3 p : mesh.positions) {
        const float forward = ((p.x - at.x) * ahead.x) + ((-p.z - at.y) * ahead.y);
        reach.front = std::fmax(reach.front, forward);
        reach.back = std::fmax(reach.back, -forward);
    }
    return reach;
}

// A town with one house, 20 m by 10 m, whose south wall lies along y = 0.
CityMap townWithOneHouse() {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-50.0F, -50.0F};
    map.city.boundsMax = {50.0F, 50.0F};
    MapBuilding house;
    house.height = 6.0F;
    house.footprint = {{-10.0F, 0.0F}, {10.0F, 0.0F}, {10.0F, 10.0F}, {-10.0F, 10.0F}};
    map.buildings.push_back(house);
    return map;
}

} // namespace

TEST_CASE("the figure falls flat on its back when the player's health runs out") {
    World world;
    world.setPlayerHealth({.points = 0.0F});
    world.update({});
    REQUIRE(world.playerDown());
    // In this step the player still stands. The fall takes 0.25 s.
    CHECK(topOf(buildPlayerFigure(world, 1.0F)) == doctest::Approx(kStandingTop));
    for (int i = 0; i < 8; ++i) {
        world.update({});
    }
    const float halfway = topOf(buildPlayerFigure(world, 1.0F));
    CHECK(halfway < 0.9F * kStandingTop);
    CHECK(halfway > 0.4F * kStandingTop);
    for (int i = 0; i < 7; ++i) {
        world.update({});
    }

    // Flat until the clinic, with the head behind the feet. The loop has a
    // limit, so it also ends if a broken game never moves the player.
    for (int i = 0; i < 2 * kPlayerDownSteps && world.playerDown(); ++i) {
        const MeshData lying = buildPlayerFigure(world, 1.0F);
        REQUIRE(lying.triangleCount() == kPersonTriangles); // no stain and no gun
        REQUIRE(topOf(lying) < 0.4F * kStandingTop);
        const Reach reach = reachOf(lying, world);
        REQUIRE(reach.back == doctest::Approx(kStandingTop).epsilon(0.01));
        REQUIRE(reach.front < 0.5F);
        world.update({});
    }
    REQUIRE(world.clinicVisits() == 1);
    CHECK(topOf(buildPlayerFigure(world, 1.0F)) == doctest::Approx(kStandingTop));
}

TEST_CASE("a player who runs and falls lies still, with the limbs at rest") {
    World world;
    InputState east;
    east.move = {1.0F, 0.0F};
    east.run = true;
    for (int i = 0; i < 20; ++i) {
        world.update(east);
    }
    REQUIRE(world.playerWalk().stride > 0.0F);
    world.setPlayerDownSteps(kPlayerDownSteps / 2);
    // Both feet point up, side by side. So the two shoes are the same height.
    const MeshData lying = buildPlayerFigure(world, 1.0F);
    float left = 0.0F;
    float right = 0.0F;
    const Vec2 at = world.playerPosition();
    for (std::size_t i = 0; i < lying.positions.size(); ++i) {
        if (lying.colors[i].r == lying.colors[i].g) { // only the shoes, see above
            float& side = -lying.positions[i].z > at.y ? left : right;
            side = std::fmax(side, lying.positions[i].y);
        }
    }
    CHECK(left > 0.0F);
    CHECK(left == doctest::Approx(right));
}

TEST_CASE("a lying player does not hold the gun out in front") {
    World world;
    world.giveWeapon(kAmmoPack);
    world.setPlayerDownSteps(kPlayerDownSteps - 1);
    CHECK(buildPlayerFigure(world, 1.0F).triangleCount() == kPersonTriangles);
    world.setPlayerDownSteps({});
    CHECK(buildPlayerFigure(world, 1.0F).triangleCount() == kPersonTriangles + kGunTriangles);
}

TEST_CASE("a player whose health runs out in a car stays out of sight") {
    World world;
    const Vec2 car = world.carPosition(0);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar().has_value());
    world.setPlayerDownSteps(kPlayerDownSteps / 2);
    CHECK(buildPlayerFigure(world, 1.0F).positions.empty());
}

TEST_CASE("a player who falls next to a house does not lie inside it") {
    World world(townWithOneHouse());
    // The player walks away from the wall behind them. So the head would fall
    // into the house. A lying player is 3.4 m long.
    world.placePlayer({0.0F, -4.0F});
    InputState south;
    south.move = {0.0F, -1.0F};
    for (int i = 0; i < 20; ++i) {
        world.update(south);
    }
    REQUIRE(std::sin(world.playerFacing()) < -0.99F);
    // 2.8 m from the wall. A pedestrian (2.3 m long) would still fit here.
    world.placePlayer({0.0F, -2.8F});
    const Vec2 feet = world.playerPosition();
    REQUIRE(world.solids());
    REQUIRE_FALSE(world.solids()->overlapsBox(fallStrip(feet, world.playerFacing(), 1.0F)));

    world.setPlayerDownSteps(kPlayerDownSteps / 2);
    const MeshData lying = buildPlayerFigure(world, 1.0F);
    CHECK(topOf(lying) < 0.4F * kStandingTop); // it turned, and still lies flat
    for (const Vec3 p : lying.positions) {
        REQUIRE(-p.z < 0.0F); // south of the wall
    }
}
