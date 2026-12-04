#include "core/art/person_mesh.hpp"
#include "core/input.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/player_figure.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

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

} // namespace

TEST_CASE("lerpAngle turns the short way round") {
    CHECK(lerpAngle(0.0F, 1.0F, 0.5F) == doctest::Approx(0.5F));
    CHECK(lerpAngle(0.3F, 0.3F, 0.7F) == doctest::Approx(0.3F));
    // From just under pi to just over -pi: both point west. Halfway is pi
    // (west again), not 0 (east).
    const float halfway = lerpAngle(kPi - 0.1F, -kPi + 0.1F, 0.5F);
    CHECK(std::cos(halfway) == doctest::Approx(-1.0F));
    CHECK(lerpAngle(kPi - 0.1F, -kPi + 0.1F, 1.0F) == doctest::Approx(kPi + 0.1F));
}

TEST_CASE("the figure stands where the player is, with its shadow to the north-east") {
    World world;
    InputState north;
    north.move = {0.0F, 1.0F};
    for (int i = 0; i < 30; ++i) {
        world.update(north);
    }
    const Vec2 at = world.playerPosition();
    const PlayerFigure figure = buildPlayerFigure(world, 1.0F);
    REQUIRE(figure.body.triangleCount() > 0);
    const Vec2 middle = groundCenter(figure.body);
    CHECK(std::hypot(middle.x - at.x, middle.y - at.y) < 0.3F);
    // The figure is drawn kPlayerDrawScale times as tall as a person.
    float top = 0.0F;
    for (const Vec3 p : figure.body.positions) {
        top = std::fmax(top, p.y);
    }
    CHECK(top == doctest::Approx(kPersonHeight * kPlayerDrawScale).epsilon(0.01));

    // The shadow lies flat, in the mask color, and away from the sun.
    REQUIRE(figure.shadow.triangleCount() > 0);
    for (const Vec3 p : figure.shadow.positions) {
        CHECK(p.y == 0.0F);
    }
    for (const Rgba c : figure.shadow.colors) {
        CHECK(c == kShadowCoverage);
    }
    const Vec2 shade = groundCenter(figure.shadow);
    CHECK(shade.x > at.x + 0.1F);
    CHECK(shade.y > at.y + 0.1F);
}

TEST_CASE("the figure moves smoothly between two steps") {
    World world;
    InputState east;
    east.move = {1.0F, 0.0F};
    for (int i = 0; i < 20; ++i) {
        world.update(east);
    }
    const float x0 = groundCenter(buildPlayerFigure(world, 0.0F).body).x;
    const float xHalf = groundCenter(buildPlayerFigure(world, 0.5F).body).x;
    const float x1 = groundCenter(buildPlayerFigure(world, 1.0F).body).x;
    CHECK(x0 < xHalf);
    CHECK(xHalf < x1);
    CHECK(
        x1 - x0 ==
        doctest::Approx(world.playerPosition().x - world.previousPlayerPosition().x).epsilon(0.2));
}
