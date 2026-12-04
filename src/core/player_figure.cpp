#include "core/player_figure.hpp"

#include "core/art/person_mesh.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/math.hpp"
#include "core/walk_cycle.hpp"

#include <cmath>
#include <numbers>

namespace haganav::core {

float lerpAngle(float from, float to, float t) {
    // std::remainder brings the turn into -pi to pi: the short way round.
    const float turn = std::remainder(to - from, 2.0F * std::numbers::pi_v<float>);
    return from + (turn * t);
}

PlayerFigure buildPlayerFigure(const World& world, float alpha) {
    const Vec2 position = lerp(world.previousPlayerPosition(), world.playerPosition(), alpha);
    const float facing = lerpAngle(world.previousPlayerFacing(), world.playerFacing(), alpha);
    const WalkState walk = lerpWalk(world.previousPlayerWalk(), world.playerWalk(), alpha);

    PlayerFigure figure;
    figure.body = placeMesh(buildPersonMesh(walk.phase, walk.stride, kPlayerColors), position,
                            facing, kPlayerDrawScale);
    figure.shadow = shadowOfMesh(figure.body);
    return figure;
}

} // namespace haganav::core
