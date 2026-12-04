#include "core/player_figure.hpp"

#include "core/art/person_mesh.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/math.hpp"
#include "core/player.hpp"
#include "core/walk_cycle.hpp"

namespace haganav::core {

PlayerFigure buildPlayerFigure(const World& world, float alpha) {
    const Vec2 position = lerp(world.previousPlayerPosition(), world.playerPosition(), alpha);
    // The short way round, so the figure never spins at the -pi/pi seam.
    const float facing = lerpFacing(world.previousPlayerFacing(), world.playerFacing(), alpha);
    const WalkState walk = lerpWalk(world.previousPlayerWalk(), world.playerWalk(), alpha);

    PlayerFigure figure;
    figure.body = placeMesh(buildPersonMesh(walk.phase, walk.stride, kPlayerColors), position,
                            facing, kPlayerDrawScale);
    figure.shadow = shadowOfMesh(figure.body);
    return figure;
}

} // namespace haganav::core
