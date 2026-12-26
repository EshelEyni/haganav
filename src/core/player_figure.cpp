#include "core/player_figure.hpp"

#include "core/math.hpp"
#include "core/walk_cycle.hpp"

namespace haganav::core {

MeshData buildPlayerFigure(const World& world, float alpha) {
    if (world.playerCar()) {
        return {}; // the player sits inside the car, out of sight
    }
    const Vec2 position = lerp(world.previousPlayerPosition(), world.playerPosition(), alpha);
    // The short way round, so the figure never spins at the -pi/pi seam.
    const float facing = lerpFacing(world.previousPlayerFacing(), world.playerFacing(), alpha);
    const WalkState walk = lerpWalk(world.previousPlayerWalk(), world.playerWalk(), alpha);
    const Hands hands = world.weapon().hasGun ? Hands::Gun : Hands::Empty;
    return placeMesh(buildPersonMesh(walk.phase, walk.stride, kPlayerColors, hands), position,
                     facing, kPlayerFigureScale);
}

} // namespace haganav::core
