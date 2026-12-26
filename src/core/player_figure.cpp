#include "core/player_figure.hpp"

#include "core/combat/fallen.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/walk_cycle.hpp"

#include <numbers>
#include <optional>

namespace haganav::core {

namespace {

// The player `steps` steps after their health ran out.
MeshData buildLyingPlayer(const World& world, Vec2 position, float facing, int steps) {
    // Lying flat is a quarter turn backward.
    constexpr float kQuarterTurn = std::numbers::pi_v<float> / 2.0F;
    // downAmount() reads only the age. So the player falls as fast as
    // everyone else on the street.
    PedestrianPose pose{
        .position = position, .facing = facing, .down = downAmount(FallenPerson{.age = steps})};
    if (const std::optional<CollisionMap>& solids = world.solids()) {
        pose = keepFallClear(pose, *solids, kPlayerFigureScale);
    }
    // Phase 0 and stride 0: someone who falls does not walk.
    return placeMesh(buildTippedPersonMesh(0.0F, 0.0F, kPlayerColors, pose.down * kQuarterTurn),
                     pose.position, pose.facing, kPlayerFigureScale);
}

} // namespace

MeshData buildPlayerFigure(const World& world, float alpha) {
    if (world.playerCar()) {
        return {}; // the player sits inside the car, out of sight
    }
    const Vec2 position = lerp(world.previousPlayerPosition(), world.playerPosition(), alpha);
    // The short way round, so the figure never spins at the -pi/pi seam.
    const float facing = lerpFacing(world.previousPlayerFacing(), world.playerFacing(), alpha);
    if (const std::optional<int> steps = world.playerDownSteps()) {
        return buildLyingPlayer(world, position, facing, *steps);
    }
    const WalkState walk = lerpWalk(world.previousPlayerWalk(), world.playerWalk(), alpha);
    const Hands hands = world.weapon().hasGun ? Hands::Gun : Hands::Empty;
    return placeMesh(buildPersonMesh(walk.phase, walk.stride, kPlayerColors, hands), position,
                     facing, kPlayerFigureScale);
}

} // namespace haganav::core
