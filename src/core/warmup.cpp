#include "core/warmup.hpp"

#include "core/input.hpp"

#include <format>

namespace haganav::core {

void runWarmup(World& world, int steps) {
    // A fresh InputState means that no key is down and the mouse does nothing.
    const InputState nothing;
    for (int i = 0; i < steps; ++i) {
        world.update(nothing);
    }
}

std::string warmupLine(const World& world, int steps) {
    const Vec2 player = world.playerPosition();
    return std::format("warmup: {} steps, wanted level {}, {} AI cars, {} people, "
                       "player at {:.2f},{:.2f}",
                       steps, world.wanted().level(), world.activeTrafficCount(),
                       world.activePedestrianCount(), player.x, player.y);
}

} // namespace haganav::core
