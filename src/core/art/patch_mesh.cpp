#include "core/art/patch_mesh.hpp"

#include "core/art/mulberry32.hpp"

#include <array>
#include <cmath>
#include <numbers>

namespace haganav::core {

void addPatch(MeshData& mesh, const Patch& patch) {
    if (!(patch.radius > 0.0F)) { // also true for NaN
        return;
    }
    Mulberry32 random(patch.seed);
    std::array<Vec2, kPatchTriangles> edge{};
    for (std::size_t i = 0; i < edge.size(); ++i) {
        const float angle = 2.0F * std::numbers::pi_v<float> * static_cast<float>(i) /
                            static_cast<float>(edge.size());
        const float reach = patch.radius * random.range(kPatchMinReach, 1.0F);
        edge.at(i) = {patch.center.x + (reach * std::cos(angle)),
                      patch.center.y + (reach * std::sin(angle))};
    }
    for (std::size_t i = 0; i < edge.size(); ++i) {
        // The angles grow counter-clockwise, so each triangle faces up.
        mesh.addGroundTriangle(patch.center, edge.at(i), edge.at((i + 1) % edge.size()),
                               patch.height, patch.color);
    }
}

} // namespace haganav::core
