#include "game/triangle_drawing.hpp"

#include <rlgl.h>

#include <algorithm>
#include <cstddef>

namespace haganav::game {

void drawTriangles(const core::MeshData& mesh, float opacity) {
    const float alphaScale = std::clamp(opacity, 0.0F, 1.0F);
    // Make room in the batch first, so the triangles are not split.
    rlCheckRenderBatchLimit(static_cast<int>(mesh.positions.size()));
    rlBegin(RL_TRIANGLES);
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        const core::Rgba color = mesh.colors[i];
        const auto alpha = static_cast<unsigned char>(static_cast<float>(color.a) * alphaScale);
        rlColor4ub(color.r, color.g, color.b, alpha);
        const core::Vec3 p = mesh.positions[i];
        rlVertex3f(p.x, p.y, p.z);
    }
    rlEnd();
}

void drawFaintCopy(const core::MeshData& mesh, float opacity) {
    if (mesh.positions.empty()) {
        return;
    }
    // raylib collects shapes in a batch and draws them later. Send what is
    // queued first, so the state changes below touch only the copy.
    rlDrawRenderBatchActive();

    // 1. Forget the depth of everything drawn so far, so nothing hides the
    // copy. raylib's clear clears the colors too, but OpenGL's clear obeys
    // the color mask. With every color channel masked off, only depth clears.
    rlColorMask(false, false, false, false);
    rlClearScreenBuffers();

    // 2. Draw the copy into the depth buffer only. Where its own faces
    // overlap, the nearest one keeps its depth, as for any solid.
    drawTriangles(mesh);
    rlDrawRenderBatchActive();
    rlColorMask(true, true, true, true);

    // 3. Draw the colors. raylib's depth test passes a pixel that is as near
    // as the stored depth, or nearer. Only the nearest face of the copy
    // matches its own depth from step 2, so a hidden inner face fails the
    // test and never blends through. The depth is already right, so the
    // copy does not write it again.
    rlDisableDepthMask();
    drawTriangles(mesh, opacity);
    rlDrawRenderBatchActive();
    rlEnableDepthMask();
}

} // namespace haganav::game
