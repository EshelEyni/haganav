#include "game/triangle_drawing.hpp"

#include <raymath.h>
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

StreamingMesh::StreamingMesh(std::size_t maxCorners) : maxCorners_(maxCorners - (maxCorners % 3)) {
    if (maxCorners_ == 0) {
        return;
    }
    // UploadMesh() makes a GPU buffer only for the arrays that are set. So
    // it gets a position and a color array, full of zeros (MemAlloc clears
    // its memory). draw() writes over them.
    const auto corners = static_cast<unsigned int>(maxCorners_);
    mesh_.vertexCount = static_cast<int>(corners);
    mesh_.triangleCount = static_cast<int>(corners / 3);
    mesh_.vertices = static_cast<float*>(MemAlloc(corners * sizeof(core::Vec3)));
    mesh_.colors = static_cast<unsigned char*>(MemAlloc(corners * sizeof(core::Rgba)));
    if (mesh_.vertices != nullptr && mesh_.colors != nullptr) {
        UploadMesh(&mesh_, true); // true: the data changes often
    }
    // The GPU has its own copy now. draw() sends new data straight from the
    // core mesh, so the arrays are not needed. Set the pointers to null, so
    // UnloadMesh() does not free them a second time.
    MemFree(mesh_.vertices); // MemFree(nullptr) is safe, like free(nullptr)
    MemFree(mesh_.colors);
    mesh_.vertices = nullptr;
    mesh_.colors = nullptr;
    material_ = LoadMaterialDefault();
}

StreamingMesh::~StreamingMesh() {
    if (mesh_.vboId != nullptr) {
        UnloadMesh(mesh_); // frees the GPU buffers
    }
    if (material_.maps != nullptr) {
        UnloadMaterial(material_); // keeps raylib's own default shader and texture
    }
}

void StreamingMesh::draw(const core::MeshData& mesh) {
    // Whole triangles only: maxCorners_ is a multiple of 3.
    const std::size_t corners = std::min(mesh.positions.size(), maxCorners_);
    if (corners == 0 || mesh.colors.size() < corners || mesh_.vboId == nullptr ||
        material_.maps == nullptr) {
        return;
    }
    // core::Vec3 is three floats and core::Rgba four bytes, laid out as the
    // GPU buffers expect. So the vectors' memory goes to the GPU as it is.
    static_assert(sizeof(core::Vec3) == 3 * sizeof(float));
    static_assert(sizeof(core::Rgba) == 4);
    UpdateMeshBuffer(mesh_, RL_DEFAULT_SHADER_ATTRIB_LOCATION_POSITION, mesh.positions.data(),
                     static_cast<int>(corners * sizeof(core::Vec3)), 0);
    UpdateMeshBuffer(mesh_, RL_DEFAULT_SHADER_ATTRIB_LOCATION_COLOR, mesh.colors.data(),
                     static_cast<int>(corners * sizeof(core::Rgba)), 0);
    // Draw only the corners just sent. The rest of the buffer holds old data.
    mesh_.vertexCount = static_cast<int>(corners);
    DrawMesh(mesh_, material_, MatrixIdentity());
}

} // namespace haganav::game
