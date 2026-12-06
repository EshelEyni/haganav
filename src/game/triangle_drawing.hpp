#pragma once

// Draws meshes that change from frame to frame, such as the posed player
// and the cars. Small ones go through raylib's batch of shapes, so they need
// no GPU buffer of their own. A big one, such as the crowd of pedestrians,
// has its own buffer (StreamingMesh).

#include "core/map/city_mesh.hpp"

#include <raylib.h>

#include <cstddef>

namespace haganav::game {

// Draws `mesh` with its vertex colors. Call it inside BeginMode3D(), or in a
// shadow mask pass. `opacity` (0 to 1) scales the alpha of every vertex color.
void drawTriangles(const core::MeshData& mesh, float opacity = 1.0F);

// Draws a see-through copy of `mesh` over everything drawn so far, at
// `opacity` (0 to 1). Nothing in the scene hides it, but the mesh still hides
// its own inner faces, as a solid does. So a car's floor under its cabin
// never shows through the roof.
//
// Call it inside BeginMode3D(), as the last 3D drawing of the frame: it
// wipes the depth buffer, so later 3D drawing would not be hidden right.
void drawFaintCopy(const core::MeshData& mesh, float opacity);

// Draws a mesh that changes every frame, such as all the pedestrians, from
// a GPU buffer of its own.
//
// drawTriangles() hands raylib each corner with two function calls. raylib
// copies it into its batch, and later sends the batch to the GPU. A crowd
// of 15 people has over 10,000 corners, so that took about 0.15 ms a frame.
// Here, one copy sends all the positions straight from the core mesh to the
// GPU, and one more sends the colors.
//
// It owns GPU memory, so copies and moves are deleted (RAII, as in
// gpu_resources.hpp). Make it after the window opens: it needs the GPU.
class StreamingMesh {
public:
    // Makes a GPU buffer with room for `maxCorners` corners (3 per triangle).
    explicit StreamingMesh(std::size_t maxCorners);
    ~StreamingMesh();

    StreamingMesh(const StreamingMesh&) = delete;
    StreamingMesh& operator=(const StreamingMesh&) = delete;
    StreamingMesh(StreamingMesh&&) = delete;
    StreamingMesh& operator=(StreamingMesh&&) = delete;

    // Sends `mesh` to the GPU and draws it with its vertex colors. Call it
    // inside BeginMode3D(). It draws at once, not with raylib's batch. If
    // `mesh` has more corners than the buffer holds, only the first
    // triangles that fit are drawn.
    void draw(const core::MeshData& mesh);

private:
    Mesh mesh_{};         // its vboId is null when there is no GPU buffer
    Material material_{}; // raylib's default shader and white texture
    std::size_t maxCorners_ = 0;
};

} // namespace haganav::game
