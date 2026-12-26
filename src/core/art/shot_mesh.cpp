#include "core/art/shot_mesh.hpp"

#include "core/input.hpp" // kAimHeight

#include <bit>
#include <cmath>
#include <cstdint>

namespace haganav::core {

namespace {

// How far the dust lies under the line. At the same height, the GPU could not
// tell which one is on top.
constexpr float kDustUnderLine = 0.05F; // meters

// `color`, as much faded as a shot of this age.
Rgba faded(Rgba color, int age) {
    const float left = 1.0F - (static_cast<float>(age) / static_cast<float>(kShotShownSteps));
    color.a = static_cast<std::uint8_t>(static_cast<float>(color.a) * left);
    return color;
}

} // namespace

MeshData buildShotMesh(std::span<const Shot> shots, const WallColors& walls) {
    MeshData mesh;
    for (const Shot& shot : shots) {
        const Vec2 way{shot.to.x - shot.from.x, shot.to.y - shot.from.y};
        const float length = std::hypot(way.x, way.y);
        if (!(length > 0.0F) || !std::isfinite(length) || shot.age >= kShotShownSteps) {
            continue; // no direction, or a broken or an old shot
        }
        const Vec2 along{way.x / length, way.y / length};
        // The dust first, and a little lower. Then the line shows on top of it.
        if (shot.target == ShotTarget::Solid) {
            const float radius = kDustStartRadius + (kDustGrowth * static_cast<float>(shot.age));
            // In front of the wall, so the wall does not hide half of the dust.
            const Vec2 center{shot.to.x - (along.x * radius), shot.to.y - (along.y * radius)};
            addPatch(mesh, {.center = center,
                            .radius = radius,
                            .height = kAimHeight - kDustUnderLine,
                            .color = faded(walls.colorAt(shot.to), shot.age),
                            // The bits of the place, read as a whole number. So each hit
                            // gets its own shape, and keeps it while it is shown.
                            .seed = std::bit_cast<std::uint32_t>(shot.to.x)});
        }
        // The line lies at the height the mouse aims at. The camera looks down
        // in perspective, so a line at any other height would miss the cursor
        // near the edge of the screen.
        if (length > kShotLineStart) {
            const Vec2 start{shot.from.x + (along.x * kShotLineStart),
                             shot.from.y + (along.y * kShotLineStart)};
            // Half the line's width, toward its left.
            const Vec2 side{-along.y * kShotLineWidth / 2.0F, along.x * kShotLineWidth / 2.0F};
            const Vec2 startRight{start.x - side.x, start.y - side.y};
            const Vec2 startLeft{start.x + side.x, start.y + side.y};
            const Vec2 endRight{shot.to.x - side.x, shot.to.y - side.y};
            const Vec2 endLeft{shot.to.x + side.x, shot.to.y + side.y};
            const Rgba color = faded(kShotColor, shot.age);
            // Along the right side, then back along the left: this faces up.
            mesh.addGroundTriangle(startRight, endRight, endLeft, kAimHeight, color);
            mesh.addGroundTriangle(startRight, endLeft, startLeft, kAimHeight, color);
        }
    }
    return mesh;
}

} // namespace haganav::core
