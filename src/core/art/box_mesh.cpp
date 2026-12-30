#include "core/art/box_mesh.hpp"

#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/sun_shadow.hpp" // sunShade

#include <array>
#include <cstddef>

namespace haganav::core {

void addBox(MeshData& mesh, const BoxPlacement& placement, const UprightBox& box, Rgba color) {
    const Vec2 left = leftOf(placement.along);
    const auto toGround = [&](Vec2 p) {
        return add(placement.position, add(scaled(placement.along, p.x), scaled(left, p.y)));
    };
    // Counter-clockwise seen from above.
    const std::array<Vec2, 4> corners{toGround(box.min), toGround({box.max.x, box.min.y}),
                                      toGround(box.max), toGround({box.min.x, box.max.y})};
    constexpr std::array<Vec2, 4> kNoTexture{};
    addQuad(mesh,
            {groundToRender(corners[0], box.top), groundToRender(corners[1], box.top),
             groundToRender(corners[2], box.top), groundToRender(corners[3], box.top)},
            kNoTexture, color);
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2 a = corners.at(i);
        const Vec2 b = corners.at((i + 1) % corners.size());
        // The outside is to the right of each edge of a counter-clockwise outline.
        const float shade = sunShade(scaled(leftOf(sub(b, a)), -1.0F));
        addQuad(mesh,
                {groundToRender(a, box.bottom), groundToRender(b, box.bottom),
                 groundToRender(b, box.top), groundToRender(a, box.top)},
                kNoTexture, scaled(color, shade));
    }
}

} // namespace haganav::core
