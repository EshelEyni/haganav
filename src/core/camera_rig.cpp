#include "core/camera_rig.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace haganav::core {

CameraPose computeCameraPose(Vec2 focus, float distance, float pitchDegrees) {
    const float pitch = pitchDegrees * std::numbers::pi_v<float> / 180.0F;
    const Vec3 target = groundToRender(focus, 0.0F);
    // Height comes from the sine of the pitch. The horizontal offset (cosine)
    // goes toward +z, which is south in render space.
    const Vec3 position{
        target.x,
        target.y + (distance * std::sin(pitch)),
        target.z + (distance * std::cos(pitch)),
    };
    return {position, target};
}

float applyZoom(float distance, float zoomInput) {
    constexpr float kZoomStep = 0.12F; // 12% closer or farther per wheel notch
    const float scaled = distance * std::pow(1.0F - kZoomStep, zoomInput);
    return std::clamp(scaled, kCameraMinDistance, kCameraMaxDistance);
}

} // namespace haganav::core
