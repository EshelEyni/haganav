#include "core/camera_rig.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace haganav::core {

namespace {

float toRadians(float degrees) {
    return degrees * std::numbers::pi_v<float> / 180.0F;
}

} // namespace

CameraPose computeCameraPose(Vec2 focus, float distance, float pitchDegrees) {
    const float pitch = toRadians(pitchDegrees);
    const float sinPitch = std::sin(pitch);
    const float cosPitch = std::cos(pitch);
    const Vec3 target = groundToRender(focus, 0.0F);
    // Height comes from the sine of the pitch. The horizontal offset (cosine)
    // goes toward +z, which is south in render space.
    const Vec3 position{
        target.x,
        target.y + (distance * sinPitch),
        target.z + (distance * cosPitch),
    };
    // The usual "world up" (0, 1, 0) does not work when the camera looks
    // straight down: it points along the view, so it cannot say which way
    // the screen's top is. Instead, tilt the up vector with the camera.
    // (0, cos, -sin) is always at a right angle to the view direction
    // (0, -sin, -cos). At 90 degrees it becomes (0, 0, -1), which is north.
    const Vec3 up{0.0F, cosPitch, -sinPitch};
    return {position, target, up};
}

Vec2 groundViewSize(float height, float fovyDegrees, float aspect) {
    // Half the field of view spans half the screen height. In that right
    // triangle, tan(half angle) = (half view height) / (camera height).
    const float viewHeight = 2.0F * height * std::tan(toRadians(fovyDegrees) / 2.0F);
    return {viewHeight * aspect, viewHeight};
}

GroundBox groundInView(Vec2 center, float height, float fovyDegrees, float aspect) {
    const Vec2 size = groundViewSize(height, fovyDegrees, aspect);
    return {{center.x - (size.x / 2.0F), center.y - (size.y / 2.0F)},
            {center.x + (size.x / 2.0F), center.y + (size.y / 2.0F)}};
}

float applyZoom(float distance, float zoomInput) {
    constexpr float kZoomStep = 0.12F; // 12% closer or farther per wheel notch
    const float scaled = distance * std::pow(1.0F - kZoomStep, zoomInput);
    return std::clamp(scaled, kCameraMinDistance, kCameraMaxDistance);
}

} // namespace haganav::core
