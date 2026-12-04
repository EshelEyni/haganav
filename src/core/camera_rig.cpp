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

Vec2 followFocus(Vec2 focus, Vec2 target, float dt) {
    const Vec2 gap{target.x - focus.x, target.y - focus.y};
    // Compare squared lengths. That skips a square root and gives the same answer.
    if ((gap.x * gap.x) + (gap.y * gap.y) <= kCameraSnapDistance * kCameraSnapDistance) {
        return target;
    }
    // "!(dt > 0)" is also true for NaN, which fails every comparison.
    if (!(dt > 0.0F)) {
        return focus;
    }
    // exp() of a negative number is between 0 and 1, so this fraction is too.
    // Two steps of dt close the same gap as one step of 2 * dt, because
    // exp(-a) * exp(-b) = exp(-(a + b)). So the camera does not depend on
    // how time is cut into steps.
    const float fraction = 1.0F - std::exp(-dt / kCameraFollowLag);
    return {focus.x + (gap.x * fraction), focus.y + (gap.y * fraction)};
}

} // namespace haganav::core
