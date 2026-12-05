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

float speedZoomDistance(float baseDistance, float speed) {
    // "speed > 0" is false for NaN, so a broken speed adds nothing.
    const float extra = speed > 0.0F ? speed * kSpeedZoomPerMps : 0.0F;
    return std::clamp(baseDistance + extra, kCameraMinDistance, kCameraMaxDistance);
}

Vec2 leadFocus(Vec2 position, Vec2 velocity) {
    Vec2 lead{velocity.x * kCameraLeadSeconds, velocity.y * kCameraLeadSeconds};
    const float length = std::hypot(lead.x, lead.y);
    if (!std::isfinite(length)) {
        return position; // a NaN or infinite velocity has no clear direction
    }
    if (length > kCameraMaxLead) {
        // Shrink the lead to the cap, but keep its direction.
        const float scale = kCameraMaxLead / length;
        lead = {lead.x * scale, lead.y * scale};
    }
    return {position.x + lead.x, position.y + lead.y};
}

float followZoomSpeed(float zoomSpeed, float carSpeed, float dt) {
    const auto finiteOrZero = [](float value) { return std::isfinite(value) ? value : 0.0F; };
    const float from = finiteOrZero(zoomSpeed);
    const float to = finiteOrZero(carSpeed);
    if (std::abs(to - from) <= kZoomSpeedSnap) {
        return to;
    }
    if (!(dt > 0.0F)) {
        return from; // also true for a NaN dt
    }
    // The same exponential smoothing as followFocus(), with a longer lag.
    const float fraction = 1.0F - std::exp(-dt / kCameraZoomLag);
    const float next = from + ((to - from) * fraction);
    // The fraction is below 1, so in exact math `next` lies between `from`
    // and `to`. The clamp makes sure float rounding cannot push it past.
    return std::clamp(next, std::min(from, to), std::max(from, to));
}

} // namespace haganav::core
