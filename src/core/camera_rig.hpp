#pragma once

#include "core/math.hpp"

namespace haganav::core {

// Limits for the top-down 2.5D camera.
inline constexpr float kCameraPitchDegrees = 55.0F; // angle above the ground; 90 is straight down
inline constexpr float kCameraMinDistance = 15.0F;
inline constexpr float kCameraMaxDistance = 1500.0F; // far enough to see a whole city
inline constexpr float kCameraDefaultDistance = 90.0F;
inline constexpr float kCameraCityStartDistance = 350.0F;

// Where the camera sits and what it looks at, in render space (y up).
struct CameraPose {
    Vec3 position;
    Vec3 target;
};

// Places the camera `distance` meters from the ground point `focus`.
// The camera sits to the south of the focus and looks north and down at
// `pitchDegrees` above the horizon. This tilt lets you see building sides.
[[nodiscard]] CameraPose computeCameraPose(Vec2 focus, float distance, float pitchDegrees);

// Applies a zoom input (positive zooms in) and keeps the distance in range.
// Each unit of zoom changes the distance by a fixed fraction, so zoom feels
// the same whether you are close or far.
[[nodiscard]] float applyZoom(float distance, float zoomInput);

} // namespace haganav::core
