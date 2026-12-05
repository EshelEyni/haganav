#pragma once

#include "core/drawn_height.hpp"
#include "core/math.hpp"

namespace haganav::core {

// The camera from docs/art-direction.md: a perspective camera that looks
// straight down. Tall things then lean away from the screen center by
// themselves, because of the perspective. Nothing fakes that lean.
//
// The art direction was drawn for a camera 70 m up. On a 1280 x 800 window
// it sees about 120 x 75 m of ground. That reference view sets the field of
// view below. The game starts closer (see kCameraStartDistance), and the
// mouse wheel zooms out past 70 m.
inline constexpr float kCameraPitchDegrees = 90.0F; // angle above the ground; 90 is straight down
inline constexpr float kCameraReferenceDistance = 70.0F; // meters; straight down, it is the height
inline constexpr float kCameraReferenceViewHeight = 75.0F; // meters of ground, screen top to bottom

// Vertical field of view: 2 * atan((75 / 2) / 70), about 56.36 degrees.
// std::atan is not constexpr in C++20, so the value is written out here.
// A test checks that it matches the formula.
inline constexpr float kCameraFovyDegrees = 56.36F;

// Zoom limits. Play stays near the closest zoom. The far end is only for
// looking around the city.
//
// The closest zoom keeps the camera well above every roof. No drawn
// building is taller than kMaxDrawnHeight (30 m), so the camera may come
// down to that height plus a clearance: 45 m. Looking straight down, the
// distance is the camera height. That zoom sees 75 * 45 / 70, about 48 m
// of ground.
inline constexpr float kCameraRoofClearance = 15.0F; // meters from the highest roof to the camera
inline constexpr float kCameraMinDistance = kMaxDrawnHeight + kCameraRoofClearance;
inline constexpr float kCameraMaxDistance = 1500.0F; // far enough to see a whole city

// Where the camera starts: at the closest zoom, so the player is big on
// screen (#145). The mouse wheel zooms out from here, and --camera-height
// can start it somewhere else.
inline constexpr float kCameraStartDistance = kCameraMinDistance;

// Where the camera sits, what it looks at, and which way is up on the
// screen, in render space (y up).
struct CameraPose {
    Vec3 position;
    Vec3 target;
    Vec3 up; // a unit vector at a right angle to the view direction
};

// Places the camera `distance` meters from the ground point `focus`.
// The camera looks down at `pitchDegrees` below the horizon, with north at
// the top of the screen. At 90 degrees it sits right above the focus.
// Below 90 degrees it moves south and tilts to look north.
[[nodiscard]] CameraPose computeCameraPose(Vec2 focus, float distance, float pitchDegrees);

// How much ground a straight-down camera sees, in meters.
// `height` is the camera height above the ground. `fovyDegrees` is the
// vertical field of view. `aspect` is the window width divided by its height.
// The result's x is the east-west size (screen width) and y is the
// north-south size (screen height).
[[nodiscard]] Vec2 groundViewSize(float height, float fovyDegrees, float aspect);

// The ground a straight-down camera sees: a box of groundViewSize() around
// `center`, the ground point right under the camera.
[[nodiscard]] GroundBox groundInView(Vec2 center, float height, float fovyDegrees, float aspect);

// Applies a zoom input (positive zooms in) and keeps the distance in range.
// Each unit of zoom changes the distance by a fixed fraction, so zoom feels
// the same whether you are close or far.
[[nodiscard]] float applyZoom(float distance, float zoomInput);

// How far the follow camera trails the player, in seconds. After this long
// the camera has closed about 63% of the gap (1 - 1/e). A short lag hides
// small jerks in the player's path, but the player never leaves the screen.
inline constexpr float kCameraFollowLag = 0.15F;

// When the focus is this close to its target, it jumps the rest of the way.
// Without it, float rounding could leave the focus a hair short forever.
inline constexpr float kCameraSnapDistance = 0.001F; // meters (1 mm)

// Moves the camera focus toward `target` for `dt` seconds of game time.
// Each call closes the fraction 1 - exp(-dt / kCameraFollowLag) of the gap,
// so the camera moves fast when far behind and slows as it arrives
// (exponential smoothing). The fraction is always below 1, so the focus
// never overshoots. It uses only `dt`, never the clock, so the simulation
// stays deterministic. A `dt` that is zero, negative, or NaN moves nothing.
[[nodiscard]] Vec2 followFocus(Vec2 focus, Vec2 target, float dt);

} // namespace haganav::core
