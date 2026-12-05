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

// Where the camera starts: at the closest zoom, so the player is easy to
// see (#145). The mouse wheel zooms out from here, and --camera-height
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

// --- The driving camera (#160) ---
// While the player drives, the camera rises as the car speeds up and looks
// a little ahead of it. So a fast driver sees what is coming in time.

// How many meters the camera rises for each meter per second of car speed.
// At the car's top speed (30 m/s) that is 36 m: from the 45 m start, 81 m.
inline constexpr float kSpeedZoomPerMps = 1.2F;

// The camera looks at the spot the car reaches in this many seconds, if it
// keeps its velocity.
inline constexpr float kCameraLeadSeconds = 0.5F;

// The look-ahead is never longer than this. At top speed, 0.5 s is 15 m, so
// the cap holds it to 12 m. The closest zoom sees about 48 m of ground from
// the top of the screen to the bottom, so the car stays well inside the view.
inline constexpr float kCameraMaxLead = 12.0F; // meters

// How far the zoom trails the car's speed, in seconds. It works like
// kCameraFollowLag, but it is longer, so a hard brake or a crash does not
// snap the view down.
inline constexpr float kCameraZoomLag = 0.8F;

// When the zoom's speed is this close to the car's speed, it jumps the rest
// of the way. Like kCameraSnapDistance, it stops float rounding from leaving
// the zoom a hair short forever.
inline constexpr float kZoomSpeedSnap = 0.001F; // meters per second

// The camera distance for a car moving at `speed` meters per second: the
// `baseDistance` (the zoom the mouse wheel picked) plus kSpeedZoomPerMps
// meters for each meter per second. The result stays inside the zoom
// limits. A speed that is zero, negative or NaN adds nothing.
[[nodiscard]] float speedZoomDistance(float baseDistance, float speed);

// The ground point the camera aims at for a car at `position` that moves
// at `velocity` (meters per second): kCameraLeadSeconds ahead, but at most
// kCameraMaxLead meters from `position`. A velocity that is not finite
// gives no look-ahead.
[[nodiscard]] Vec2 leadFocus(Vec2 position, Vec2 velocity);

// The zoom does not follow the car's speed at once. It follows a "zoom
// speed" that trails the real speed, and speedZoomDistance() turns that
// into a distance. This moves the zoom speed toward `carSpeed` for `dt`
// seconds of game time, the way followFocus() moves the focus, but with
// the lag kCameraZoomLag. It never steps past `carSpeed`.
// A speed that is NaN or infinite counts as 0, so a broken number never
// reaches the zoom. A `dt` that is zero, negative, or NaN moves nothing.
[[nodiscard]] float followZoomSpeed(float zoomSpeed, float carSpeed, float dt);

} // namespace haganav::core
