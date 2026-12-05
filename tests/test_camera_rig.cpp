#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/city_map.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <limits>
#include <numbers>

using namespace haganav::core;

namespace {

constexpr float kDegreesPerRadian = 180.0F / std::numbers::pi_v<float>;

float dot(Vec3 a, Vec3 b) {
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

float length(Vec3 v) {
    return std::sqrt(dot(v, v));
}

// The unit vector from the camera toward what it looks at.
Vec3 viewDirection(const CameraPose& pose) {
    const Vec3 d{pose.target.x - pose.position.x, pose.target.y - pose.position.y,
                 pose.target.z - pose.position.z};
    const float len = length(d);
    return {d.x / len, d.y / len, d.z / len};
}

} // namespace

TEST_CASE("ground to render maps north to -z and keeps east as +x") {
    const Vec3 r = groundToRender({10.0F, 20.0F}, 5.0F);
    CHECK(r.x == doctest::Approx(10.0F));
    CHECK(r.y == doctest::Approx(5.0F));
    CHECK(r.z == doctest::Approx(-20.0F));
}

TEST_CASE("a tilted camera sits above and south of its focus at the right distance") {
    const Vec2 focus{30.0F, -40.0F};
    const float distance = 100.0F;
    const CameraPose pose = computeCameraPose(focus, distance, 55.0F);

    CHECK(pose.target.x == doctest::Approx(30.0F));
    CHECK(pose.target.y == doctest::Approx(0.0F));
    CHECK(pose.target.z == doctest::Approx(40.0F));

    // Above the ground, and south (+z in render space) of the target.
    CHECK(pose.position.y > 0.0F);
    CHECK(pose.position.z > pose.target.z);
    CHECK(pose.position.x == doctest::Approx(pose.target.x));

    const float dy = pose.position.y - pose.target.y;
    const float dz = pose.position.z - pose.target.z;
    CHECK(std::sqrt((dy * dy) + (dz * dz)) == doctest::Approx(distance));
    // tan(pitch) = height / horizontal offset
    CHECK(std::atan2(dy, dz) * kDegreesPerRadian == doctest::Approx(55.0F).epsilon(0.001));
}

TEST_CASE("a 90 degree pitch looks straight down with north at the top") {
    const CameraPose pose = computeCameraPose({12.0F, 34.0F}, kCameraReferenceDistance, 90.0F);
    CHECK(pose.position.x == doctest::Approx(pose.target.x));
    CHECK(pose.position.y == doctest::Approx(kCameraReferenceDistance));
    CHECK(pose.position.z == doctest::Approx(pose.target.z).epsilon(1e-4));

    // The up vector must not point along the view. If it did, the camera
    // could not tell which way the top of the screen is.
    const Vec3 forward = viewDirection(pose);
    CHECK(forward.y == doctest::Approx(-1.0F));
    CHECK(std::isfinite(pose.up.x));
    CHECK(std::isfinite(pose.up.y));
    CHECK(std::isfinite(pose.up.z));
    CHECK(length(pose.up) == doctest::Approx(1.0F));
    CHECK(dot(pose.up, forward) == doctest::Approx(0.0F));
    // North is -z in render space, so the top of the screen faces north.
    CHECK(pose.up.x == doctest::Approx(0.0F));
    CHECK(pose.up.y == doctest::Approx(0.0F));
    CHECK(pose.up.z == doctest::Approx(-1.0F));
}

TEST_CASE("the up vector is a unit vector at a right angle to the view at every pitch") {
    // doctest here has no GENERATE, so a plain loop walks the pitches.
    for (int degrees = 10; degrees <= 90; degrees += 5) {
        CAPTURE(degrees);
        const CameraPose pose =
            computeCameraPose({0.0F, 0.0F}, 100.0F, static_cast<float>(degrees));
        CHECK(length(pose.up) == doctest::Approx(1.0F));
        CHECK(dot(pose.up, viewDirection(pose)) == doctest::Approx(0.0F));
        // The top of the screen always leans north (-z), never south.
        CHECK(pose.up.z < 0.0F);
    }
}

TEST_CASE("the field of view matches the art direction formula") {
    // 2 * atan((75 / 2) / 70), in degrees.
    const float expected = 2.0F * std::atan(37.5F / 70.0F) * kDegreesPerRadian;
    CHECK(kCameraFovyDegrees == doctest::Approx(expected).epsilon(0.001));
    CHECK(kCameraPitchDegrees == doctest::Approx(90.0F));
}

TEST_CASE("the 70 m reference camera sees about 120 x 75 m on a 1280 x 800 window") {
    constexpr float kAspect = 1280.0F / 800.0F;
    const Vec2 view = groundViewSize(kCameraReferenceDistance, kCameraFovyDegrees, kAspect);
    CHECK(kCameraReferenceDistance == doctest::Approx(70.0F));
    CHECK(view.y == doctest::Approx(kCameraReferenceViewHeight).epsilon(0.01));
    CHECK(view.y == doctest::Approx(75.0F).epsilon(0.01));
    CHECK(view.x == doctest::Approx(120.0F).epsilon(0.01));
}

TEST_CASE("the closest zoom is 45 m up and sees about 48 m of ground") {
    CHECK(kCameraMinDistance == doctest::Approx(45.0F));
    const Vec2 view = groundViewSize(kCameraMinDistance, kCameraFovyDegrees, 1.0F);
    CHECK(view.y == doctest::Approx(48.2F).epsilon(0.01));
    // The reference view sits inside the zoom range.
    CHECK(kCameraMinDistance < kCameraReferenceDistance);
    CHECK(kCameraReferenceDistance < kCameraMaxDistance);
    // The game starts at the closest zoom, so the player is easy to see.
    CHECK(kCameraStartDistance == kCameraMinDistance);
}

TEST_CASE("at every zoom, no drawn roof comes within 15 m of the camera") {
    // The tallest roof the game can draw. A huge building is squeezed to
    // the cap, so nothing in any map can stand higher than this.
    MapBuilding tower;
    tower.osmId = 1;
    tower.kind = "apartments";
    tower.height = 1000.0F;
    tower.footprint = {{0, 0}, {20, 0}, {20, 20}, {0, 20}};
    const float highestRoof = shapeBuilding(tower).topHeight;
    CHECK(highestRoof <= kMaxDrawnHeight);
    CHECK(kCameraRoofClearance == doctest::Approx(15.0F));

    // The camera sits right above the focus, so its height is the closest
    // it can get to any roof.
    const auto clearance = [highestRoof](float distance) {
        return computeCameraPose({1335.0F, -890.0F}, distance, kCameraPitchDegrees).position.y -
               highestRoof;
    };

    // Start near, far and in between, even closer than the limit, and zoom
    // by any amount in either direction.
    for (int start = 10; start <= 1600; start += 10) {
        for (int halfNotches = -60; halfNotches <= 60; ++halfNotches) {
            const float zoom = static_cast<float>(halfNotches) / 2.0F;
            const float distance = applyZoom(static_cast<float>(start), zoom);
            CAPTURE(start);
            CAPTURE(zoom);
            CHECK(clearance(distance) >= doctest::Approx(kCameraRoofClearance));
        }
    }

    // Roll the wheel in one notch at a time, far past the limit, as a player would.
    float distance = kCameraReferenceDistance;
    for (int notch = 0; notch < 100; ++notch) {
        distance = applyZoom(distance, 1.0F);
        CHECK(clearance(distance) >= doctest::Approx(kCameraRoofClearance));
    }
    CHECK(clearance(distance) == doctest::Approx(kCameraRoofClearance));
}

TEST_CASE("the test scene's boxes also stay 15 m below the closest camera") {
    // The milestone 1 test scene draws its boxes at their own height.
    for (const Building& b : makeTestScene()) {
        CHECK(kCameraMinDistance - b.height >= doctest::Approx(kCameraRoofClearance));
    }
}

TEST_CASE("zoom moves closer, farther, and stays in range") {
    CHECK(applyZoom(100.0F, 0.0F) == doctest::Approx(100.0F));
    CHECK(applyZoom(100.0F, 1.0F) < 100.0F);
    CHECK(applyZoom(100.0F, -1.0F) > 100.0F);
    CHECK(applyZoom(100.0F, 1000.0F) == doctest::Approx(kCameraMinDistance));
    CHECK(applyZoom(100.0F, -1000.0F) == doctest::Approx(kCameraMaxDistance));
}

TEST_CASE("the ground in view is a box of the view size around the camera") {
    const GroundBox view = groundInView({100.0F, 50.0F}, kCameraReferenceDistance,
                                        kCameraFovyDegrees, 1280.0F / 800.0F);
    const Vec2 size =
        groundViewSize(kCameraReferenceDistance, kCameraFovyDegrees, 1280.0F / 800.0F);
    CHECK(view.min.x == doctest::Approx(100.0F - (size.x / 2.0F)));
    CHECK(view.max.x == doctest::Approx(100.0F + (size.x / 2.0F)));
    CHECK(view.min.y == doctest::Approx(50.0F - (size.y / 2.0F)));
    CHECK(view.max.y == doctest::Approx(50.0F + (size.y / 2.0F)));
}

namespace {

constexpr float kTestStep = 1.0F / 60.0F; // one simulation step, in seconds

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

} // namespace

TEST_CASE("followFocus gets closer every step and never overshoots") {
    const Vec2 target{40.0F, -25.0F};
    Vec2 focus{-10.0F, 30.0F};
    float gap = distanceBetween(focus, target);
    for (int i = 0; i < 600; ++i) {
        const Vec2 next = followFocus(focus, target, kTestStep);
        const float nextGap = distanceBetween(next, target);
        if (gap > 0.0F) {
            CHECK(nextGap < gap); // closer every step, until it arrives
        }
        // Never past the target: each axis stays on the near side.
        CHECK(next.x <= target.x);
        CHECK(next.y >= target.y);
        focus = next;
        gap = nextGap;
    }
}

TEST_CASE("followFocus reaches a target that stands still") {
    const Vec2 target{1234.5F, -678.9F};
    Vec2 focus{0.0F, 0.0F};
    // 10 s of steps is plenty: the gap shrinks by e (about 2.7) every 0.15 s.
    for (int i = 0; i < 600; ++i) {
        focus = followFocus(focus, target, kTestStep);
    }
    CHECK(focus.x == target.x); // exact, thanks to the snap
    CHECK(focus.y == target.y);
}

TEST_CASE("followFocus trails by about the lag") {
    // After one lag of time, 1 - 1/e (about 63%) of the gap is closed.
    const Vec2 focus = followFocus({0.0F, 0.0F}, {100.0F, 0.0F}, kCameraFollowLag);
    CHECK(focus.x == doctest::Approx(100.0F * (1.0F - std::exp(-1.0F))));
    CHECK(focus.y == 0.0F);
    // A lag of about 0.15 s: one step closes about a tenth of the gap.
    const Vec2 oneStep = followFocus({0.0F, 0.0F}, {100.0F, 0.0F}, kTestStep);
    CHECK(oneStep.x > 9.0F);
    CHECK(oneStep.x < 12.0F);
}

TEST_CASE("followFocus does not depend on how time is cut into steps") {
    const Vec2 start{0.0F, 0.0F};
    const Vec2 target{50.0F, 20.0F};
    const Vec2 twoSteps = followFocus(followFocus(start, target, kTestStep), target, kTestStep);
    const Vec2 oneStep = followFocus(start, target, 2.0F * kTestStep);
    CHECK(twoSteps.x == doctest::Approx(oneStep.x));
    CHECK(twoSteps.y == doctest::Approx(oneStep.y));
}

TEST_CASE("followFocus does not move with no time or bad time") {
    const Vec2 focus{3.0F, 4.0F};
    const Vec2 target{30.0F, 40.0F};
    for (const float dt : {0.0F, -1.0F, std::nanf("")}) {
        const Vec2 result = followFocus(focus, target, dt);
        CHECK(result.x == focus.x);
        CHECK(result.y == focus.y);
    }
}

// --- The driving camera ------------------------------------------------------

TEST_CASE("speedZoomDistance is the base at rest and 36 m more at top speed") {
    CHECK(speedZoomDistance(kCameraStartDistance, 0.0F) == kCameraStartDistance);
    CHECK(speedZoomDistance(90.0F, 0.0F) == 90.0F);
    // The user's numbers: 1.2 m per m/s, so 45 m becomes about 81 m.
    CHECK(speedZoomDistance(kCameraStartDistance, kCarTopSpeed) ==
          doctest::Approx(kCameraStartDistance + 36.0F));
    CHECK(speedZoomDistance(100.0F, 10.0F) == doctest::Approx(112.0F));
    // The zoom limits still hold.
    CHECK(speedZoomDistance(kCameraMaxDistance - 5.0F, kCarTopSpeed) == kCameraMaxDistance);
    CHECK(speedZoomDistance(1.0F, 0.0F) == kCameraMinDistance);
    // A speed that is negative or NaN adds nothing.
    CHECK(speedZoomDistance(60.0F, -10.0F) == 60.0F);
    CHECK(speedZoomDistance(60.0F, std::nanf("")) == 60.0F);
}

TEST_CASE("leadFocus looks half a second ahead, but never more than 12 m") {
    // 8 m/s east for 0.5 s is 4 m.
    const Vec2 slow = leadFocus({10.0F, 20.0F}, {8.0F, 0.0F});
    CHECK(slow.x == doctest::Approx(14.0F));
    CHECK(slow.y == doctest::Approx(20.0F));
    // A stopped car: the camera aims right at it.
    const Vec2 stopped = leadFocus({10.0F, 20.0F}, {0.0F, 0.0F});
    CHECK(stopped.x == 10.0F);
    CHECK(stopped.y == 20.0F);
    // Top speed south: 15 m ahead is too far, so the lead stops at 12 m.
    const Vec2 fast = leadFocus({10.0F, 20.0F}, {0.0F, -kCarTopSpeed});
    CHECK(fast.x == doctest::Approx(10.0F));
    CHECK(fast.y == doctest::Approx(20.0F - kCameraMaxLead));
    // The cap keeps the direction, also on a diagonal.
    const Vec2 diagonal = leadFocus({0.0F, 0.0F}, {-25.0F, 25.0F});
    CHECK(distanceBetween({0.0F, 0.0F}, diagonal) == doctest::Approx(kCameraMaxLead));
    CHECK(diagonal.x == doctest::Approx(-diagonal.y));
    CHECK(diagonal.x < 0.0F);
}

TEST_CASE("leadFocus gives no lead for a velocity that is not finite") {
    const Vec2 position{3.0F, -4.0F};
    const float inf = std::numeric_limits<float>::infinity();
    for (const Vec2 velocity : {Vec2{std::nanf(""), 1.0F}, Vec2{inf, 0.0F}, Vec2{1.0F, -inf}}) {
        const Vec2 focus = leadFocus(position, velocity);
        CHECK(focus.x == position.x);
        CHECK(focus.y == position.y);
    }
}

TEST_CASE("the zoom trails the car's speed longer than the focus trails the player") {
    static_assert(kCameraZoomLag > kCameraFollowLag);
    // After one lag of time, 1 - 1/e (about 63%) of the gap is closed.
    CHECK(followZoomSpeed(0.0F, kCarTopSpeed, kCameraZoomLag) ==
          doctest::Approx(kCarTopSpeed * (1.0F - std::exp(-1.0F))));
    // Two steps close the same gap as one step twice as long.
    const float twoSteps =
        followZoomSpeed(followZoomSpeed(0.0F, 20.0F, kTestStep), 20.0F, kTestStep);
    CHECK(twoSteps == doctest::Approx(followZoomSpeed(0.0F, 20.0F, 2.0F * kTestStep)));
}

TEST_CASE("followZoomSpeed gets closer every step and never overshoots, up or down") {
    struct Case {
        float start;
        float target;
    };
    // Speeding up from rest, then a hard brake back to rest.
    for (const Case c : {Case{0.0F, kCarTopSpeed}, Case{kCarTopSpeed, 0.0F}}) {
        CAPTURE(c.start);
        const float start = c.start;
        const float target = c.target;
        float zoomSpeed = start;
        for (int i = 0; i < 600; ++i) {
            const float next = followZoomSpeed(zoomSpeed, target, kTestStep);
            if (zoomSpeed != target) {
                CHECK(std::abs(target - next) < std::abs(target - zoomSpeed));
            }
            // Never past the target: it stays between the start and the target.
            CHECK(next >= std::min(start, target));
            CHECK(next <= std::max(start, target));
            zoomSpeed = next;
        }
        CHECK(zoomSpeed == target); // 10 s is plenty, and the snap makes it exact
    }
}

TEST_CASE("followZoomSpeed stays finite for bad input and does not move with no time") {
    const float nan = std::nanf("");
    const float inf = std::numeric_limits<float>::infinity();
    // A broken car speed counts as 0, so the zoom glides down.
    const float fromNan = followZoomSpeed(20.0F, nan, kTestStep);
    CHECK(std::isfinite(fromNan));
    CHECK(fromNan < 20.0F);
    CHECK(fromNan > 0.0F);
    CHECK(std::isfinite(followZoomSpeed(20.0F, inf, kTestStep)));
    // A broken zoom speed starts again from 0.
    CHECK(std::isfinite(followZoomSpeed(nan, 20.0F, kTestStep)));
    CHECK(followZoomSpeed(nan, nan, kTestStep) == 0.0F);
    CHECK(followZoomSpeed(-inf, 0.0F, kTestStep) == 0.0F);
    // No time or bad time: nothing moves.
    for (const float dt : {0.0F, -1.0F, nan}) {
        CHECK(followZoomSpeed(5.0F, 25.0F, dt) == 5.0F);
    }
}
