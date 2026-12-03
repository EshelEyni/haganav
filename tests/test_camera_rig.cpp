#include "core/camera_rig.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/city_map.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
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
    const CameraPose pose = computeCameraPose({12.0F, 34.0F}, kCameraDefaultDistance, 90.0F);
    CHECK(pose.position.x == doctest::Approx(pose.target.x));
    CHECK(pose.position.y == doctest::Approx(kCameraDefaultDistance));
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

TEST_CASE("the default camera sees about 120 x 75 m on a 1280 x 800 window") {
    constexpr float kAspect = 1280.0F / 800.0F;
    const Vec2 view = groundViewSize(kCameraDefaultDistance, kCameraFovyDegrees, kAspect);
    CHECK(kCameraDefaultDistance == doctest::Approx(70.0F));
    CHECK(view.y == doctest::Approx(kCameraDefaultViewHeight).epsilon(0.01));
    CHECK(view.y == doctest::Approx(75.0F).epsilon(0.01));
    CHECK(view.x == doctest::Approx(120.0F).epsilon(0.01));
}

TEST_CASE("the closest zoom is 45 m up and sees about 48 m of ground") {
    CHECK(kCameraMinDistance == doctest::Approx(45.0F));
    const Vec2 view = groundViewSize(kCameraMinDistance, kCameraFovyDegrees, 1.0F);
    CHECK(view.y == doctest::Approx(48.2F).epsilon(0.01));
    // The default view sits inside the zoom range.
    CHECK(kCameraMinDistance < kCameraDefaultDistance);
    CHECK(kCameraDefaultDistance < kCameraMaxDistance);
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
    float distance = kCameraDefaultDistance;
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
    const GroundBox view =
        groundInView({100.0F, 50.0F}, kCameraDefaultDistance, kCameraFovyDegrees, 1280.0F / 800.0F);
    const Vec2 size = groundViewSize(kCameraDefaultDistance, kCameraFovyDegrees, 1280.0F / 800.0F);
    CHECK(view.min.x == doctest::Approx(100.0F - (size.x / 2.0F)));
    CHECK(view.max.x == doctest::Approx(100.0F + (size.x / 2.0F)));
    CHECK(view.min.y == doctest::Approx(50.0F - (size.y / 2.0F)));
    CHECK(view.max.y == doctest::Approx(50.0F + (size.y / 2.0F)));
}
