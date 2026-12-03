#include "core/camera_rig.hpp"

#include <doctest/doctest.h>

#include <cmath>

using namespace haganav::core;

TEST_CASE("ground to render maps north to -z and keeps east as +x") {
    const Vec3 r = groundToRender({10.0F, 20.0F}, 5.0F);
    CHECK(r.x == doctest::Approx(10.0F));
    CHECK(r.y == doctest::Approx(5.0F));
    CHECK(r.z == doctest::Approx(-20.0F));
}

TEST_CASE("camera sits above and south of its focus at the right distance") {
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
    CHECK(std::atan2(dy, dz) * 180.0F / 3.14159265F == doctest::Approx(55.0F).epsilon(0.001));
}

TEST_CASE("a 90 degree pitch looks straight down") {
    const CameraPose pose = computeCameraPose({0.0F, 0.0F}, 50.0F, 90.0F);
    CHECK(pose.position.y == doctest::Approx(50.0F));
    CHECK(pose.position.z == doctest::Approx(0.0F).epsilon(1e-4));
}

TEST_CASE("zoom moves closer, farther, and stays in range") {
    CHECK(applyZoom(100.0F, 0.0F) == doctest::Approx(100.0F));
    CHECK(applyZoom(100.0F, 1.0F) < 100.0F);
    CHECK(applyZoom(100.0F, -1.0F) > 100.0F);
    CHECK(applyZoom(100.0F, 1000.0F) == doctest::Approx(kCameraMinDistance));
    CHECK(applyZoom(100.0F, -1000.0F) == doctest::Approx(kCameraMaxDistance));
}
