#include "core/world.hpp"

#include "core/camera_rig.hpp"
#include "core/fixed_timestep.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core {

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);
constexpr float kWallThickness = 2.0F;

// Pan speed grows with zoom distance, so panning feels the same at any zoom.
constexpr float kPanSpeedPerMeterOfDistance = 0.8F; // (m/s) per meter of distance

} // namespace

std::vector<Building> makeTestScene() {
    // A small grid of blocks with streets between them. Sizes and heights
    // vary so the 2.5D camera shows depth.
    std::vector<Building> buildings;
    constexpr int kBlocks = 4;
    constexpr float kSpacing = 45.0F;
    constexpr float kOrigin = -kSpacing * (kBlocks - 1) / 2.0F;
    int index = 0;
    for (int row = 0; row < kBlocks; ++row) {
        for (int col = 0; col < kBlocks; ++col) {
            const float x = kOrigin + (static_cast<float>(col) * kSpacing);
            const float y = kOrigin + (static_cast<float>(row) * kSpacing);
            const float width = 18.0F + static_cast<float>((index * 7) % 13);
            const float depth = 16.0F + static_cast<float>((index * 5) % 11);
            const float height = 6.0F + static_cast<float>((index * 11) % 7) * 4.0F;
            buildings.push_back(Building{{x, y}, {width, depth}, height, index % 4});
            ++index;
        }
    }
    return buildings;
}

World::World() : buildings_(makeTestScene()) {
    for (const Building& b : buildings_) {
        physics_.addStaticBox(b.center, {b.size.x / 2.0F, b.size.y / 2.0F});
    }

    // Four walls around the test area keep the crate inside.
    constexpr float kEdge = kTestAreaHalfSize + (kWallThickness / 2.0F);
    constexpr float kLong = kTestAreaHalfSize + kWallThickness;
    constexpr float kHalfThick = kWallThickness / 2.0F;
    physics_.addStaticBox({0.0F, kEdge}, {kLong, kHalfThick});
    physics_.addStaticBox({0.0F, -kEdge}, {kLong, kHalfThick});
    physics_.addStaticBox({kEdge, 0.0F}, {kHalfThick, kLong});
    physics_.addStaticBox({-kEdge, 0.0F}, {kHalfThick, kLong});

    // A crate that bounces around the streets, so physics has work to do.
    // It starts in the street between the first two columns of blocks.
    crate_ = physics_.addDynamicBox({-45.0F, -90.0F}, crateHalfSize(), {9.0F, 13.0F}, 1.0F);
    previousCratePosition_ = cratePosition();
}

void World::update(const InputState& input) {
    previousCameraFocus_ = cameraFocus_;
    previousCameraDistance_ = cameraDistance_;
    previousCratePosition_ = cratePosition();

    cameraDistance_ = applyZoom(cameraDistance_, input.zoom);

    const float panX = std::clamp(input.panX, -1.0F, 1.0F);
    const float panY = std::clamp(input.panY, -1.0F, 1.0F);
    const float speed = cameraDistance_ * kPanSpeedPerMeterOfDistance;
    cameraFocus_.x =
        std::clamp(cameraFocus_.x + (panX * speed * kStep), -kTestAreaHalfSize, kTestAreaHalfSize);
    cameraFocus_.y =
        std::clamp(cameraFocus_.y + (panY * speed * kStep), -kTestAreaHalfSize, kTestAreaHalfSize);

    physics_.step(kStep);
    ++tick_;
}

Vec2 World::cratePosition() const {
    return physics_.position(crate_);
}

std::vector<std::string> World::checkInvariants() const {
    std::vector<std::string> broken;
    if (!isFinite(cameraFocus_) || std::abs(cameraFocus_.x) > kTestAreaHalfSize ||
        std::abs(cameraFocus_.y) > kTestAreaHalfSize) {
        broken.emplace_back("camera focus is outside the test area or not finite");
    }
    if (!std::isfinite(cameraDistance_) || cameraDistance_ < kCameraMinDistance ||
        cameraDistance_ > kCameraMaxDistance) {
        broken.emplace_back("camera distance is out of range");
    }
    const Vec2 crate = cratePosition();
    if (!isFinite(crate) || std::abs(crate.x) > kTestAreaHalfSize ||
        std::abs(crate.y) > kTestAreaHalfSize) {
        broken.emplace_back("crate escaped the test area or is not finite");
    }
    // Every building plus four walls plus the crate.
    const auto expectedBodies = static_cast<int>(buildings_.size()) + 4 + 1;
    if (physics_.bodyCount() != expectedBodies) {
        broken.emplace_back("physics body count does not match the scene");
    }
    return broken;
}

} // namespace haganav::core
