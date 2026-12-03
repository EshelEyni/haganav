#pragma once

#include "core/camera_rig.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace haganav::core {

// A building in the test scene: a box standing on the ground.
struct Building {
    Vec2 center;      // meters
    Vec2 size;        // full width (east-west) and depth (north-south), meters
    float height = 0; // meters
    int paletteIndex = 0;
};

// Player input for one simulation step. The game fills this from the
// keyboard; headless mode fills it from a script.
struct InputState {
    float panX = 0.0F; // -1 west .. +1 east
    float panY = 0.0F; // -1 south .. +1 north
    float zoom = 0.0F; // wheel notches, positive zooms in
};

// Half the side of the square test area, in meters.
inline constexpr float kTestAreaHalfSize = 120.0F;

// Thickness of the walls just outside the test area, in meters.
// Physics and drawing both use it, so they always match.
inline constexpr float kTestWallThickness = 2.0F;

// The whole game state. In milestone 1 it is only a test scene: some
// buildings, a camera focus, and one bouncing physics crate.
class World {
public:
    World();

    // Advances the world by exactly one fixed simulation step.
    void update(const InputState& input);

    [[nodiscard]] std::uint64_t tick() const { return tick_; }
    [[nodiscard]] std::span<const Building> buildings() const { return buildings_; }

    // Camera state now and one step ago, so the renderer can interpolate.
    [[nodiscard]] Vec2 cameraFocus() const { return cameraFocus_; }
    [[nodiscard]] Vec2 previousCameraFocus() const { return previousCameraFocus_; }
    [[nodiscard]] float cameraDistance() const { return cameraDistance_; }
    [[nodiscard]] float previousCameraDistance() const { return previousCameraDistance_; }

    [[nodiscard]] Vec2 cratePosition() const;
    [[nodiscard]] Vec2 previousCratePosition() const { return previousCratePosition_; }
    [[nodiscard]] static constexpr Vec2 crateHalfSize() { return {1.0F, 1.0F}; }

    // Returns a list of broken rules. An empty list means the world is healthy.
    [[nodiscard]] std::vector<std::string> checkInvariants() const;

private:
    std::vector<Building> buildings_;
    PhysicsWorld physics_;
    b2BodyId crate_{};
    std::uint64_t tick_ = 0;
    Vec2 cameraFocus_;
    Vec2 previousCameraFocus_;
    float cameraDistance_ = kCameraDefaultDistance;
    float previousCameraDistance_ = kCameraDefaultDistance;
    Vec2 previousCratePosition_;
};

// The hand-made test scene for milestone 1.
[[nodiscard]] std::vector<Building> makeTestScene();

} // namespace haganav::core
