#pragma once

#include "core/camera_rig.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"

#include <cstdint>
#include <optional>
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

// The whole game state. It runs in one of two modes:
// - Test scene: some box buildings, walls, and one bouncing physics crate.
// - City: a loaded city map. The camera can roam the whole map.
class World {
public:
    // The test scene.
    World();

    // A city. The world copies what it needs and keeps no reference to `map`.
    explicit World(const CityMap& map);

    // Advances the world by exactly one fixed simulation step.
    void update(const InputState& input);

    [[nodiscard]] std::uint64_t tick() const { return tick_; }
    // Test scene buildings. Empty in city mode (the renderer draws the map).
    [[nodiscard]] std::span<const Building> buildings() const { return buildings_; }

    // The rectangle the camera may move in, in meters.
    [[nodiscard]] Vec2 areaMin() const { return areaMin_; }
    [[nodiscard]] Vec2 areaMax() const { return areaMax_; }

    // Camera state now and one step ago, so the renderer can interpolate.
    [[nodiscard]] Vec2 cameraFocus() const { return cameraFocus_; }
    [[nodiscard]] Vec2 previousCameraFocus() const { return previousCameraFocus_; }
    [[nodiscard]] float cameraDistance() const { return cameraDistance_; }
    [[nodiscard]] float previousCameraDistance() const { return previousCameraDistance_; }

    // Moves the camera to look at the ground point `focus` from `distance`
    // meters away. The camera looks straight down, so the distance is also
    // its height. The focus stays inside the area and the distance stays
    // inside the zoom limits. The move is instant: the previous state is set
    // too, so the renderer does not glide from the old place.
    // --look-at and --camera-height use it before the first step.
    void placeCamera(Vec2 focus, float distance);

    // The physics crate exists only in the test scene.
    [[nodiscard]] std::optional<Vec2> cratePosition() const;
    [[nodiscard]] Vec2 previousCratePosition() const { return previousCratePosition_; }
    [[nodiscard]] static constexpr Vec2 crateHalfSize() { return {1.0F, 1.0F}; }

    // What is solid in the city: buildings and the city edge. Empty in the
    // test scene, whose boxes live only in the physics world.
    [[nodiscard]] const std::optional<CollisionMap>& solids() const { return solids_; }
    // The city's physics shapes. All zero in the test scene.
    [[nodiscard]] const CityColliders& colliders() const { return colliders_; }

    // Returns a list of broken rules. An empty list means the world is healthy.
    [[nodiscard]] std::vector<std::string> checkInvariants() const;

private:
    std::vector<Building> buildings_;
    PhysicsWorld physics_;
    std::optional<b2BodyId> crate_;
    std::optional<CollisionMap> solids_;
    CityColliders colliders_;
    Vec2 areaMin_{-kTestAreaHalfSize, -kTestAreaHalfSize};
    Vec2 areaMax_{kTestAreaHalfSize, kTestAreaHalfSize};
    std::uint64_t tick_ = 0;
    Vec2 cameraFocus_;
    Vec2 previousCameraFocus_;
    float cameraDistance_ = kCameraDefaultDistance;
    float previousCameraDistance_ = kCameraDefaultDistance;
    Vec2 previousCratePosition_;
};

// What placeStartCamera() had to change. A field is set only when its option
// was given and the world moved it to stay inside the area or zoom limits.
// It then holds the value the camera really uses.
struct StartCameraClamps {
    std::optional<Vec2> focus;   // used instead of --look-at
    std::optional<float> height; // used instead of --camera-height
};

// Applies --look-at and --camera-height to a new world. An option that is
// not given keeps the world's own start. main() prints a note for each
// clamped value, so the user knows the camera is not where they asked.
StartCameraClamps placeStartCamera(World& world, std::optional<Vec2> lookAt,
                                   std::optional<float> height);

// The hand-made test scene for milestone 1.
[[nodiscard]] std::vector<Building> makeTestScene();

// Checks a loaded city map for data the game cannot use: missing credit
// text, non-finite points, points outside the bounds, flat buildings.
// Returns a list of problems. An empty list means the map is fine.
[[nodiscard]] std::vector<std::string> checkMapInvariants(const CityMap& map);

} // namespace haganav::core
