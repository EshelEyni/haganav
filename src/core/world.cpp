#include "core/world.hpp"

#include "core/camera_rig.hpp"
#include "core/fixed_timestep.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace haganav::core {

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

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
    constexpr float kEdge = kTestAreaHalfSize + (kTestWallThickness / 2.0F);
    constexpr float kLong = kTestAreaHalfSize + kTestWallThickness;
    constexpr float kHalfThick = kTestWallThickness / 2.0F;
    physics_.addStaticBox({0.0F, kEdge}, {kLong, kHalfThick});
    physics_.addStaticBox({0.0F, -kEdge}, {kLong, kHalfThick});
    physics_.addStaticBox({kEdge, 0.0F}, {kHalfThick, kLong});
    physics_.addStaticBox({-kEdge, 0.0F}, {kHalfThick, kLong});

    // A crate that bounces around the streets, so physics has work to do.
    // It starts in the street between the first two columns of blocks.
    crate_ = physics_.addDynamicBox({-45.0F, -90.0F}, crateHalfSize(), {9.0F, 13.0F}, 1.0F);
    previousCratePosition_ = cratePosition().value_or(Vec2{});
}

World::World(const CityMap& map)
    : areaMin_(map.city.boundsMin), areaMax_(map.city.boundsMax),
      // Start at the city center (the map origin), or as close as the bounds allow.
      cameraFocus_{std::clamp(0.0F, map.city.boundsMin.x, map.city.boundsMax.x),
                   std::clamp(0.0F, map.city.boundsMin.y, map.city.boundsMax.y)},
      previousCameraFocus_(cameraFocus_) {
    // The camera distance is not set here, so it keeps its default from
    // world.hpp. The city opens at the same close, straight-down view as play.

    // Buildings and the city edge become solid. Nothing moves yet, so the
    // static shapes go in first, as PhysicsWorld::addStaticBody() asks.
    solids_ = makeCollisionMap(map);
    colliders_ = addCityColliders(physics_, *solids_);
}

void World::update(const InputState& input) {
    previousCameraFocus_ = cameraFocus_;
    previousCameraDistance_ = cameraDistance_;
    previousCratePosition_ = cratePosition().value_or(Vec2{});

    cameraDistance_ = applyZoom(cameraDistance_, input.zoom);

    // Each axis is clamped on its own, not with clampMove(). So a diagonal
    // pan is still a little faster than a straight one, exactly as before.
    // Only the camera pans for now. The player will use clampMove() later.
    const float panX = std::clamp(input.move.x, -1.0F, 1.0F);
    const float panY = std::clamp(input.move.y, -1.0F, 1.0F);
    const float speed = cameraDistance_ * kPanSpeedPerMeterOfDistance;
    cameraFocus_.x = std::clamp(cameraFocus_.x + (panX * speed * kStep), areaMin_.x, areaMax_.x);
    cameraFocus_.y = std::clamp(cameraFocus_.y + (panY * speed * kStep), areaMin_.y, areaMax_.y);

    physics_.step(kStep);
    ++tick_;
}

void World::placeCamera(Vec2 focus, float distance) {
    cameraFocus_ = {std::clamp(focus.x, areaMin_.x, areaMax_.x),
                    std::clamp(focus.y, areaMin_.y, areaMax_.y)};
    cameraDistance_ = std::clamp(distance, kCameraMinDistance, kCameraMaxDistance);
    previousCameraFocus_ = cameraFocus_;
    previousCameraDistance_ = cameraDistance_;
}

StartCameraClamps placeStartCamera(World& world, std::optional<Vec2> lookAt,
                                   std::optional<float> height) {
    StartCameraClamps clamps;
    if (!lookAt && !height) {
        return clamps; // the normal start
    }
    // value_or() keeps the world's own start for the option that was not given.
    world.placeCamera(lookAt.value_or(world.cameraFocus()),
                      height.value_or(world.cameraDistance()));
    // Exact == is right here. std::clamp returns its input unchanged when it
    // is in range, so any difference means the value really was clamped.
    const Vec2 focus = world.cameraFocus();
    if (lookAt && (focus.x != lookAt->x || focus.y != lookAt->y)) {
        clamps.focus = focus;
    }
    if (height && world.cameraDistance() != *height) {
        clamps.height = world.cameraDistance();
    }
    return clamps;
}

std::optional<Vec2> World::cratePosition() const {
    if (!crate_) {
        return std::nullopt;
    }
    return physics_.position(*crate_);
}

std::vector<std::string> World::checkInvariants() const {
    std::vector<std::string> broken;
    if (!isFinite(cameraFocus_) || cameraFocus_.x < areaMin_.x || cameraFocus_.x > areaMax_.x ||
        cameraFocus_.y < areaMin_.y || cameraFocus_.y > areaMax_.y) {
        broken.emplace_back("camera focus is outside the area or not finite");
    }
    if (!std::isfinite(cameraDistance_) || cameraDistance_ < kCameraMinDistance ||
        cameraDistance_ > kCameraMaxDistance) {
        broken.emplace_back("camera distance is out of range");
    }
    if (const std::optional<Vec2> crate = cratePosition()) {
        if (!isFinite(*crate) || std::abs(crate->x) > kTestAreaHalfSize ||
            std::abs(crate->y) > kTestAreaHalfSize) {
            broken.emplace_back("crate escaped the test area or is not finite");
        }
    }
    // Test scene: every building plus four walls plus the crate.
    // City: one static body holds every solid shape.
    const int expectedBodies = solids_ ? 1 : static_cast<int>(buildings_.size()) + 4 + 1;
    if (physics_.bodyCount() != expectedBodies) {
        broken.emplace_back("physics body count does not match the scene");
    }
    // The test scene has one shape per body. In the city, ask Box2D itself
    // how many shapes the static body holds: one per footprint triangle,
    // plus the edge boxes. That also catches a shape Box2D did not make.
    const int shapes = solids_ ? physics_.shapesOn(colliders_.body) : physics_.shapeCount();
    const int expectedShapes =
        solids_ ? colliders_.triangleShapes + kCityEdgeBoxes : expectedBodies;
    if (shapes != expectedShapes) {
        broken.emplace_back("physics shape count does not match the scene");
    }
    return broken;
}

} // namespace haganav::core

namespace haganav::core {

namespace {

bool insideBounds(Vec2 p, const CityInfo& city) {
    constexpr float kSlack = 0.5F; // the file rounds points to 0.1 m
    return isFinite(p) && p.x >= city.boundsMin.x - kSlack && p.x <= city.boundsMax.x + kSlack &&
           p.y >= city.boundsMin.y - kSlack && p.y <= city.boundsMax.y + kSlack;
}

} // namespace

std::vector<std::string> checkMapInvariants(const CityMap& map) {
    std::vector<std::string> broken;
    if (map.attribution.empty()) {
        broken.emplace_back("map has no attribution text");
    }
    const auto checkPoints = [&](std::span<const Vec2> points, std::string_view what,
                                 std::size_t index) {
        for (const Vec2 p : points) {
            if (!insideBounds(p, map.city)) {
                broken.push_back(std::string(what) + "[" + std::to_string(index) +
                                 "] has a point outside the bounds");
                return;
            }
        }
    };
    for (std::size_t i = 0; i < map.roads.size(); ++i) {
        checkPoints(map.roads[i].points, "roads", i);
    }
    for (std::size_t i = 0; i < map.buildings.size(); ++i) {
        const MapBuilding& b = map.buildings[i];
        if (!(b.height > 0.0F) || b.footprint.size() < 3) {
            broken.push_back("buildings[" + std::to_string(i) + "] is flat or has < 3 points");
        }
        checkPoints(b.footprint, "buildings", i);
    }
    for (std::size_t i = 0; i < map.landuse.size(); ++i) {
        checkPoints(map.landuse[i].polygon, "landuse", i);
    }
    return broken;
}

} // namespace haganav::core
