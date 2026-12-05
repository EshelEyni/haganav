#include "core/world.hpp"

#include "core/camera_rig.hpp"
#include "core/fixed_timestep.hpp"
#include "core/player.hpp"
#include "core/spawn.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace haganav::core {

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

// Free camera pan speed. It grows with zoom distance, so panning feels the
// same at any zoom. Milestone 1 used the same value.
constexpr float kPanSpeedPerMeterOfDistance = 0.8F; // (m/s) per meter of distance

// The length of a velocity: the speed, in meters per second.
float speedOf(Vec2 velocity) {
    return std::hypot(velocity.x, velocity.y);
}

// The point inside the box [min, max] that is closest to p.
Vec2 clampToBox(Vec2 p, Vec2 min, Vec2 max) {
    return {std::clamp(p.x, min.x, max.x), std::clamp(p.y, min.y, max.y)};
}

// The test scene's version of CollisionMap::overlaps(): true if a circle
// touches a box, or reaches the walls at the edge of the test area.
// The test scene is small, so a plain loop over every box is fast enough.
bool touchesTestScene(std::span<const Building> buildings, Vec2 center, float radius) {
    if (!isFinite(center)) {
        return true;
    }
    if (!(radius > 0.0F)) {
        radius = 0.0F; // as in CollisionMap::overlaps(), NaN lands here too
    }
    if (std::abs(center.x) + radius >= kTestAreaHalfSize ||
        std::abs(center.y) + radius >= kTestAreaHalfSize) {
        return true;
    }
    return std::ranges::any_of(buildings, [center, radius](const Building& b) {
        const Vec2 half{b.size.x / 2.0F, b.size.y / 2.0F};
        // The point of the box closest to the center. The circle touches the
        // box exactly when that point is within one radius.
        const Vec2 nearest = clampToBox(center, {b.center.x - half.x, b.center.y - half.y},
                                        {b.center.x + half.x, b.center.y + half.y});
        return std::hypot(center.x - nearest.x, center.y - nearest.y) <= radius;
    });
}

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

    addPlayer(kTestPlayerStart);
}

World::World(const CityMap& map, const CityProps& props)
    : areaMin_(map.city.boundsMin), areaMax_(map.city.boundsMax) {
    // The camera distance is not set here, so it keeps its default from
    // world.hpp. The city opens at the same close, straight-down view as play.

    // Buildings, solid props and the city edge become solid. Nothing moves
    // yet, so the static shapes go in first, as addStaticBody() asks.
    solids_ = makeCollisionMap(map, props);
    colliders_ = addCityColliders(physics_, *solids_);

    // The player starts on the sidewalk closest to the city center (the map
    // origin, or as close as the bounds allow). A map with no sidewalk
    // nearby falls back to the free spot closest to the center.
    const Vec2 center = clampToBox({0.0F, 0.0F}, areaMin_, areaMax_);
    std::optional<Vec2> start = findSpawnPoint(map, *solids_, center);
    if (!start) {
        start = findFreeSpot(center, [this](Vec2 p) { return touchesSolid(p, kSpawnClearance); });
    }
    addPlayer(start.value_or(center));
}

void World::placePlayer(Vec2 at) {
    physics_.teleport(player_, at);
    playerPosition_ = physics_.position(player_);
    previousPlayerPosition_ = playerPosition_;
    playerWalk_ = WalkState{}; // standing still: the neutral pose
    previousPlayerWalk_ = playerWalk_;
    playerControlSpeed_ = 0.0F;
    pushMemory_ = PushMemory{}; // a fresh start: nothing has pushed it
    if (!freeCamera_) {
        cameraFocus_ = clampToBox(playerPosition_, areaMin_, areaMax_);
        previousCameraFocus_ = cameraFocus_;
    }
}

bool World::touchesSolid(Vec2 center, float radius) const {
    if (solids_) {
        return solids_->overlaps(center, radius);
    }
    return touchesTestScene(buildings_, center, radius);
}

// The sweep must start below walking speed, or a walker could still sink
// into walls. static_assert checks this when the code compiles, so a change
// to a speed or to the factor that breaks it cannot even build.
static_assert(kWalkSpeed * kStep > kPlayerSafetyFactor * kPlayerRadius,
              "Box2D must sweep the player at walking speed");

void World::addPlayer(Vec2 start) {
    player_ = physics_.addDynamicCircle(start, kPlayerRadius, kPlayerDensity);
    // Always true: the body was just made in this world, and the factor is a
    // fixed, valid number.
    physics_.setSafetyFactor(player_, kPlayerSafetyFactor);
    playerPosition_ = physics_.position(player_);
    previousPlayerPosition_ = playerPosition_;
    cameraFocus_ = clampToBox(playerPosition_, areaMin_, areaMax_);
    previousCameraFocus_ = cameraFocus_;
}

void World::update(const InputState& input) {
    previousCameraFocus_ = cameraFocus_;
    previousCameraDistance_ = cameraDistance_;
    previousCratePosition_ = cratePosition().value_or(Vec2{});
    previousPlayerPosition_ = playerPosition_;
    previousPlayerFacing_ = playerFacing_;
    previousPlayerWalk_ = playerWalk_;

    if (input.toggleFreeCamera) {
        freeCamera_ = !freeCamera_;
    }
    cameraDistance_ = applyZoom(cameraDistance_, input.zoom);

    // In free camera the keys move the camera, so the player gets no move.
    const Vec2 walk = freeCamera_ ? Vec2{} : input.move;

    // Speed up or slow down toward the velocity the input asks for. Start
    // from the body's real velocity, not the one we asked for last step.
    // When a wall stops the player, Box2D removes the speed into the wall,
    // so the player does not keep pressing on it at full speed.
    const Vec2 wanted = targetVelocity(walk, input.run);
    const Vec2 control = approachVelocity(physics_.velocity(player_), wanted, kStep);
    physics_.setVelocity(player_, control);
    playerControlSpeed_ = speedOf(control);
    playerFacing_ = turnToward(playerFacing_, walk, kStep);

    // A body may push the player at any moment in the step. So look for
    // pushers both before and after the step, each with its own speeds.
    const float pushBefore =
        fastestPusher(previousPlayerPosition_, playerControlSpeed_, movingBodies());
    physics_.step(kStep);
    playerPosition_ = physics_.position(player_);
    const float pushAfter =
        fastestPusher(playerPosition_, speedOf(physics_.velocity(player_)), movingBodies());
    pushMemory_ = rememberPush(pushMemory_, std::max(pushBefore, pushAfter), playerControlSpeed_);
    // The walk cycle moves by how far the body really went. Against a wall
    // the body stays put, so the legs stop too.
    const Vec2 moved{playerPosition_.x - previousPlayerPosition_.x,
                     playerPosition_.y - previousPlayerPosition_.y};
    playerWalk_ = advanceWalk(playerWalk_, std::hypot(moved.x, moved.y), kStep);

    if (freeCamera_) {
        // clampMove() keeps a diagonal pan as fast as a straight one.
        const Vec2 pan = clampMove(input.move);
        const float speed = cameraDistance_ * kPanSpeedPerMeterOfDistance;
        cameraFocus_ = {cameraFocus_.x + (pan.x * speed * kStep),
                        cameraFocus_.y + (pan.y * speed * kStep)};
    } else {
        cameraFocus_ = followFocus(cameraFocus_, playerPosition_, kStep);
    }
    // The player stays inside the area, so the follow camera does too. The
    // clamp still guards the free camera and any float rounding.
    cameraFocus_ = clampToBox(cameraFocus_, areaMin_, areaMax_);
    ++tick_;
}

void World::placeCamera(Vec2 focus, float distance) {
    cameraFocus_ = clampToBox(focus, areaMin_, areaMax_);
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
    // The free camera stays on the asked place until a key pans it.
    // --camera-height alone only zooms, so the camera still follows the player.
    if (lookAt) {
        world.setFreeCamera(true);
    }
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

void World::placeCrate(Vec2 at, Vec2 velocity) {
    if (!crate_) {
        return;
    }
    physics_.teleport(*crate_, at);
    physics_.setVelocity(*crate_, velocity);
    previousCratePosition_ = physics_.position(*crate_);
}

std::vector<MovingBody> World::movingBodies() const {
    std::vector<MovingBody> bodies;
    if (crate_) {
        // The circle around the square crate reaches its corners. The crate
        // can spin, and then its corners move a little faster than its
        // center. That does not matter here. The crate weighs 4 kg and the
        // player about 160 kg, so a crate hit gives the player only a small
        // part of the crate's speed, far less than the allowance.
        const Vec2 half = crateHalfSize();
        bodies.push_back(MovingBody{physics_.position(*crate_), std::hypot(half.x, half.y),
                                    speedOf(physics_.velocity(*crate_))});
    }
    return bodies;
}

std::vector<std::string> World::checkInvariants() const {
    std::vector<std::string> broken;
    // A small local function. [this] lets it read the area of this world.
    // NaN fails every comparison, so a broken point is never "inside".
    const auto insideArea = [this](Vec2 p) {
        return p.x >= areaMin_.x && p.x <= areaMax_.x && p.y >= areaMin_.y && p.y <= areaMax_.y;
    };
    if (!insideArea(cameraFocus_)) {
        broken.emplace_back("camera focus is outside the area or not finite");
    }
    if (!std::isfinite(cameraDistance_) || cameraDistance_ < kCameraMinDistance ||
        cameraDistance_ > kCameraMaxDistance) {
        broken.emplace_back("camera distance is out of range");
    }
    if (!insideArea(playerPosition_)) {
        broken.emplace_back("player is outside the area or not finite");
    }
    // NaN fails both compares, so a NaN phase is not "in range" either.
    const bool phaseInRange = playerWalk_.phase >= 0.0F && playerWalk_.phase < 1.0F;
    if (!phaseInRange || !std::isfinite(playerWalk_.stride)) {
        broken.emplace_back("player walk cycle is out of range or not finite");
    }
    if (physics_.shapesOn(player_) != 1) {
        broken.emplace_back("player body is missing from the physics world");
    }
    // A smaller circle than the player's lets it rest a little into a wall,
    // as Box2D allows. Any deeper means it got inside a solid.
    if (touchesSolid(playerPosition_, kPlayerRadius - kSolidOverlapTolerance)) {
        broken.emplace_back("player is inside a solid");
    }
    // The speed comes from the distance moved in the last step, not from the
    // body's velocity. Box2D pushes a body out of a wall by moving it, and
    // that push does not always stay in the velocity.
    // Another body may push the player faster than a run. The push memory
    // allows that extra speed, but only near a pusher and for a short while.
    if (fasterThanRun(previousPlayerPosition_, playerPosition_, pushMemory_.speed)) {
        broken.emplace_back("player moves faster than a run");
    }
    // The controls on their own must never ask for more than a run. This
    // also catches a too-fast control while a wall keeps the player still.
    // The controls start from the body's real velocity, so after a push they
    // start fast too. That is why they get the same push allowance.
    if (fasterThanRun(playerControlSpeed_, pushMemory_.speed)) {
        broken.emplace_back("player controls ask for more than a run");
    }
    if (const std::optional<Vec2> crate = cratePosition()) {
        if (!isFinite(*crate) || std::abs(crate->x) > kTestAreaHalfSize ||
            std::abs(crate->y) > kTestAreaHalfSize) {
            broken.emplace_back("crate escaped the test area or is not finite");
        }
    }
    // Test scene: every building plus four walls plus the crate.
    // City: one static body holds every solid shape.
    // Both: one more body for the player.
    constexpr int kPlayerBodies = 1;
    const int sceneBodies = solids_ ? 1 : static_cast<int>(buildings_.size()) + 4 + 1;
    const int expectedBodies = sceneBodies + kPlayerBodies;
    if (physics_.bodyCount() != expectedBodies) {
        broken.emplace_back("physics body count does not match the scene");
    }
    // The test scene has one shape per body. In the city, ask Box2D itself
    // how many shapes the static body holds: one per polygon triangle, one
    // per circle, plus the edge boxes. That also catches a shape Box2D did
    // not make.
    const int shapes = solids_ ? physics_.shapesOn(colliders_.body) : physics_.shapeCount();
    const int expectedShapes =
        solids_ ? colliders_.triangleShapes + colliders_.circleShapes + kCityEdgeBoxes
                : expectedBodies;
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
