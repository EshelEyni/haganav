#include "core/camera_rig.hpp"
#include "core/collision_map.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp"
#include "core/spawn_ring.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <numbers>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// The sample town is 220 m by 170 m. This view holds all of it, and it is
// less than kMaxPedestrianViewHeight tall.
constexpr GroundBox kWholeTown{{-150.0F, -140.0F}, {150.0F, 140.0F}};

// A spot far outside the town. People put here are alone in any small view
// around it.
constexpr Vec2 kFarAway{5000.0F, 5000.0F};

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// Runs `steps` steps with no input. The first step fills the town with
// pedestrians, and later steps walk them.
// (A World cannot be copied or moved: it owns a Box2D world. So each test
// makes its own World, and this helper only runs it.)
void run(World& world, int steps) {
    for (int i = 0; i < steps; ++i) {
        world.update(InputState{});
    }
}

// The indices of the active pedestrians, smallest first.
std::vector<std::size_t> activePeople(const World& world) {
    std::vector<std::size_t> active;
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        if (world.pedestrianActive(i)) {
            active.push_back(i);
        }
    }
    return active;
}

GroundBox viewAround(Vec2 at, float halfSize) {
    return {{at.x - halfSize, at.y - halfSize}, {at.x + halfSize, at.y + halfSize}};
}

bool samePlace(Vec2 a, Vec2 b) {
    return a.x == doctest::Approx(b.x) && a.y == doctest::Approx(b.y);
}

// Where a mesh point is, seen from a person at `feet` who faces `facing`:
// how far ahead of the feet (x) and how far to the left (y).
Vec2 personSpace(Vec3 p, Vec2 feet, float facing) {
    const Vec2 d{p.x - feet.x, -p.z - feet.y}; // render z is minus north
    const float c = std::cos(facing);
    const float s = std::sin(facing);
    return {(d.x * c) + (d.y * s), (-d.x * s) + (d.y * c)};
}

// A collision map with one box-shaped building.
CollisionMap mapWithBox(Vec2 min, Vec2 max) {
    CollisionMap solids({-100.0F, -100.0F}, {100.0F, 100.0F});
    const std::vector<Vec2> ring{min, {max.x, min.y}, max, {min.x, max.y}};
    solids.addPolygon(ring);
    return solids;
}

} // namespace

TEST_CASE("the test scene has no pedestrians to draw") {
    World world;
    world.update(InputState{});
    CHECK(pedestriansInView(world, 1.0F, kWholeTown).empty());
}

TEST_CASE("every active pedestrian in view is drawn, in index order, and blended between steps") {
    // After 2 s, people walk. So most of them moved in the last step.
    World world(sampleMap());
    run(world, 120);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE(active.size() > 3);

    std::size_t moved = 0;
    for (const float alpha : {0.0F, 0.5F, 1.0F}) {
        CAPTURE(alpha);
        const std::vector<PedestrianPose> poses = pedestriansInView(world, alpha, kWholeTown);
        // Only the active ones, and all of them: the view holds the town.
        REQUIRE(poses.size() == active.size());
        for (std::size_t k = 0; k < active.size(); ++k) {
            const std::size_t i = active[k];
            CAPTURE(i);
            const Vec2 before = world.previousPedestrianPosition(i);
            const Vec2 now = world.pedestrianPosition(i);
            CHECK(samePlace(poses[k].position, lerp(before, now, alpha)));
            CHECK(poses[k].facing == doctest::Approx(lerpFacing(world.previousPedestrianFacing(i),
                                                                world.pedestrianFacing(i), alpha)));
            const WalkState walk =
                lerpWalk(world.previousPedestrianWalk(i), world.pedestrianWalk(i), alpha);
            CHECK(poses[k].walk.phase == doctest::Approx(walk.phase));
            CHECK(poses[k].walk.stride == doctest::Approx(walk.stride));
            CHECK(poses[k].look == world.pedestrianLook(i));
            CHECK(poses[k].down == 0.0F); // nobody is knocked down yet (#198)
            if (alpha == 0.5F && (before.x != now.x || before.y != now.y)) {
                ++moved;
            }
        }
    }
    // The blend was really tested: people moved between the two steps.
    CHECK(moved > 0);
}

TEST_CASE("free slots of the pool are never drawn") {
    World world(sampleMap());
    // Before the first step every slot is free. The free bodies wait at the
    // town's south-west corner, which is in the view.
    REQUIRE(world.pedestrianCount() > 0);
    REQUIRE(world.activePedestrianCount() == 0);
    CHECK(pedestriansInView(world, 1.0F, kWholeTown).empty());

    // Fill the town, then look from its north-east corner. The people far
    // from it leave, and only a few new ones come in each step.
    run(world, 1);
    world.setFreeCamera(true);
    world.placeCamera({120.0F, 90.0F}, kCameraStartDistance);
    run(world, 1);
    const std::size_t active = world.activePedestrianCount();
    REQUIRE(active > 0);
    REQUIRE(active < world.pedestrianCount());
    CHECK(pedestriansInView(world, 1.0F, kWholeTown).size() == active);
}

TEST_CASE("only pedestrians whose figure bounds touch the view are drawn") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE(!active.empty());
    const std::size_t person = active.front();
    world.placePedestrian(person, kFarAway);

    // A view whose edge is 2 m from the feet still holds the figure: a
    // lying person reaches 2.3 m. One 3 m away does not.
    const auto viewEastOf = [](float gap) {
        return GroundBox{{kFarAway.x + gap, kFarAway.y - 10.0F},
                         {kFarAway.x + gap + 20.0F, kFarAway.y + 10.0F}};
    };
    const std::vector<PedestrianPose> near = pedestriansInView(world, 1.0F, viewEastOf(2.0F));
    REQUIRE(near.size() == 1);
    CHECK(samePlace(near.front().position, kFarAway));
    CHECK(pedestriansInView(world, 1.0F, viewEastOf(3.0F)).empty());

    // The rest of the town is out of this view.
    CHECK(pedestriansInView(world, 1.0F, viewAround(kFarAway, 10.0F)).size() == 1);
}

TEST_CASE("with too many in view, the ones closest to the middle are kept, in index order") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE(active.size() >= 4);
    // Four people, 3, 1, 4 and 2 m east of the middle, by index.
    const std::vector<float> gaps{3.0F, 1.0F, 4.0F, 2.0F};
    for (std::size_t k = 0; k < gaps.size(); ++k) {
        world.placePedestrian(active[k], {kFarAway.x + gaps[k], kFarAway.y});
    }
    const GroundBox view = viewAround(kFarAway, 20.0F);
    CHECK(pedestriansInView(world, 1.0F, view).size() == 4);

    // Keep 2: the people 1 m and 2 m away, the second and the fourth.
    const std::vector<PedestrianPose> kept = pedestriansInView(world, 1.0F, view, 2);
    REQUIRE(kept.size() == 2);
    CHECK(samePlace(kept[0].position, {kFarAway.x + 1.0F, kFarAway.y}));
    CHECK(samePlace(kept[1].position, {kFarAway.x + 2.0F, kFarAway.y}));
}

TEST_CASE("a view taller than kMaxPedestrianViewHeight gets no pedestrians") {
    World world(sampleMap());
    run(world, 1);
    REQUIRE(world.activePedestrianCount() > 0);
    const Vec2 middle{10.0F, 5.0F};
    const auto viewOfHeight = [middle](float height) {
        return GroundBox{{middle.x - height, middle.y - (height / 2.0F)},
                         {middle.x + height, middle.y + (height / 2.0F)}};
    };
    CHECK(pedestriansInView(world, 1.0F, viewOfHeight(400.0F)).empty());
    CHECK(pedestriansInView(world, 1.0F, viewOfHeight(kMaxPedestrianViewHeight + 1.0F)).empty());
    CHECK(pedestriansInView(world, 1.0F, viewOfHeight(kMaxPedestrianViewHeight)).size() ==
          world.activePedestrianCount());
}

TEST_CASE("at the highest view that draws people, they appear and leave out of sight") {
    // The camera looks straight down, so the view's height on the ground is
    // 2 * tan(fovy / 2) times the camera's height.
    const float halfFovy = kCameraFovyDegrees * kPi / 360.0F;
    const float height = kMaxPedestrianViewHeight / (2.0F * std::tan(halfFovy));
    CHECK(height == doctest::Approx(280.0F).epsilon(0.01));
    const GroundBox view = groundInView({}, height, kCameraFovyDegrees, kSpawnViewAspect);
    CHECK(view.max.y - view.min.y == doctest::Approx(kMaxPedestrianViewHeight));
    // A person appears no closer than the ring's inner edge. Their whole
    // figure must still be out of view there, even in a corner.
    CHECK(viewRadius(height) + kPedestrianFigureReach < pedestrianRing(height).inner);
}

TEST_CASE("a pedestrian's figure fits in its bounds, standing, falling or lying") {
    const Vec2 feet{-7.0F, 12.0F};
    const GroundBox bounds = pedestrianFigureBounds(feet);
    for (const float down : {0.0F, 0.3F, 0.7F, 1.0F}) {
        for (const float facing : {0.0F, 0.7F, kPi / 4.0F, 2.0F, kPi, -2.5F}) {
            CAPTURE(down);
            CAPTURE(facing);
            PedestrianPose pose;
            pose.position = feet;
            pose.facing = facing;
            pose.walk = {.phase = 0.25F, .stride = 1.5F};
            pose.down = down;
            for (const Vec3 p : buildPedestrianFigure(pose).positions) {
                const Vec2 g{p.x, -p.z};
                CHECK(g.x >= bounds.min.x);
                CHECK(g.x <= bounds.max.x);
                CHECK(g.y >= bounds.min.y);
                CHECK(g.y <= bounds.max.y);
            }
        }
    }
}

TEST_CASE("the fall strip runs from the feet back under the lying figure") {
    const Vec2 feet{3.0F, -4.0F};
    const float facing = 0.6F;
    PedestrianPose pose;
    pose.position = feet;
    pose.facing = facing;
    pose.down = 1.0F;
    // The lying figure reaches from the feet back to kLyingLength behind
    // them. Its arms reach out to the sides past the strip, by the arms' width.
    float farthestBack = 0.0F;
    for (const Vec3 p : buildPedestrianFigure(pose).positions) {
        const Vec2 local = personSpace(p, feet, facing);
        CHECK(local.x <= 0.01F);
        CHECK(local.x >= -kLyingLength - 0.01F);
        CHECK(std::abs(local.y) <= (kPersonShoulderWidth / 2.0F * kPedestrianFigureScale) + 0.01F);
        farthestBack = std::min(farthestBack, local.x);
    }
    CHECK(farthestBack == doctest::Approx(-kLyingLength).epsilon(0.01));

    const TurnedBox lying = fallStrip(feet, facing, 1.0F);
    CHECK(lying.heading == facing);
    CHECK(lying.halfSize.x == doctest::Approx(kLyingLength / 2.0F));
    CHECK(lying.halfSize.y == doctest::Approx(kLyingHalfWidth));
    CHECK(samePlace(lying.center, {feet.x - (std::cos(facing) * kLyingLength / 2.0F),
                                   feet.y - (std::sin(facing) * kLyingLength / 2.0F)}));
    // Standing, the strip has no length. Halfway down, the head is
    // sin(45 degrees) of the figure's height behind the feet.
    CHECK(fallStrip(feet, facing, 0.0F).halfSize.x == 0.0F);
    CHECK(fallStrip(feet, facing, 0.5F).halfSize.x ==
          doctest::Approx(kLyingLength * std::sin(kPi / 4.0F) / 2.0F));
    // The strip is narrower than the physics circle. So a person who stands
    // against a wall at the side still has room to fall along it.
    CHECK(kLyingHalfWidth < kPedestrianRadius);
}

TEST_CASE("a person knocked down in the open falls straight back") {
    const CollisionMap solids = mapWithBox({50.0F, 50.0F}, {60.0F, 60.0F});
    PedestrianPose pose;
    pose.position = {0.0F, 0.0F};
    pose.facing = 0.4F;
    for (const float down : {0.0F, 0.5F, 1.0F}) {
        pose.down = down;
        const PedestrianPose clear = keepFallClear(pose, solids);
        CHECK(clear.facing == pose.facing);
        CHECK(clear.down == down);
    }
}

TEST_CASE("a person knocked down with a wall behind turns as they fall, the smallest turn first") {
    // A wall 1 m west of the feet, long from south to north. The person
    // faces east, so the head would land inside it. Turned 45 degrees, the
    // head still reaches 1.6 m west. Turned 90 degrees, the person lies
    // along the wall.
    const CollisionMap solids = mapWithBox({-5.0F, -20.0F}, {-1.0F, 20.0F});
    PedestrianPose pose;
    pose.position = {0.0F, 0.0F};
    pose.facing = 0.0F;
    REQUIRE(solids.overlapsBox(fallStrip(pose.position, pose.facing, 1.0F)));

    pose.down = 1.0F;
    const PedestrianPose lying = keepFallClear(pose, solids);
    CHECK(lying.facing == doctest::Approx(kPi / 2.0F));
    CHECK(lying.down == 1.0F);
    CHECK_FALSE(solids.overlapsBox(fallStrip(pose.position, lying.facing, 1.0F)));

    // Halfway down, the person has turned halfway. So the figure turns in
    // step with the fall, and turns back as the person gets up.
    pose.down = 0.5F;
    const PedestrianPose falling = keepFallClear(pose, solids);
    CHECK(falling.facing == doctest::Approx(kPi / 4.0F));
    CHECK(falling.down == 0.5F);

    // Standing, nothing changes.
    pose.down = 0.0F;
    CHECK(keepFallClear(pose, solids).facing == 0.0F);
}

TEST_CASE("a person knocked down in a narrow hole only tips as far as fits") {
    // A 2.4 m square hole in a solid block, too small to lie down in any
    // way: even its diagonal is only 1.7 m from the middle to a corner.
    CollisionMap solids({-100.0F, -100.0F}, {100.0F, 100.0F});
    const auto addBox = [&solids](Vec2 min, Vec2 max) {
        const std::vector<Vec2> ring{min, {max.x, min.y}, max, {min.x, max.y}};
        solids.addPolygon(ring);
    };
    addBox({-10.0F, -10.0F}, {-1.2F, 10.0F}); // west
    addBox({1.2F, -10.0F}, {10.0F, 10.0F});   // east
    addBox({-1.2F, -10.0F}, {1.2F, -1.2F});   // south
    addBox({-1.2F, 1.2F}, {1.2F, 10.0F});     // north
    PedestrianPose pose;
    pose.position = {0.0F, 0.0F};
    pose.facing = 0.3F;
    pose.down = 1.0F;

    const PedestrianPose clear = keepFallClear(pose, solids);
    CHECK(clear.facing == pose.facing);
    CHECK(clear.down > 0.2F);
    CHECK(clear.down < 0.5F);
    // It fits, and a little more would not.
    CHECK_FALSE(solids.overlapsBox(fallStrip(pose.position, pose.facing, clear.down)));
    CHECK(solids.overlapsBox(fallStrip(pose.position, pose.facing, clear.down + 0.01F)));

    // Still falling, and not yet that far down: the fall goes on as before.
    pose.down = 0.1F;
    CHECK(keepFallClear(pose, solids).down == 0.1F);
}
