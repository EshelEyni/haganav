#include "core/art/patch_mesh.hpp"
#include "core/art/person_mesh.hpp"
#include "core/camera_rig.hpp"
#include "core/collision_map.hpp"
#include "core/combat/fallen.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp"
#include "core/player_scale.hpp"
#include "core/police/officers.hpp"
#include "core/spawn_ring.hpp"
#include "core/walk_cycle.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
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
    // A figure of another size covers a strip that is longer and wider by the
    // same factor. The player's figure is bigger than a pedestrian's.
    REQUIRE(kPlayerFigureScale > kPedestrianFigureScale);
    const TurnedBox player = fallStrip(feet, facing, 1.0F, kPlayerFigureScale);
    CHECK(player.halfSize.x == doctest::Approx(kPersonHeight * kPlayerFigureScale / 2.0F));
    CHECK(player.halfSize.y == doctest::Approx(kPersonBodyHalfWidth * kPlayerFigureScale));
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

    // The player's figure is bigger, so it tips less in the same hole.
    const PedestrianPose player = keepFallClear(pose, solids, kPlayerFigureScale);
    CHECK(player.down < clear.down - 0.02F);
    CHECK_FALSE(
        solids.overlapsBox(fallStrip(pose.position, pose.facing, player.down, kPlayerFigureScale)));
    CHECK(solids.overlapsBox(
        fallStrip(pose.position, pose.facing, player.down + 0.01F, kPlayerFigureScale)));

    // Still falling, and not yet that far down: the fall goes on as before.
    pose.down = 0.1F;
    CHECK(keepFallClear(pose, solids).down == 0.1F);
}

namespace {

// Moves the person to `at` and takes all their health. They die in the next
// step.
void killAt(World& world, std::size_t person, Vec2 at) {
    world.placePedestrian(person, at);
    world.setPedestrianHealth(person, {.points = 0.0F});
}

// An open spot in the sample town, far from every sidewalk. The player must
// be near: dead people out of the player's view go away.
constexpr Vec2 kOpenSpot{60.0F, 40.0F};
constexpr Vec2 kNextToOpenSpot{60.0F, 34.0F};

} // namespace

TEST_CASE("a dead person lies on the street, and a stain grows next to the chest") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE(active.size() >= 2);
    const std::uint32_t look = world.pedestrianLook(active[0]);
    world.placePlayer(kNextToOpenSpot);
    killAt(world, active[0], kOpenSpot);
    const GroundBox view = viewAround(kOpenSpot, 10.0F);

    float widthBefore = 0.0F;
    const int flatAt = stepsFallen(1.0F);
    const int grownAt = flatAt + static_cast<int>(kStainGrowSeconds * static_cast<float>(kSimHz));
    // The person dies in the first step, with age 0.
    for (int age = 0; age <= grownAt + 10; ++age) {
        CAPTURE(age);
        run(world, 1);
        REQUIRE(world.fallen().size() == 1);
        REQUIRE(world.fallen()[0].age == age);
        std::vector<PedestrianPose> poses = pedestriansInView(world, 1.0F, view);
        // Walkers may come by. They have no stain.
        std::erase_if(poses, [](const PedestrianPose& pose) { return pose.down == 0.0F; });
        if (age == 0) {
            continue; // still upright
        }
        REQUIRE(poses.size() == 1);
        const PedestrianPose& pose = poses[0];
        CHECK(samePlace(pose.position, world.fallen()[0].position));
        CHECK(pose.look == look);
        CHECK(pose.down == doctest::Approx(downAmount(world.fallen()[0])));
        // No stain before the person lies flat. Then it grows for 1 s.
        CHECK((pose.stain.width > 0.0F) == (age > flatAt));
        CHECK(pose.stain.width >= widthBefore);
        CHECK((pose.stain.width == kStainWidth) == (age >= grownAt));
        widthBefore = pose.stain.width;
        if (age <= flatAt) {
            continue;
        }
        // A part of it is under the body, and a part shows past the arms.
        const Vec2 stain =
            personSpace(groundToRender(pose.stain.center, 0.0F), pose.position, pose.facing);
        CHECK(stain.x == doctest::Approx(-0.65F * kLyingLength).epsilon(0.01));
        const float halfBody = kPersonShoulderWidth / 2.0F * kPedestrianFigureScale;
        CHECK(std::abs(stain.y) - (kStainWidth / 2.0F) < kLyingHalfWidth);
        CHECK(std::abs(stain.y) + (kPatchMinReach * kStainWidth / 2.0F) > halfBody + 0.2F);
    }
}

TEST_CASE("a dead person next to a wall lies clear of it, and so does the stain") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE_FALSE(active.empty());
    // The house reaches from (10, 5) to (20, 15). The person stands with their
    // back to one of its walls, 0.5 m away. Which wall that is depends on the
    // way they face.
    const float facing = world.pedestrianFacing(active[0]);
    const Vec2 ahead{std::cos(facing), std::sin(facing)};
    constexpr float kFromMiddle = 5.0F + 0.5F;
    const Vec2 feet = std::abs(ahead.x) > std::abs(ahead.y)
                          ? Vec2{15.0F + std::copysign(kFromMiddle, ahead.x), 10.0F}
                          : Vec2{15.0F, 10.0F + std::copysign(kFromMiddle, ahead.y)};
    world.placePlayer({feet.x + (6.0F * ahead.x), feet.y + (6.0F * ahead.y)});
    killAt(world, active[0], feet);
    run(world, 2 * kSimHz); // flat, with a grown stain
    REQUIRE(world.fallen().size() == 1);
    const FallenPerson dead = world.fallen()[0];
    REQUIRE(world.solids());
    const CollisionMap& solids = *world.solids();
    // Straight back, they would lie inside the house.
    REQUIRE(solids.overlapsBox(fallStrip(dead.position, dead.facing, 1.0F)));

    std::vector<PedestrianPose> poses =
        pedestriansInView(world, 1.0F, viewAround(dead.position, 10.0F));
    std::erase_if(poses, [](const PedestrianPose& pose) { return pose.stain.width == 0.0F; });
    REQUIRE(poses.size() == 1);
    const PedestrianPose& pose = poses[0];
    CHECK(samePlace(pose.position, dead.position));
    CHECK(pose.down == 1.0F);
    CHECK_FALSE(solids.overlapsBox(fallStrip(pose.position, pose.facing, pose.down)));
    // The stain goes with the turned body, on the side with room.
    const float half = kStainWidth / 2.0F;
    CHECK_FALSE(solids.overlapsBox({.center = pose.stain.center, .halfSize = {half, half}}));
    const Vec2 stain =
        personSpace(groundToRender(pose.stain.center, 0.0F), pose.position, pose.facing);
    CHECK(stain.x == doctest::Approx(-0.65F * kLyingLength).epsilon(0.01));
    CHECK(std::abs(stain.y) == doctest::Approx(kStainAside).epsilon(0.01));
}

TEST_CASE("a dead person out of view is not drawn") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE_FALSE(active.empty());
    world.placePlayer(kNextToOpenSpot);
    killAt(world, active[0], kOpenSpot);
    run(world, 2 * kSimHz);
    REQUIRE(world.fallen().size() == 1);
    const auto deadIn = [&world](GroundBox view) {
        return std::ranges::count_if(
            pedestriansInView(world, 1.0F, view),
            [](const PedestrianPose& pose) { return pose.stain.width > 0.0F; });
    };
    // The view ends just past the edge of the figure's bounds, or just before it.
    const Vec2 at = world.fallen()[0].position;
    const float reach = kPedestrianFigureReach;
    CHECK(deadIn({{at.x + reach - 0.1F, at.y - 5.0F}, {at.x + 20.0F, at.y + 5.0F}}) == 1);
    CHECK(deadIn({{at.x + reach + 0.1F, at.y - 5.0F}, {at.x + 20.0F, at.y + 5.0F}}) == 0);
}

TEST_CASE("the closest people are kept, dead or alive, and each dead one has one stain") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE(active.size() >= 5);
    world.placePlayer(kNextToOpenSpot);
    // Dead people 1, 3 and 5 m east of the spot.
    for (std::size_t k = 0; k < 3; ++k) {
        killAt(world, active[k], {kOpenSpot.x + 1.0F + (2.0F * static_cast<float>(k)), 40.0F});
    }
    run(world, 120);
    REQUIRE(world.fallen().size() == 3);
    // Two walkers, 2 and 4 m east. placePedestrian() moves them at once.
    world.placePedestrian(active[3], {kOpenSpot.x + 2.0F, 40.0F});
    world.placePedestrian(active[4], {kOpenSpot.x + 4.0F, 40.0F});

    const auto stains = [](const std::vector<PedestrianPose>& poses) {
        return std::ranges::count_if(
            poses, [](const PedestrianPose& pose) { return pose.stain.width > 0.0F; });
    };
    const GroundBox view = viewAround(kOpenSpot, 12.0F);
    const std::vector<PedestrianPose> all = pedestriansInView(world, 1.0F, view);
    CHECK(all.size() == 5);
    CHECK(stains(all) == 3);
    CHECK(buildStains(all).triangleCount() == 3 * kPatchTriangles);

    // Room for 3: the dead at 1 and 3 m, and the walker at 2 m. The walkers
    // come first.
    const std::vector<PedestrianPose> kept = pedestriansInView(world, 1.0F, view, 3);
    REQUIRE(kept.size() == 3);
    CHECK(samePlace(kept[0].position, {kOpenSpot.x + 2.0F, 40.0F}));
    CHECK(samePlace(kept[1].position, {kOpenSpot.x + 1.0F, 40.0F}));
    CHECK(samePlace(kept[2].position, {kOpenSpot.x + 3.0F, 40.0F}));
    CHECK(kept[0].stain.width == 0.0F);
    CHECK(stains(kept) == 2);

    // Far out, nobody is drawn, dead or alive.
    CHECK(pedestriansInView(world, 1.0F, viewAround(kOpenSpot, 160.0F)).empty());
    // The pool and the dead together can be more than the cap.
    CHECK(kMaxPedestrians + kMaxFallen > kMaxDrawnPedestrians);
    CHECK(kMaxDrawnPedestrians == 60);
}

TEST_CASE("a stain takes the side with no wall") {
    PedestrianPose pose; // the feet at the origin, lying west along y = 0
    pose.down = 1.0F;
    const CollisionMap open = mapWithBox({50.0F, 50.0F}, {60.0F, 60.0F});
    for (const std::uint32_t look : {0U, 1U}) {
        CAPTURE(look);
        pose.look = look;
        const Stain free = placeStain(pose, 0.3F, &open);
        CHECK(free.width == 0.3F);
        CHECK(std::abs(free.center.y) == doctest::Approx(kStainAside));
        CHECK(samePlace(free.center, placeStain(pose, 0.3F, nullptr).center));
        // A wall on that side: the stain goes to the other one, even while it
        // is still too small to reach the wall.
        const float sign = free.center.y > 0.0F ? 1.0F : -1.0F;
        const float near = sign * 0.6F;
        const float far = sign * 0.9F;
        const CollisionMap walled =
            mapWithBox({-10.0F, std::min(near, far)}, {10.0F, std::max(near, far)});
        const Stain moved = placeStain(pose, 0.01F, &walled);
        CHECK(moved.center.y == doctest::Approx(-free.center.y));
        CHECK(moved.center.x == doctest::Approx(free.center.x));
    }
    // The two looks take different sides.
    pose.look = 0;
    const float first = placeStain(pose, 0.3F, nullptr).center.y;
    pose.look = 1;
    CHECK(placeStain(pose, 0.3F, nullptr).center.y == doctest::Approx(-first));
}

namespace {

// How many of the poses wear the police clothes.
std::size_t policeIn(const std::vector<PedestrianPose>& poses) {
    return static_cast<std::size_t>(
        std::ranges::count(poses, Outfit::Police, &PedestrianPose::outfit));
}

} // namespace

TEST_CASE("every officer in view is drawn first, also when the list is full") {
    World world(sampleMap());
    run(world, 1);
    const std::vector<std::size_t> active = activePeople(world);
    REQUIRE(active.size() >= 3);
    // Three walkers in the middle of the view, and every officer farther out.
    for (std::size_t k = 0; k < 3; ++k) {
        world.placePedestrian(active[k], {kFarAway.x + static_cast<float>(k), kFarAway.y});
    }
    for (std::size_t i = 0; i < kMaxOfficers; ++i) {
        world.placeOfficer(i, {kFarAway.x + static_cast<float>(i), kFarAway.y + 10.0F});
    }
    const GroundBox view = viewAround(kFarAway, 40.0F);
    for (const std::size_t room : {std::size_t{0}, std::size_t{2}, kMaxDrawnPedestrians}) {
        CAPTURE(room);
        const std::vector<PedestrianPose> poses = pedestriansInView(world, 1.0F, view, room);
        CHECK(poses.size() == kMaxOfficers + std::min(room, std::size_t{3}));
        CHECK(policeIn(poses) == kMaxOfficers);
        for (std::size_t i = 0; i < kMaxOfficers; ++i) {
            CAPTURE(i);
            REQUIRE(poses[i].outfit == Outfit::Police);
            CHECK(samePlace(poses[i].position, world.officers()->position(i)));
            CHECK(poses[i].look == officerLook(i));
        }
    }

    // An officer out of view is not drawn, and nobody is drawn from far up.
    CHECK(policeIn(pedestriansInView(world, 1.0F, viewAround(kFarAway, 5.0F))) == 0);
    CHECK(pedestriansInView(world, 1.0F, viewAround(kFarAway, 160.0F)).empty());
    // Those who sit in their cars are not drawn either.
    World empty(sampleMap());
    run(empty, 1);
    CHECK(policeIn(pedestriansInView(empty, 1.0F, kWholeTown)) == 0);
}

TEST_CASE("an officer is blended between two steps") {
    World world(sampleMap());
    world.placePlayer(kNextToOpenSpot);
    world.placeOfficer(3, {kOpenSpot.x, kOpenSpot.y + 10.0F});
    // The police know where the player is, so the officer runs there.
    world.startWanted(1);
    Wanted wanted = world.wanted();
    wanted.phase = ChasePhase::Chase;
    world.setWanted(wanted);
    run(world, 30);
    REQUIRE(world.officers()->active(3));
    const Vec2 before = world.officers()->previousPosition(3);
    const Vec2 now = world.officers()->position(3);
    REQUIRE(!samePlace(before, now));
    const std::vector<PedestrianPose> poses =
        pedestriansInView(world, 0.5F, viewAround(now, 20.0F));
    REQUIRE(policeIn(poses) == 1);
    CHECK(samePlace(poses[0].position, lerp(before, now, 0.5F)));
    CHECK(poses[0].facing == doctest::Approx(lerpFacing(world.officers()->previousFacing(3),
                                                        world.officers()->facing(3), 0.5F)));
    const WalkState walk =
        lerpWalk(world.officers()->previousWalk(3), world.officers()->walk(3), 0.5F);
    CHECK(poses[0].walk.phase == doctest::Approx(walk.phase));
    CHECK(poses[0].walk.stride == doctest::Approx(walk.stride));
    CHECK(poses[0].walk.stride > 0.0F);
}

TEST_CASE("officers hold the gun from level 3") {
    World world(sampleMap());
    run(world, 1);
    world.placeOfficer(0, kFarAway);
    const GroundBox view = viewAround(kFarAway, 10.0F);
    for (int level = 0; level <= kMaxLevel; ++level) {
        CAPTURE(level);
        const Hands expected = level >= 3 ? Hands::Gun : Hands::Empty;
        CHECK(officerHands(level) == expected);
        world.startWanted(level); // level 0 changes nothing
        const std::vector<PedestrianPose> poses = pedestriansInView(world, 1.0F, view);
        REQUIRE(poses.size() == 1);
        CHECK(poses[0].hands == expected);
    }
    // Everyone else has empty hands, at any level.
    for (const PedestrianPose& pose : pedestriansInView(world, 1.0F, kWholeTown)) {
        CHECK(pose.hands == Hands::Empty);
    }
}

TEST_CASE("a dead officer keeps the clothes and the skin, and has a stain") {
    World world(sampleMap());
    run(world, 1);
    constexpr std::size_t kSlot = 5;
    world.placePlayer(kNextToOpenSpot);
    world.placeOfficer(kSlot, kOpenSpot);
    const GroundBox view = viewAround(kOpenSpot, 10.0F);
    std::vector<PedestrianPose> poses = pedestriansInView(world, 1.0F, view);
    REQUIRE(policeIn(poses) == 1);
    const std::uint32_t look = poses[0].look;

    world.setOfficerHealth(kSlot, {.points = 0.0F});
    run(world, 2 * kSimHz);
    REQUIRE(world.fallen().size() == 1);
    poses = pedestriansInView(world, 1.0F, view);
    // The dead come last. Walkers may stand in front of them in the list.
    REQUIRE(policeIn(poses) == 1);
    const PedestrianPose& dead = poses.back();
    CHECK(dead.outfit == Outfit::Police);
    CHECK(dead.look == look);
    CHECK(dead.down == 1.0F);
    CHECK(dead.stain.width == kStainWidth);
    CHECK(dead.hands == Hands::Empty);
}

TEST_CASE("the most people ever drawn fit in the renderer's buffer") {
    // A full list, and every officer on their feet with a gun.
    std::vector<PedestrianPose> poses(kMaxDrawnPedestrians + kMaxOfficers);
    for (std::size_t i = 0; i < kMaxOfficers; ++i) {
        poses[i].outfit = Outfit::Police;
        poses[i].hands = officerHands(kMaxLevel);
    }
    CHECK(buildPedestrianFigures(poses).triangleCount() == kMaxPeopleTriangles);
}
