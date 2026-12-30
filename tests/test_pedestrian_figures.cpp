#include "core/art/patch_mesh.hpp"
#include "core/art/person_mesh.hpp"
#include "core/color.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/street_details.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/player_scale.hpp"
#include "core/walk_cycle.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <set>
#include <span>
#include <tuple>
#include <vector>

using namespace haganav::core;

namespace {

constexpr Rgba kPlayerAccent{0xc8, 0x64, 0x1c, 255};

bool sameMesh(const MeshData& a, const MeshData& b) {
    if (a.positions.size() != b.positions.size() || a.colors != b.colors) {
        return false;
    }
    for (std::size_t i = 0; i < a.positions.size(); ++i) {
        const Vec3 p = a.positions[i];
        const Vec3 q = b.positions[i];
        if (p.x != q.x || p.y != q.y || p.z != q.z) {
            return false;
        }
    }
    return true;
}

float lowestOf(const MeshData& mesh) {
    float lowest = 1e9F;
    for (const Vec3 p : mesh.positions) {
        lowest = std::min(lowest, p.y);
    }
    return lowest;
}

float highestOf(const MeshData& mesh) {
    float highest = -1e9F;
    for (const Vec3 p : mesh.positions) {
        highest = std::max(highest, p.y);
    }
    return highest;
}

// The colors as a sortable key, so a std::set can count the different ones.
std::tuple<int, int, int> key(Rgba c) {
    return {c.r, c.g, c.b};
}

} // namespace

TEST_CASE("a pedestrian is a life-size person, drawn 1.3 times larger") {
    CHECK(kPedestrianRadius == doctest::Approx(0.3F));
    CHECK(kPedestrianFigureScale == doctest::Approx(1.3F));
    // The steps grow with the figure, so the feet do not slide.
    CHECK(kPedestrianWalkCycleMeters == doctest::Approx(1.39F * 1.3F));
    CHECK(kPedestrianRunCycleMeters == doctest::Approx(2.0F * 1.3F));
    // The player (1.95) stays clearly bigger than everyone else.
    CHECK(kPlayerFigureScale > 1.4F * kPedestrianFigureScale);
}

TEST_CASE("the shoulders are 0.78 m across") {
    // The person mesh is kPersonShoulderWidth (0.6 m) across, with the arms.
    CHECK(kPersonShoulderWidth * kPedestrianFigureScale == doctest::Approx(0.78F).epsilon(0.01));
    // Measured on the mesh. The outer side of each sleeve is 5 mm inside the
    // 0.3 m circle, so the drawn figure is a little narrower: about 0.767 m.
    PedestrianPose pose;
    pose.position = {5.0F, -3.0F};
    const MeshData figure = buildPedestrianFigure(pose);
    REQUIRE(figure.triangleCount() > 0);
    // Facing east, the shoulders run north to south, along render z.
    float north = -1e9F;
    float south = 1e9F;
    for (const Vec3 p : figure.positions) {
        north = std::max(north, -p.z);
        south = std::min(south, -p.z);
    }
    const float width = north - south;
    CHECK(width <= 0.78F + 1e-3F);
    CHECK(width > 0.76F);
}

TEST_CASE("standing gives exactly the placed person at the pedestrian scale") {
    for (const float stride : {0.0F, 1.0F, kRunStride}) {
        PedestrianPose pose;
        pose.position = {12.5F, -40.0F};
        pose.facing = 2.1F;
        pose.walk = {.phase = 0.3F, .stride = stride};
        pose.look = 77U;
        const MeshData expected =
            placeMesh(buildPersonMesh(pose.walk.phase, pose.walk.stride, pedestrianColors(77U)),
                      pose.position, pose.facing, kPedestrianFigureScale);
        CHECK(sameMesh(buildPedestrianFigure(pose), expected));
    }
}

TEST_CASE("a knocked-down person lies flat on the ground, head away from the way it faced") {
    PedestrianPose pose;
    pose.position = {3.0F, 4.0F};
    pose.facing = 0.0F; // east
    pose.down = 1.0F;
    pose.walk = {.phase = 0.25F, .stride = kRunStride};
    const MeshData lying = buildPedestrianFigure(pose);
    REQUIRE(lying.triangleCount() > 0);
    CHECK(highestOf(lying) < 0.5F);
    CHECK(lowestOf(lying) >= -0.001F);
    CHECK(lowestOf(lying) <= 0.001F); // it rests on the ground, not above it

    // The person faced east and fell back. So the soles are at the feet's
    // spot, and the body runs west from there, the head furthest west.
    float west = 1e9F;
    float east = -1e9F;
    for (const Vec3 p : lying.positions) {
        west = std::min(west, p.x);
        east = std::max(east, p.x);
    }
    CHECK(east == doctest::Approx(pose.position.x).epsilon(0.001));
    CHECK(
        west ==
        doctest::Approx(pose.position.x - (kPersonHeight * kPedestrianFigureScale)).epsilon(0.001));

    // A falling person keeps the neutral pose, whatever its walk was.
    PedestrianPose still = pose;
    still.walk = {};
    CHECK(sameMesh(buildPedestrianFigure(still), lying));
}

TEST_CASE("a falling person stays on the ground and gets lower") {
    float lastTop = 1e9F;
    for (int i = 0; i <= 10; ++i) {
        PedestrianPose pose;
        pose.facing = 0.7F;
        pose.down = static_cast<float>(i) / 10.0F;
        const MeshData mesh = buildPedestrianFigure(pose);
        CHECK(lowestOf(mesh) >= -0.001F);
        // At the very start of the fall, the heels dip, and the lift that
        // puts them back on the ground raises the head by a few millimeters.
        // After that, the top only gets lower.
        const float top = highestOf(mesh);
        CHECK(top < lastTop + 0.01F);
        lastTop = top;
    }
    CHECK(lastTop < 0.5F);
    // Out-of-range input is held to 0 to 1, and NaN counts as standing.
    PedestrianPose flat;
    flat.down = 1.0F;
    PedestrianPose past = flat;
    past.down = 3.0F;
    CHECK(sameMesh(buildPedestrianFigure(past), buildPedestrianFigure(flat)));
    PedestrianPose standing;
    PedestrianPose bad;
    bad.down = std::nanf("");
    CHECK(sameMesh(buildPedestrianFigure(bad), buildPedestrianFigure(standing)));
    bad.down = -0.5F;
    CHECK(sameMesh(buildPedestrianFigure(bad), buildPedestrianFigure(standing)));
}

TEST_CASE("looks use every listed color, never the player accent, and differ from part to part") {
    std::set<std::tuple<int, int, int>> shirts;
    std::set<std::tuple<int, int, int>> trousers;
    std::set<std::tuple<int, int, int>> skins;
    std::set<std::tuple<int, int, int>> hairs;
    // Which skin tones each shirt color came with.
    std::set<std::tuple<int, int, int, int, int, int>> shirtAndSkin;
    for (std::uint32_t look = 0; look < 1000; ++look) {
        const PersonColors c = pedestrianColors(look);
        for (const Rgba part : {c.shirt, c.trousers, c.shoes, c.skin, c.hair}) {
            CHECK(part != kPlayerAccent);
        }
        CHECK(c.shirt != c.trousers);
        CHECK(c.shoes == kPedestrianShoeColor);
        shirts.insert(key(c.shirt));
        trousers.insert(key(c.trousers));
        skins.insert(key(c.skin));
        hairs.insert(key(c.hair));
        shirtAndSkin.insert(std::tuple_cat(key(c.shirt), key(c.skin)));
        // The same look always gives the same colors.
        const PersonColors again = pedestrianColors(look);
        CHECK(again.shirt == c.shirt);
        CHECK(again.hair == c.hair);
    }
    const auto all = [](const auto& palette) {
        std::set<std::tuple<int, int, int>> out;
        for (const Rgba c : palette) {
            out.insert(key(c));
        }
        return out;
    };
    CHECK(shirts == all(kPedestrianShirtColors));
    CHECK(trousers == all(kPedestrianTrouserColors));
    CHECK(skins == all(kPedestrianSkinColors));
    CHECK(hairs == all(kPedestrianHairColors));
    // The picks do not line up: every shirt shows up with every skin tone.
    CHECK(shirtAndSkin.size() == kPedestrianShirtColors.size() * kPedestrianSkinColors.size());
    // Neighbor looks give different people. The hair reads the highest bits
    // of the stirred look. Without the stir, looks 0 to 99 would all have
    // the same hair. With it, the hair changes from one look to the next
    // about 3 times in 4.
    int hairChanges = 0;
    for (std::uint32_t look = 1; look < 100; ++look) {
        if (pedestrianColors(look).hair != pedestrianColors(look - 1).hair) {
            ++hairChanges;
        }
    }
    CHECK(hairChanges > 50);
}

TEST_CASE("an officer wears the police colors, and nobody else does") {
    CHECK(kPoliceColors.shirt == Rgba{0x7f, 0xa3, 0xc7, 255});
    CHECK(kPoliceColors.trousers == Rgba{0x1d, 0x27, 0x40, 255});
    CHECK(kPoliceColors.hair == kPoliceColors.trousers); // the cap
    CHECK(kPoliceColors.shoes == Rgba{0x17, 0x18, 0x1c, 255});
    std::set<std::tuple<int, int, int>> skins;
    for (std::uint32_t look = 0; look < 100; ++look) {
        const PersonColors officer = officerColors(look);
        CHECK(officer.shirt == kPoliceColors.shirt);
        CHECK(officer.trousers == kPoliceColors.trousers);
        CHECK(officer.shoes == kPoliceColors.shoes);
        CHECK(officer.hair == kPoliceColors.hair);
        // The skin is as for other people.
        const PersonColors other = pedestrianColors(look);
        CHECK(officer.skin == other.skin);
        skins.insert(key(officer.skin));
        for (const Rgba part : {other.shirt, other.trousers, other.shoes, other.hair}) {
            CHECK(part != kPoliceColors.shirt);
            CHECK(part != kPoliceColors.trousers);
            CHECK(part != kPoliceColors.shoes);
        }
    }
    CHECK(skins.size() == kPedestrianSkinColors.size());

    // The outfit of the pose picks the colors, and the size is the same.
    PedestrianPose pose;
    pose.look = 5;
    const MeshData civilian = buildPedestrianFigure(pose);
    pose.outfit = Outfit::Police;
    const MeshData officer = buildPedestrianFigure(pose);
    CHECK(officer.triangleCount() == civilian.triangleCount());
    CHECK(highestOf(officer) == highestOf(civilian));
    CHECK(std::ranges::count(officer.colors, kPoliceColors.shirt) > 0);
    CHECK(std::ranges::count(civilian.colors, kPoliceColors.shirt) == 0);
}

TEST_CASE("a pose can hold the gun, but nobody holds it while they are down") {
    PedestrianPose pose;
    pose.walk = {.phase = 0.2F, .stride = 1.0F};
    pose.outfit = Outfit::Police;
    const std::size_t empty = buildPedestrianFigure(pose).triangleCount();
    pose.hands = Hands::Gun;
    const MeshData armed = buildPedestrianFigure(pose);
    CHECK(armed.triangleCount() == empty + kGunTriangles);
    CHECK(sameMesh(armed, buildPedestrianFigures(std::span(&pose, 1))));
    for (const float down : {0.3F, 1.0F}) {
        pose.down = down;
        CHECK(buildPedestrianFigure(pose).triangleCount() == empty);
    }
}

TEST_CASE("buildPedestrianFigures puts every figure in one mesh") {
    const std::size_t one = buildPedestrianFigure(PedestrianPose{}).triangleCount();
    REQUIRE(one > 0);
    std::vector<PedestrianPose> poses;
    for (int i = 0; i < 7; ++i) {
        PedestrianPose pose;
        pose.position = {static_cast<float>(i) * 3.0F, -2.0F};
        pose.facing = static_cast<float>(i);
        pose.walk = {.phase = 0.1F * static_cast<float>(i), .stride = 1.0F};
        pose.down = (i % 3 == 0) ? 0.0F : 0.4F * static_cast<float>(i % 3);
        pose.look = static_cast<std::uint32_t>(i * 1013);
        poses.push_back(pose);
    }
    const MeshData all = buildPedestrianFigures(poses);
    CHECK(all.triangleCount() == poses.size() * one);
    CHECK(all.positions.size() == all.colors.size());
    CHECK(all.positions.size() == all.uvs.size());
    // The figures come in the order of the poses. Each one is exactly the
    // figure buildPedestrianFigure() makes, though it is built another way.
    MeshData expected;
    for (const PedestrianPose& pose : poses) {
        const MeshData figure = buildPedestrianFigure(pose);
        expected.positions.insert(expected.positions.end(), figure.positions.begin(),
                                  figure.positions.end());
        expected.colors.insert(expected.colors.end(), figure.colors.begin(), figure.colors.end());
    }
    CHECK(sameMesh(all, expected));
    CHECK(buildPedestrianFigures({}).positions.empty());
}

TEST_CASE("buildPedestrianFigures can refill one mesh without new memory") {
    std::vector<PedestrianPose> poses(5);
    for (std::size_t i = 0; i < poses.size(); ++i) {
        poses[i].position = {static_cast<float>(i) * 2.0F, 1.0F};
        poses[i].walk = {.phase = 0.2F * static_cast<float>(i), .stride = 1.0F};
        poses[i].look = static_cast<std::uint32_t>(i);
    }
    MeshData mesh;
    buildPedestrianFigures(poses, mesh);
    CHECK(sameMesh(mesh, buildPedestrianFigures(poses)));

    // The next frame: the people walked on. The same memory holds them.
    const Vec3* const memory = mesh.positions.data();
    for (PedestrianPose& pose : poses) {
        pose.position.x += 0.1F;
        pose.walk.phase += 0.05F;
    }
    buildPedestrianFigures(poses, mesh);
    CHECK(mesh.positions.data() == memory);
    CHECK(sameMesh(mesh, buildPedestrianFigures(poses)));

    // Fewer people: the old figures are gone, and the memory stays.
    buildPedestrianFigures(std::span(poses).first(2), mesh);
    CHECK(mesh.positions.data() == memory);
    CHECK(sameMesh(mesh, buildPedestrianFigures(std::span(poses).first(2))));
    buildPedestrianFigures({}, mesh);
    CHECK(mesh.positions.empty());
    CHECK(mesh.colors.empty());
    CHECK(mesh.uvs.empty());
}

TEST_CASE("only a pose with a stain gets one, flat on the ground") {
    std::vector<PedestrianPose> poses(3);
    poses[0].down = 1.0F; // knocked down, but not dead
    poses[1].down = 1.0F;
    poses[1].look = 7;
    poses[1].stain = {.center = {4.0F, -3.0F}, .width = kStainWidth};
    CHECK(buildStains(std::span(poses).first(1)).positions.empty());

    const MeshData stains = buildStains(poses);
    CHECK(stains.triangleCount() == kPatchTriangles);
    // It lies over every flat layer of the ground, and is seen from above.
    CHECK(kStainHeight > kPaintLayerHeight);
    for (std::size_t i = 0; i < stains.positions.size(); ++i) {
        const Vec3 p = stains.positions[i];
        CHECK(p.y == kStainHeight);
        CHECK(std::hypot(p.x - 4.0F, -p.z + 3.0F) <= (kStainWidth / 2.0F) + 1e-4F);
        CHECK(stains.colors[i] == kStainColor);
    }

    // The shape comes from the person's look, so it stays the same from frame
    // to frame, and two people do not get the same one.
    CHECK(sameMesh(stains, buildStains(poses)));
    poses[1].look = 8;
    CHECK_FALSE(sameMesh(stains, buildStains(poses)));
}
