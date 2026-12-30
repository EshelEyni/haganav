#include "core/art/person_mesh.hpp"
#include "core/map/city_mesh.hpp"
#include "core/player.hpp"
#include "core/walk_cycle.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <cstddef>
#include <numbers>

using namespace haganav::core;

namespace {

// The mesh's volume, counted with a sign. Each triangle and the origin make
// a small pyramid. When every triangle is counter-clockwise seen from
// outside, the pyramids add up to the volume, and it is positive. A piece
// built inside out would count as negative volume.
float signedVolume(const MeshData& mesh) {
    float volume = 0.0F;
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        const Vec3 a = mesh.positions[i];
        const Vec3 b = mesh.positions[i + 1];
        const Vec3 c = mesh.positions[i + 2];
        // a . (b x c) / 6
        volume += ((a.x * ((b.y * c.z) - (b.z * c.y))) + (a.y * ((b.z * c.x) - (b.x * c.z))) +
                   (a.z * ((b.x * c.y) - (b.y * c.x)))) /
                  6.0F;
    }
    return volume;
}

// The lowest and highest height, and the furthest any point is from the
// upright line through the feet.
struct Extent {
    float lowest = 1e9F;
    float highest = -1e9F;
    float widest = 0.0F;   // distance from the upright line, on the ground
    float furthest = 0.0F; // how far forward or back (render x)
    float sideways = 0.0F; // how far to either side (render z)
};

Extent extentOf(const MeshData& mesh) {
    Extent e;
    for (const Vec3 p : mesh.positions) {
        e.lowest = std::fmin(e.lowest, p.y);
        e.highest = std::fmax(e.highest, p.y);
        e.widest = std::fmax(e.widest, std::hypot(p.x, p.z));
        e.furthest = std::fmax(e.furthest, std::abs(p.x));
        e.sideways = std::fmax(e.sideways, std::abs(p.z));
    }
    return e;
}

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

bool closeMesh(const MeshData& a, const MeshData& b) {
    if (a.positions.size() != b.positions.size()) {
        return false;
    }
    constexpr float kTolerance = 1e-4F; // meters
    for (std::size_t i = 0; i < a.positions.size(); ++i) {
        const Vec3 p = a.positions[i];
        const Vec3 q = b.positions[i];
        if (std::abs(p.x - q.x) > kTolerance || std::abs(p.y - q.y) > kTolerance ||
            std::abs(p.z - q.z) > kTolerance) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE("the person is a closed solid with every face turned outward") {
    for (const float phase : {0.0F, 0.1F, 0.25F, 0.6F, 0.75F}) {
        const MeshData mesh = buildPersonMesh(phase, kRunStride, kPlayerColors);
        REQUIRE(mesh.triangleCount() > 50);
        CHECK(mesh.positions.size() == mesh.colors.size());
        CHECK(mesh.positions.size() == mesh.uvs.size());
        // A real person is about 0.07 cubic meters. This blocky one has
        // about 0.1. A piece turned inside out would count as minus its
        // volume, so the total would drop a lot.
        const float volume = signedVolume(mesh);
        CHECK(volume > 0.06F);
        CHECK(volume < 0.15F);
    }
}

TEST_CASE("the neutral pose fits inside the player's circle and height") {
    const Extent e = extentOf(buildPersonMesh(0.0F, 0.0F, kPlayerColors));
    CHECK(e.lowest == doctest::Approx(0.0F)); // the feet stand on the ground
    CHECK(e.highest == doctest::Approx(kPersonHeight));
    CHECK(e.widest <= kPlayerRadius + 1e-4F);
    // About as wide as the shoulders, with the arms.
    CHECK(2.0F * e.sideways == doctest::Approx(kPersonShoulderWidth).epsilon(0.05));
}

TEST_CASE("a walking pose stays inside its size and on the ground") {
    for (int i = 0; i < 40; ++i) {
        const float phase = static_cast<float>(i) / 40.0F;
        const Extent e = extentOf(buildPersonMesh(phase, kRunStride, kPlayerColors));
        CHECK(e.lowest >= -1e-5F); // no foot sinks into the ground
        CHECK(e.lowest <= 1e-5F);  // and one foot always touches it
        CHECK(e.highest <= kPersonHeight + 1e-5F);
        CHECK(e.sideways <= kPersonShoulderWidth / 2.0F + 1e-4F);
        CHECK(e.furthest < 0.8F); // the feet reach out in front and behind
    }
}

TEST_CASE("at phase 0 the person stands in the neutral pose") {
    // At phase 0 the limbs pass each other, so the stride does not matter.
    const MeshData neutral = buildPersonMesh(0.0F, 0.0F, kPlayerColors);
    CHECK(closeMesh(buildPersonMesh(0.0F, 1.0F, kPlayerColors), neutral));
    CHECK(closeMesh(buildPersonMesh(0.0F, kRunStride, kPlayerColors), neutral));
    // A stride of 0 is the neutral pose at any phase.
    CHECK(closeMesh(buildPersonMesh(0.37F, 0.0F, kPlayerColors), neutral));
    // Walking moves the limbs.
    CHECK_FALSE(closeMesh(buildPersonMesh(0.25F, 1.0F, kPlayerColors), neutral));
}

TEST_CASE("the walk cycle repeats every phase of 1") {
    for (const float phase : {0.1F, 0.25F, 0.5F, 0.8F}) {
        const MeshData a = buildPersonMesh(phase, 1.0F, kPlayerColors);
        CHECK(closeMesh(buildPersonMesh(phase + 1.0F, 1.0F, kPlayerColors), a));
    }
}

TEST_CASE("the legs swing opposite each other") {
    // The middle of the points low on one side, below the knee: that is the
    // lower leg and the shoe. `side` is -1 for the left (north, -z) and +1
    // for the right. It returns how far forward that foot is (render x).
    const auto footForward = [](const MeshData& mesh, float side) {
        float sum = 0.0F;
        int count = 0;
        for (const Vec3 p : mesh.positions) {
            if (p.y < 0.3F && p.z * side > 0.02F) {
                sum += p.x;
                ++count;
            }
        }
        REQUIRE(count > 0);
        return sum / static_cast<float>(count);
    };
    // At 0.25 the left foot is forward and the right one is back.
    const MeshData a = buildPersonMesh(0.25F, 1.0F, kPlayerColors);
    CHECK(footForward(a, -1.0F) > 0.1F);
    CHECK(footForward(a, 1.0F) < -0.1F);
    // Half a cycle later they have changed places.
    const MeshData b = buildPersonMesh(0.75F, 1.0F, kPlayerColors);
    CHECK(footForward(b, -1.0F) < -0.1F);
    CHECK(footForward(b, 1.0F) > 0.1F);
}

TEST_CASE("the same inputs give the same mesh") {
    const MeshData a = buildPersonMesh(0.4F, 1.2F, kPlayerColors);
    const MeshData b = buildPersonMesh(0.4F, 1.2F, kPlayerColors);
    CHECK(sameMesh(a, b));
}

TEST_CASE("the shirt is the player accent and seen from above") {
    // Looked at from straight above, the biggest color is the shirt.
    const MeshData mesh = buildPersonMesh(0.0F, 0.0F, kPlayerColors);
    bool shirtOnTop = false;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        // A top face is full bright, so its color is the shirt color itself.
        shirtOnTop =
            shirtOnTop || (mesh.colors[i] == kPlayerColors.shirt && mesh.positions[i].y > 1.4F);
    }
    CHECK(shirtOnTop);
    CHECK(kPlayerColors.shirt == Rgba{0xc8, 0x64, 0x1c, 255});
}

TEST_CASE("placeMesh turns, grows and moves the person") {
    const MeshData person = buildPersonMesh(0.0F, 0.0F, kPlayerColors);
    const Vec2 at{10.0F, -4.0F};
    constexpr float kHalfPi = std::numbers::pi_v<float> / 2.0F;

    // Facing east with scale 1 only moves it.
    const MeshData east = placeMesh(person, at, 0.0F, 1.0F);
    REQUIRE(east.positions.size() == person.positions.size());
    CHECK(east.positions[0].x == doctest::Approx(person.positions[0].x + at.x));
    CHECK(east.positions[0].z == doctest::Approx(person.positions[0].z - at.y));
    CHECK(east.colors == person.colors);

    // Facing north: the person's forward (+x) becomes north (-z).
    const MeshData north = placeMesh(person, {}, kHalfPi, 1.0F);
    for (std::size_t i = 0; i < person.positions.size(); ++i) {
        CHECK(north.positions[i].z == doctest::Approx(-person.positions[i].x).epsilon(1e-4));
        CHECK(north.positions[i].y == doctest::Approx(person.positions[i].y));
    }

    // Scale grows the height too, and keeps the faces turned outward.
    const MeshData big = placeMesh(person, at, 1.0F, 1.3F);
    CHECK(extentOf(placeMesh(person, {}, 0.0F, 1.3F)).highest ==
          doctest::Approx(kPersonHeight * 1.3F));
    CHECK(signedVolume(placeMesh(person, {}, 2.0F, 1.3F)) ==
          doctest::Approx(signedVolume(person) * 1.3F * 1.3F * 1.3F).epsilon(1e-3));
    CHECK(big.positions.size() == person.positions.size());
}

TEST_CASE("a tipped person turns back on its feet and stays a closed solid") {
    constexpr float kHalfPi = std::numbers::pi_v<float> / 2.0F;
    const MeshData standing = buildPersonMesh(0.0F, 0.0F, kPlayerColors);
    // No tip is exactly the standing person.
    CHECK(sameMesh(buildTippedPersonMesh(0.0F, 0.0F, kPlayerColors, 0.0F), standing));
    CHECK(sameMesh(buildTippedPersonMesh(0.3F, 1.0F, kPlayerColors, 0.0F),
                   buildPersonMesh(0.3F, 1.0F, kPlayerColors)));

    for (const float tip : {0.3F, 0.8F, kHalfPi}) {
        const MeshData tipped = buildTippedPersonMesh(0.0F, 0.0F, kPlayerColors, tip);
        CHECK(tipped.triangleCount() == standing.triangleCount());
        // A turn keeps every face turned outward, so the volume stays.
        CHECK(signedVolume(tipped) == doctest::Approx(signedVolume(standing)).epsilon(1e-3));
        // It rests on the ground.
        CHECK(extentOf(tipped).lowest == doctest::Approx(0.0F));
    }

    // Lying on its back: low and long, with the head behind the feet (-x).
    const MeshData lying = buildTippedPersonMesh(0.0F, 0.0F, kPlayerColors, kHalfPi);
    const Extent e = extentOf(lying);
    CHECK(e.highest < 0.35F);
    float lowestX = 0.0F;
    for (const Vec3 p : lying.positions) {
        lowestX = std::fmin(lowestX, p.x);
    }
    CHECK(lowestX == doctest::Approx(-kPersonHeight).epsilon(0.01));
}

TEST_CASE("addPlacedPerson adds exactly what placeMesh(buildTippedPersonMesh()) makes") {
    constexpr float kHalfPi = std::numbers::pi_v<float> / 2.0F;
    MeshData crowd;
    MeshData expected;
    for (int i = 0; i < 12; ++i) {
        const auto f = static_cast<float>(i);
        // Walking, running and standing, upright and tipped, at many
        // facings, places and sizes.
        const PersonShape shape{.walkPhase = 0.09F * f,
                                .stride = (i % 3 == 0) ? 0.0F : 0.6F * static_cast<float>(i % 3),
                                .colors = kPlayerColors,
                                .tipBack = (i % 4 == 0) ? 0.0F : kHalfPi * 0.25F * f / 3.0F,
                                .hands = (i % 5 == 0) ? Hands::Gun : Hands::Empty};
        const PersonPlacement at{.position = {(3.0F * f) - 7.0F, 11.0F - f},
                                 .facing = (0.7F * f) - 2.0F,
                                 .scale = 1.0F + (0.1F * f)};
        addPlacedPerson(crowd, shape, at);

        const MeshData one =
            placeMesh(buildTippedPersonMesh(shape.walkPhase, shape.stride, shape.colors,
                                            shape.tipBack, shape.hands),
                      at.position, at.facing, at.scale);
        expected.positions.insert(expected.positions.end(), one.positions.begin(),
                                  one.positions.end());
        expected.uvs.insert(expected.uvs.end(), one.uvs.begin(), one.uvs.end());
        expected.colors.insert(expected.colors.end(), one.colors.begin(), one.colors.end());
    }
    // Every person went to the end of the mesh, after the ones before it.
    // And each one matches to the last bit.
    CHECK(sameMesh(crowd, expected));
    CHECK(crowd.uvs.size() == expected.uvs.size());
}

TEST_CASE("every person has kPersonTriangles triangles") {
    // A renderer sizes its GPU buffer with kPersonTriangles. So no pose may
    // have more.
    for (const float phase : {0.0F, 0.2F, 0.45F, 0.8F}) {
        for (const float tip : {0.0F, 0.6F, std::numbers::pi_v<float> / 2.0F}) {
            CHECK(buildTippedPersonMesh(phase, kRunStride, kPlayerColors, tip).triangleCount() ==
                  kPersonTriangles);
        }
    }
}

namespace {

// The part of an armed person's mesh that is the gun: the last kGunTriangles.
MeshData gunOf(const MeshData& armed) {
    REQUIRE(armed.triangleCount() == kPersonTriangles + kGunTriangles);
    MeshData gun;
    for (std::size_t i = 3 * kPersonTriangles; i < armed.positions.size(); ++i) {
        gun.positions.push_back(armed.positions[i]);
        gun.colors.push_back(armed.colors[i]);
    }
    return gun;
}

} // namespace

TEST_CASE("the gun is in front of the body, in the middle, at chest height") {
    // The gun is small on screen, so it must stay cheap.
    CHECK(kGunTriangles <= 80);
    // How far the chest reaches forward (see addTrunk() in person_mesh.cpp).
    constexpr float kChestFront = 0.16F;
    for (const float phase : {0.0F, 0.25F, 0.6F}) {
        for (const float stride : {0.0F, 1.0F, kRunStride}) {
            CAPTURE(phase);
            CAPTURE(stride);
            const MeshData gun = gunOf(buildPersonMesh(phase, stride, kPlayerColors, Hands::Gun));
            float back = 1e9F;
            float front = -1e9F;
            for (const Vec3 p : gun.positions) {
                back = std::fmin(back, p.x);
                front = std::fmax(front, p.x);
                CHECK(p.y > 0.85F);           // above the hips
                CHECK(p.y < 1.45F);           // under the top of the shoulders
                CHECK(std::abs(p.z) < 0.06F); // in the middle, where the shot leaves
            }
            CHECK(back > kChestFront);
            CHECK(front == doctest::Approx(kGunReach));
            // Every box is closed, and its faces look out.
            CHECK(signedVolume(gun) > 0.0F);
            // Dark metal. No face is brighter, so nothing on it shines.
            for (const Rgba c : gun.colors) {
                CHECK(c.r <= kGunColor.r);
                CHECK(c.g <= kGunColor.g);
                CHECK(c.b <= kGunColor.b);
            }
        }
    }
}

TEST_CASE("both hands hold the gun, and the legs walk as before") {
    // Each limb is a run of 24 triangles: the legs come first, then the trunk
    // (5 parts of 28), then the arms. An arm's last 12 are the forearm.
    constexpr std::size_t kLimb = 3 * 24;
    constexpr std::size_t kTrunk = 3 * 5 * 28;
    const MeshData empty = buildPersonMesh(0.25F, 1.0F, kPlayerColors);
    const MeshData armed = buildPersonMesh(0.25F, 1.0F, kPlayerColors, Hands::Gun);
    REQUIRE(empty.positions.size() == 3 * kPersonTriangles);
    REQUIRE(armed.positions.size() == 3 * (kPersonTriangles + kGunTriangles));
    for (std::size_t i = 0; i < (2 * kLimb) + kTrunk; ++i) {
        CHECK(armed.positions[i].x == empty.positions[i].x);
        CHECK(armed.positions[i].y == empty.positions[i].y);
        CHECK(armed.positions[i].z == empty.positions[i].z);
        CHECK(armed.colors[i] == empty.colors[i]);
    }
    for (std::size_t arm = 0; arm < 2; ++arm) {
        CAPTURE(arm);
        const std::size_t end = (2 * kLimb) + kTrunk + ((arm + 1) * kLimb);
        float handForward = 0.0F;
        float handAside = 1.0F;
        for (std::size_t i = end - (kLimb / 2); i < end; ++i) {
            handForward = std::fmax(handForward, armed.positions[i].x);
            handAside = std::fmin(handAside, std::abs(armed.positions[i].z));
        }
        CHECK(handForward > 0.42F); // as far out as the grip
        CHECK(handForward < kGunReach);
        CHECK(handAside < 0.05F); // it touches the gun
    }
    // The arms do not swing with the step.
    const MeshData later = buildPersonMesh(0.0F, 0.0F, kPlayerColors, Hands::Gun);
    const std::size_t hand = (2 * kLimb) + kTrunk + kLimb - 1;
    CHECK(later.positions[hand].x == doctest::Approx(armed.positions[hand].x));
}
