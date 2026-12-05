#include "core/people/pedestrian_figures.hpp"

#include "core/art/mulberry32.hpp"

#include <algorithm>
#include <cstddef>
#include <numbers>

namespace haganav::core {

namespace {

// Lying flat is a quarter turn backward.
constexpr float kQuarterTurn = std::numbers::pi_v<float> / 2.0F;

// Adds the triangles of `from` to the end of `to`.
void append(MeshData& to, const MeshData& from) {
    to.positions.insert(to.positions.end(), from.positions.begin(), from.positions.end());
    to.uvs.insert(to.uvs.end(), from.uvs.begin(), from.uvs.end());
    to.colors.insert(to.colors.end(), from.colors.begin(), from.colors.end());
}

} // namespace

PersonColors pedestrianColors(std::uint32_t look) {
    // Stir the look first. A spawner might number its people 0, 1, 2 and so
    // on. Then only the low bits of `look` change, and the high bits stay 0.
    // One step of the mulberry32 formula mixes all 32 bits, so even
    // neighbor numbers give very different results.
    const std::uint32_t bits = Mulberry32(look).nextU32();
    // Each part reads its own 8 bits. So the picks do not line up: knowing
    // the shirt tells you nothing about the skin or the hair.
    const auto pick = [bits](unsigned shift, std::size_t count) {
        return static_cast<std::size_t>((bits >> shift) & 0xFFU) % count;
    };

    const Rgba shirt = kPedestrianShirtColors.at(pick(0U, kPedestrianShirtColors.size()));
    std::size_t trousers = pick(8U, kPedestrianTrouserColors.size());
    if (kPedestrianTrouserColors.at(trousers) == shirt) {
        // One color from head to knee looks like a uniform. Take the next
        // trouser color instead. The list has no repeats, so it differs.
        trousers = (trousers + 1) % kPedestrianTrouserColors.size();
    }
    return {
        .shirt = shirt,
        .trousers = kPedestrianTrouserColors.at(trousers),
        .shoes = kPedestrianShoeColor,
        .skin = kPedestrianSkinColors.at(pick(16U, kPedestrianSkinColors.size())),
        .hair = kPedestrianHairColors.at(pick(24U, kPedestrianHairColors.size())),
    };
}

MeshData buildPedestrianFigure(const PedestrianPose& pose) {
    const PersonColors colors = pedestrianColors(pose.look);
    // Bad input (NaN or below 0) counts as standing. The test `down > 0` is
    // false for NaN, because every comparison with NaN is false.
    const float down = pose.down > 0.0F ? std::min(pose.down, 1.0F) : 0.0F;
    const MeshData person = down > 0.0F
                                // A falling or lying person does not walk. Its limbs rest in
                                // the neutral pose (phase 0, stride 0).
                                ? buildTippedPersonMesh(0.0F, 0.0F, colors, down * kQuarterTurn)
                                : buildPersonMesh(pose.walk.phase, pose.walk.stride, colors);
    return placeMesh(person, pose.position, pose.facing, kPedestrianFigureScale);
}

MeshData buildPedestrianFigures(std::span<const PedestrianPose> poses) {
    MeshData all;
    for (const PedestrianPose& pose : poses) {
        append(all, buildPedestrianFigure(pose));
    }
    return all;
}

} // namespace haganav::core
