#include "core/people/pedestrian_figures.hpp"

#include "core/art/mulberry32.hpp"

#include <algorithm>
#include <cstddef>
#include <numbers>

namespace haganav::core {

namespace {

// Lying flat is a quarter turn backward.
constexpr float kQuarterTurn = std::numbers::pi_v<float> / 2.0F;

// The person mesh inputs for one pedestrian: its shape, and where it
// stands. buildPedestrianFigure() and buildPedestrianFigures() share them,
// so the two always draw a pedestrian the same way.
struct FigureInputs {
    PersonShape shape;
    PersonPlacement placement;
};

FigureInputs figureInputs(const PedestrianPose& pose) {
    FigureInputs in{.shape = {.colors = pedestrianColors(pose.look)},
                    .placement = {.position = pose.position,
                                  .facing = pose.facing,
                                  .scale = kPedestrianFigureScale}};
    // Bad input (NaN or below 0) counts as standing. The test `down > 0` is
    // false for NaN, because every comparison with NaN is false.
    const float down = pose.down > 0.0F ? std::min(pose.down, 1.0F) : 0.0F;
    if (down > 0.0F) {
        // A falling or lying person does not walk. Its limbs rest in the
        // neutral pose (phase 0, stride 0).
        in.shape.tipBack = down * kQuarterTurn;
    } else {
        in.shape.walkPhase = pose.walk.phase;
        in.shape.stride = pose.walk.stride;
    }
    return in;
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
    const FigureInputs in = figureInputs(pose);
    const PersonShape& shape = in.shape;
    const PersonPlacement& at = in.placement;
    return placeMesh(
        buildTippedPersonMesh(shape.walkPhase, shape.stride, shape.colors, shape.tipBack),
        at.position, at.facing, at.scale);
}

MeshData buildPedestrianFigures(std::span<const PedestrianPose> poses) {
    MeshData all;
    buildPedestrianFigures(poses, all);
    return all;
}

void buildPedestrianFigures(std::span<const PedestrianPose> poses, MeshData& mesh) {
    // clear() empties a vector but keeps its memory.
    mesh.positions.clear();
    mesh.uvs.clear();
    mesh.colors.clear();
    for (std::size_t i = 0; i < poses.size(); ++i) {
        const FigureInputs in = figureInputs(poses[i]);
        // The figure goes straight into `mesh`, placed in the world. That
        // gives the same triangles as buildPedestrianFigure(), without the
        // two meshes it makes on the way.
        addPlacedPerson(mesh, in.shape, in.placement);
        if (i == 0) {
            // Every figure is built from the same parts. So the first one
            // tells how much room they all need. reserve() asks for it once,
            // instead of letting each vector grow step by step. It does
            // nothing when the vector already holds that much.
            const std::size_t corners = mesh.positions.size() * poses.size();
            mesh.positions.reserve(corners);
            mesh.uvs.reserve(corners);
            mesh.colors.reserve(corners);
        }
    }
}

MeshData buildStains(std::span<const PedestrianPose> poses) {
    MeshData mesh;
    for (const PedestrianPose& pose : poses) {
        addPatch(mesh, {.center = pose.stain.center,
                        .radius = pose.stain.width / 2.0F,
                        .height = kStainHeight,
                        .color = kStainColor,
                        .seed = pose.look});
    }
    return mesh;
}

} // namespace haganav::core
