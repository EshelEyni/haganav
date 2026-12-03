#include "core/art/canopy_textures.hpp"

#include "core/art/mulberry32.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <span>

// Random numbers are drawn into named variables, one per line, so they come
// in the same order on every compiler. (surface_textures.cpp explains why.)

namespace haganav::core {

namespace {

constexpr auto kCellF = static_cast<float>(kCanopyCellSize);
constexpr float kRadius = kCanopyFill * kCellF / 2.0F; // the canopy's edge, in pixels
constexpr float kTwoPi = 2.0F * std::numbers::pi_v<float>;

// The way toward the sun in image space (x east, y south): the south-west.
constexpr PixelVec kTowardSun{-0.7071F, 0.7071F};

constexpr Rgba hex(std::uint32_t rgb) {
    return {static_cast<std::uint8_t>((rgb >> 16U) & 0xFFU),
            static_cast<std::uint8_t>((rgb >> 8U) & 0xFFU), static_cast<std::uint8_t>(rgb & 0xFFU),
            255};
}

constexpr Rgba kSolid{255, 255, 255, 255};

// Palette rows from docs/art-direction.md. The first color is the shade.
constexpr std::array kTreeColors{hex(0x2b3520), hex(0x3a4629), hex(0x4a5732), hex(0x5b673d)};
constexpr std::array kBushColors{hex(0x2f3a22), hex(0x414d2c), hex(0x525e36), hex(0x606a40)};
constexpr std::array kPalmFronds{hex(0x3e4a29), hex(0x56603a)};
constexpr Rgba kPalmTrunkTop = hex(0x5a4a32);
constexpr Rgba kPalmRib = hex(0x2b3520); // the tree shade, for the frond's middle line
constexpr std::array kFlowerColors{hex(0x4a2a33), hex(0x6b2f45), hex(0x80405a)};
// Grit: small dark dots over the leaves (rule 3, "grit everywhere").
constexpr Rgba kGrit{0x2b, 0x35, 0x20, 150};

// Paints one picture. `color` gets the leaves. `cover` is a black image
// that gets the canopy's outline in white. The white later becomes alpha.
// The pointers only borrow: makeCanopyAtlas owns the images and the
// generator, and they outlive every Cell.
struct Cell {
    ImageRgba* color = nullptr;
    ImageRgba* cover = nullptr;
    PixelVec center; // the picture's middle, in atlas pixels
    Mulberry32* rng = nullptr;

    // A point `distance` pixels from the middle, in direction `angle`.
    [[nodiscard]] PixelVec at(float angle, float distance) const {
        return {center.x + (std::cos(angle) * distance), center.y + (std::sin(angle) * distance)};
    }

    // A round blob that belongs to the outline.
    void outlineBlob(PixelVec p, float radius) const {
        fillEllipse(*cover, p, {radius, radius}, 0.0F, kSolid);
    }
};

// The outline of a leafy canopy: a round body with lumps all around it.
// No lump reaches past kRadius.
void lumpyOutline(const Cell& cell, int lumps, float body, float lumpSize) {
    cell.outlineBlob(cell.center, body * kRadius);
    for (int i = 0; i < lumps; ++i) {
        const float wobble = cell.rng->range(-0.25F, 0.25F);
        const float size = cell.rng->range(0.8F, 1.0F) * lumpSize;
        const float angle = ((static_cast<float>(i) + wobble) / static_cast<float>(lumps)) * kTwoPi;
        cell.outlineBlob(cell.at(angle, (1.0F - size) * kRadius), size * kRadius);
    }
}

// Leaf clumps over the canopy. Clumps near the middle stand higher, so they
// catch more light and get lighter colors. They also shift toward the sun.
void leafClumps(const Cell& cell, std::span<const Rgba> colors, int count, float minSize,
                float maxSize) {
    const float reach = 0.8F * kRadius;
    const auto lightest = static_cast<int>(colors.size()) - 1;
    for (int i = 0; i < count; ++i) {
        const float angle = cell.rng->range(0.0F, kTwoPi);
        const float distance = std::sqrt(cell.rng->nextFloat()) * reach;
        const float pick = cell.rng->nextFloat();
        const float size = cell.rng->range(minSize, maxSize) * kRadius;
        const float lift = 1.0F - (distance / reach); // 1 in the middle, 0 at the edge
        const int level = std::min(lightest, 1 + static_cast<int>((pick + lift) * 1.6F));
        const PixelVec spot = cell.at(angle, distance);
        const float shift = lift * 0.25F * kRadius;
        const PixelVec lit{spot.x + (kTowardSun.x * shift), spot.y + (kTowardSun.y * shift)};
        fillEllipse(*cell.color, lit, {size, size}, 0.0F, colors[static_cast<std::size_t>(level)]);
    }
}

void grit(const Cell& cell, int count) {
    for (int i = 0; i < count; ++i) {
        const float angle = cell.rng->range(0.0F, kTwoPi);
        const float distance = std::sqrt(cell.rng->nextFloat()) * 0.85F * kRadius;
        const float size = cell.rng->range(1.0F, 2.5F);
        const PixelVec spot = cell.at(angle, distance);
        fillRect(*cell.color, spot, {size, size}, kGrit);
    }
}

void paintTree(const Cell& cell) {
    lumpyOutline(cell, 10, 0.72F, 0.3F);
    leafClumps(cell, kTreeColors, 40, 0.12F, 0.22F);
    grit(cell, 30);
}

void paintBush(const Cell& cell) {
    lumpyOutline(cell, 14, 0.74F, 0.24F);
    leafClumps(cell, kBushColors, 45, 0.1F, 0.18F);
    grit(cell, 25);
}

void paintBougainvillea(const Cell& cell) {
    lumpyOutline(cell, 14, 0.74F, 0.24F);
    // A few green leaves show between the flowers.
    leafClumps(cell, std::span(kBushColors).subspan(0, 3), 20, 0.1F, 0.16F);
    leafClumps(cell, kFlowerColors, 60, 0.07F, 0.13F);
    grit(cell, 20);
}

// A palm crown: long fronds out from the middle, in two shades, each with a
// dark middle line. The trunk's top shows in the middle.
void paintPalm(const Cell& cell) {
    constexpr int kFronds = 11;
    for (int i = 0; i < kFronds; ++i) {
        const float wobble = cell.rng->range(-0.15F, 0.15F);
        const float length = cell.rng->range(0.9F, 1.0F) * kRadius;
        const float angle = ((static_cast<float>(i) + wobble) / kFronds) * kTwoPi;
        const Rgba leaf = kPalmFronds.at(static_cast<std::size_t>(i % 2));
        const PixelVec middle = cell.at(angle, length / 2.0F);
        const PixelVec radii{length / 2.0F, 0.13F * kRadius};
        fillEllipse(*cell.color, middle, radii, angle, leaf);
        fillEllipse(*cell.cover, middle, radii, angle, kSolid);
        const std::array rib{cell.center, cell.at(angle, length * 0.95F)};
        strokePolyline(*cell.color, rib, 1.2F, kPalmRib);
    }
    const PixelVec top{0.14F * kRadius, 0.14F * kRadius};
    fillEllipse(*cell.color, cell.center, top, 0.0F, kPalmTrunkTop);
    fillEllipse(*cell.cover, cell.center, top, 0.0F, kSolid);
}

// The color under the see-through margin. When the GPU blends an edge pixel
// with its clear neighbors, this color leaks in. A dark leaf color keeps the
// edge from getting a black or white fringe.
Rgba backgroundOf(PlantKind kind) {
    switch (kind) {
    case PlantKind::Tree:
        return kTreeColors[0];
    case PlantKind::Palm:
        return kPalmFronds[0];
    case PlantKind::Bush:
        return kBushColors[0];
    case PlantKind::Bougainvillea:
        return kFlowerColors[0];
    }
    return kTreeColors[0];
}

} // namespace

UvRect canopyCell(PlantKind kind, int picture) {
    const auto column = static_cast<float>(kind);
    const auto row =
        static_cast<float>(((picture % kCanopyPictures) + kCanopyPictures) % kCanopyPictures);
    constexpr float kU = 1.0F / kPlantKindCount;
    constexpr float kV = 1.0F / kCanopyPictures;
    return {{column * kU, row * kV}, {(column + 1.0F) * kU, (row + 1.0F) * kV}};
}

ImageRgba makeCanopyAtlas(std::uint32_t seed) {
    ImageRgba color(kCanopyAtlasWidth, kCanopyAtlasHeight, kTreeColors[0]);
    ImageRgba cover(kCanopyAtlasWidth, kCanopyAtlasHeight, Rgba{0, 0, 0, 255});
    Mulberry32 rng(seed);
    constexpr std::array kKinds{PlantKind::Tree, PlantKind::Palm, PlantKind::Bush,
                                PlantKind::Bougainvillea};
    for (const PlantKind kind : kKinds) {
        for (int picture = 0; picture < kCanopyPictures; ++picture) {
            const PixelVec corner{static_cast<float>(kind) * kCellF,
                                  static_cast<float>(picture) * kCellF};
            fillRect(color, corner, {kCellF, kCellF}, backgroundOf(kind));
            const Cell cell{
                &color, &cover, {corner.x + (kCellF / 2.0F), corner.y + (kCellF / 2.0F)}, &rng};
            switch (kind) {
            case PlantKind::Tree:
                paintTree(cell);
                break;
            case PlantKind::Palm:
                paintPalm(cell);
                break;
            case PlantKind::Bush:
                paintBush(cell);
                break;
            case PlantKind::Bougainvillea:
                paintBougainvillea(cell);
                break;
            }
        }
    }
    // The white outline becomes the alpha.
    for (int y = 0; y < color.height(); ++y) {
        for (int x = 0; x < color.width(); ++x) {
            color.setAlpha(x, y, cover.at(x, y).r);
        }
    }
    return color;
}

ImageRgba canopySilhouette(const ImageRgba& atlas) {
    ImageRgba white(atlas.width(), atlas.height(), kSolid);
    for (int y = 0; y < atlas.height(); ++y) {
        for (int x = 0; x < atlas.width(); ++x) {
            white.setAlpha(x, y, atlas.at(x, y).a);
        }
    }
    return white;
}

} // namespace haganav::core
