#include "core/art/canopy_textures.hpp"
#include "core/map/plants.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

using namespace haganav::core;

namespace {

constexpr std::array kKinds{PlantKind::Tree, PlantKind::Palm, PlantKind::Bush,
                            PlantKind::Bougainvillea};

// The atlas pixel at texture coordinate `uv`.
Rgba pixelAt(const ImageRgba& image, Vec2 uv) {
    return image.at(static_cast<int>(uv.x * static_cast<float>(image.width())),
                    static_cast<int>(uv.y * static_cast<float>(image.height())));
}

// The average color of the solid pixels of one picture, as red minus green.
// Leaves are green (negative). Bougainvillea flowers are red (positive).
int redOverGreen(const ImageRgba& atlas, PlantKind kind) {
    const UvRect cell = canopyCell(kind, 0);
    const auto x0 = static_cast<int>(cell.min.x * kCanopyAtlasWidth);
    const auto y0 = static_cast<int>(cell.min.y * kCanopyAtlasHeight);
    long long sum = 0;
    long long count = 0;
    for (int y = y0; y < y0 + kCanopyCellSize; ++y) {
        for (int x = x0; x < x0 + kCanopyCellSize; ++x) {
            const Rgba p = atlas.at(x, y);
            if (p.a == 255) {
                sum += static_cast<int>(p.r) - static_cast<int>(p.g);
                ++count;
            }
        }
    }
    return count > 0 ? static_cast<int>(sum / count) : 0;
}

} // namespace

TEST_CASE("image alpha starts at the fill and only setAlpha changes it") {
    ImageRgba image(4, 4, Rgba{10, 20, 30, 0});
    image.blend(1, 1, Rgba{200, 200, 200, 255});
    CHECK(image.at(1, 1).a == 0); // blend mixes the color only
    CHECK(image.at(1, 1).r == 200);
    image.setAlpha(1, 1, 128);
    CHECK(image.at(1, 1) == Rgba{200, 200, 200, 128});
    image.setAlpha(-1, 4, 255); // wraps like at(): the last column, the first row
    CHECK(image.at(3, 0).a == 255);
}

TEST_CASE("canopy cells tile the atlas, one column per kind and one row per picture") {
    for (const PlantKind kind : kKinds) {
        for (int picture = 0; picture < kCanopyPictures; ++picture) {
            const UvRect cell = canopyCell(kind, picture);
            CHECK(cell.min.x == doctest::Approx(static_cast<float>(kind) / kPlantKindCount));
            CHECK(cell.min.y == doctest::Approx(static_cast<float>(picture) / kCanopyPictures));
            CHECK(cell.max.x - cell.min.x == doctest::Approx(1.0F / kPlantKindCount));
            CHECK(cell.max.y - cell.min.y == doctest::Approx(1.0F / kCanopyPictures));
        }
        // A picture number past the end wraps around.
        CHECK(canopyCell(kind, kCanopyPictures).min.y == doctest::Approx(0.0F));
        CHECK(canopyCell(kind, -1).min.y == doctest::Approx(canopyCell(kind, 1).min.y));
    }
}

TEST_CASE("the canopy atlas is solid in the middle of each picture and clear at its edges") {
    const ImageRgba atlas = makeCanopyAtlas(1U);
    REQUIRE(atlas.width() == kCanopyAtlasWidth);
    REQUIRE(atlas.height() == kCanopyAtlasHeight);
    for (const PlantKind kind : kKinds) {
        for (int picture = 0; picture < kCanopyPictures; ++picture) {
            const UvRect cell = canopyCell(kind, picture);
            CHECK(pixelAt(atlas, lerp(cell.min, cell.max, 0.5F)).a == 255);
            // The outermost ring of pixels is clear, so no picture bleeds
            // into its neighbor.
            const auto x0 = static_cast<int>(cell.min.x * kCanopyAtlasWidth);
            const auto y0 = static_cast<int>(cell.min.y * kCanopyAtlasHeight);
            const int last = kCanopyCellSize - 1;
            for (int i = 0; i < kCanopyCellSize; ++i) {
                CHECK(atlas.at(x0 + i, y0).a == 0);
                CHECK(atlas.at(x0 + i, y0 + last).a == 0);
                CHECK(atlas.at(x0, y0 + i).a == 0);
                CHECK(atlas.at(x0 + last, y0 + i).a == 0);
            }
        }
    }
}

TEST_CASE("the canopy atlas repeats with its seed") {
    const ImageRgba first = makeCanopyAtlas(5U);
    CHECK(std::ranges::equal(first.pixels(), makeCanopyAtlas(5U).pixels()));
    CHECK_FALSE(std::ranges::equal(first.pixels(), makeCanopyAtlas(6U).pixels()));
}

TEST_CASE("leaves are green, bougainvillea is red, and nothing is bright") {
    const ImageRgba atlas = makeCanopyAtlas(1U);
    CHECK(redOverGreen(atlas, PlantKind::Tree) < 0);
    CHECK(redOverGreen(atlas, PlantKind::Bush) < 0);
    CHECK(redOverGreen(atlas, PlantKind::Palm) < 0);
    CHECK(redOverGreen(atlas, PlantKind::Bougainvillea) > 0);
    // Muted, not candy (docs/art-direction.md, rule 2). The brightest
    // channel of these palette rows is the red of bougainvillea #80405a (128).
    const auto brightest =
        std::ranges::max(atlas.pixels(), {}, [](Rgba p) { return std::max({p.r, p.g, p.b}); });
    CHECK(std::max({brightest.r, brightest.g, brightest.b}) <= 140);
}

TEST_CASE("the silhouette is white with the atlas alpha") {
    const ImageRgba atlas = makeCanopyAtlas(1U);
    const ImageRgba white = canopySilhouette(atlas);
    REQUIRE(white.pixels().size() == atlas.pixels().size());
    for (std::size_t i = 0; i < atlas.pixels().size(); ++i) {
        const Rgba p = white.pixels()[i];
        REQUIRE(p == Rgba{255, 255, 255, atlas.pixels()[i].a});
    }
}

TEST_CASE("no canopy picture bleeds into its neighbor at any mipmap level") {
    // The silhouette has the same alpha, so this covers the shadows too.
    const std::vector<ImageRgba> levels = mipChain(makeCanopyAtlas(1U), kCanopyMipLevels);
    REQUIRE(levels.size() == static_cast<std::size_t>(kCanopyMipLevels));
    for (const ImageRgba& level : levels) {
        // Every picture has the same number of pixels on each side.
        REQUIRE(level.width() % kPlantKindCount == 0);
        const int cellSize = level.width() / kPlantKindCount;
        REQUIRE(level.height() == cellSize * kCanopyPictures);
        for (const PlantKind kind : kKinds) {
            for (int picture = 0; picture < kCanopyPictures; ++picture) {
                const UvRect cell = canopyCell(kind, picture);
                const auto x0 = static_cast<int>(cell.min.x * static_cast<float>(level.width()));
                const auto y0 = static_cast<int>(cell.min.y * static_cast<float>(level.height()));
                // The middle stays solid, so a far canopy still shows.
                CHECK(level.at(x0 + (cellSize / 2), y0 + (cellSize / 2)).a >= 128);
                // The outermost ring stays clear. The GPU blends each pixel
                // it reads with the next one. At a picture's edge it then
                // mixes two clear pixels, so nothing leaks over.
                const int last = cellSize - 1;
                for (int i = 0; i < cellSize; ++i) {
                    CHECK(level.at(x0 + i, y0).a == 0);
                    CHECK(level.at(x0 + i, y0 + last).a == 0);
                    CHECK(level.at(x0, y0 + i).a == 0);
                    CHECK(level.at(x0 + last, y0 + i).a == 0);
                }
            }
        }
    }
}
