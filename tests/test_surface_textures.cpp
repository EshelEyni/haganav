#include "core/art/surface_textures.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <set>
#include <string>
#include <vector>

using namespace haganav::core;

namespace {

Rgba hex(std::uint32_t rgb) {
    return {static_cast<std::uint8_t>((rgb >> 16U) & 0xFFU),
            static_cast<std::uint8_t>((rgb >> 8U) & 0xFFU), static_cast<std::uint8_t>(rgb & 0xFFU),
            255};
}

// A see-through doc color, like rgba(20, 18, 16, 0.35), mixed over `base`.
Rgba over(Rgba base, int r, int g, int b, double alpha) {
    const auto mix = [alpha](std::uint8_t under, int top) {
        return static_cast<std::uint8_t>(std::lround(under + ((top - under) * alpha)));
    };
    return {mix(base.r, r), mix(base.g, g), mix(base.b, b), 255};
}

// The colors docs/art-direction.md lists for one surface. Mixed colors
// (patches, stains, oil) are mixed over the base first. These are copied from
// the doc on purpose, so a wrong color in the texture code gets caught.
struct PaletteSpec {
    SurfaceTexture surface;
    std::vector<Rgba> colors;
};

std::vector<PaletteSpec> paletteSpecs() {
    const Rgba asphalt = hex(0x4d4c4b);
    const Rgba lawn = hex(0x5f6a3e);
    const Rgba yard = hex(0x958a76);
    const Rgba tile = hex(0x84432f);
    return {
        {SurfaceTexture::Asphalt,
         {asphalt, hex(0x44433f), hex(0x575551), hex(0x5e5c58), hex(0x3c3b39),
          over(asphalt, 105, 102, 96, 0.35), over(asphalt, 20, 18, 16, 0.35),
          over(asphalt, 25, 24, 22, 0.5)}},
        {SurfaceTexture::SidewalkPavers,
         {hex(0x6f6c66), hex(0x8b8780), hex(0x827e77), hex(0x7a766f), hex(0x918c84),
          hex(0x857a70)}},
        {SurfaceTexture::SharedStreetPavers,
         {hex(0x6e645a), hex(0x857a6e), hex(0x7b7064), hex(0x8a7f72), hex(0x776b5f)}},
        {SurfaceTexture::Lawn,
         {lawn, hex(0x556037), hex(0x6b7547), hex(0x757c4c), hex(0x4b5531), hex(0x7d7a50),
          over(lawn, 140, 125, 90, 0.3)}},
        {SurfaceTexture::YardGround,
         {yard, hex(0x8a7f6b), hex(0x9e9380), hex(0x837864), hex(0xa59a86), hex(0x7a705e),
          over(yard, 90, 96, 60, 0.3)}},
        {SurfaceTexture::BareEarth,
         {hex(0x8f8471), hex(0x857a67), hex(0x9a8f7b), hex(0x7d725f), hex(0xa29681)}},
        {SurfaceTexture::RoofTiles,
         {hex(0x8e4a36), tile, hex(0x97563e), hex(0x7a4232), hex(0x5e3022),
          over(tile, 30, 25, 20, 0.22), over(tile, 110, 110, 90, 0.2)}},
        {SurfaceTexture::FlatRoof,
         {hex(0x9d988e), hex(0x938e84), hex(0xa8a398), hex(0x8a857b), hex(0xb8b2a6)}},
    };
}

// Straight-line distance between two colors in RGB space (0 to about 441).
double distance(Rgba a, Rgba b) {
    const double dr = a.r - b.r;
    const double dg = a.g - b.g;
    const double db = a.b - b.b;
    return std::sqrt((dr * dr) + (dg * dg) + (db * db));
}

double distanceToPalette(Rgba c, const std::vector<Rgba>& palette) {
    double best = 1e9;
    for (const Rgba& p : palette) {
        best = std::min(best, distance(c, p));
    }
    return best;
}

Rgba averageColor(const ImageRgba& image) {
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
    for (const Rgba& p : image.pixels()) {
        r += p.r;
        g += p.g;
        b += p.b;
    }
    const auto n = static_cast<double>(image.pixels().size());
    return {static_cast<std::uint8_t>(std::lround(r / n)),
            static_cast<std::uint8_t>(std::lround(g / n)),
            static_cast<std::uint8_t>(std::lround(b / n)), 255};
}

// The average color jump from column x1 to column x2.
double columnJump(const ImageRgba& image, int x1, int x2) {
    double sum = 0.0;
    for (int y = 0; y < image.height(); ++y) {
        sum += distance(image.at(x1, y), image.at(x2, y));
    }
    return sum / image.height();
}

// The average color jump from row y1 to row y2.
double rowJump(const ImageRgba& image, int y1, int y2) {
    double sum = 0.0;
    for (int x = 0; x < image.width(); ++x) {
        sum += distance(image.at(x, y1), image.at(x, y2));
    }
    return sum / image.width();
}

// Place copies of the image side by side. Where they meet, the last column
// touches the first one. That jump must look like any jump inside the image,
// or the eye sees a seam. Random dots make every jump a little different, so
// the seam gets 25% slack over the biggest jump inside.
bool tilesWithoutSeam(const ImageRgba& image) {
    double biggestColumnJump = 0.0;
    for (int x = 0; x + 1 < image.width(); ++x) {
        biggestColumnJump = std::max(biggestColumnJump, columnJump(image, x, x + 1));
    }
    double biggestRowJump = 0.0;
    for (int y = 0; y + 1 < image.height(); ++y) {
        biggestRowJump = std::max(biggestRowJump, rowJump(image, y, y + 1));
    }
    const double seamX = columnJump(image, image.width() - 1, 0);
    const double seamY = rowJump(image, image.height() - 1, 0);
    return seamX <= 1.25 * biggestColumnJump && seamY <= 1.25 * biggestRowJump;
}

} // namespace

TEST_CASE("every surface texture is an opaque square of the right size") {
    std::set<std::string> names;
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        const std::string name(surfaceTextureName(surface));
        INFO("surface: " << name);
        names.insert(name);
        const ImageRgba image = makeSurfaceTexture(surface, 1U);
        CHECK(image.width() == kSurfaceTextureSize);
        CHECK(image.height() == kSurfaceTextureSize);
        CHECK(std::ranges::all_of(image.pixels(), [](Rgba p) { return p.a == 255; }));
    }
    CHECK(names.size() == kAllSurfaceTextures.size()); // every name is different
}

TEST_CASE("the same seed always gives the same pixels") {
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        INFO("surface: " << std::string(surfaceTextureName(surface)));
        const ImageRgba first = makeSurfaceTexture(surface, 7U);
        const ImageRgba again = makeSurfaceTexture(surface, 7U);
        const ImageRgba other = makeSurfaceTexture(surface, 8U);
        CHECK(std::ranges::equal(first.pixels(), again.pixels()));
        CHECK_FALSE(std::ranges::equal(first.pixels(), other.pixels()));
    }
}

TEST_CASE("texture colors stay near the art doc palette") {
    for (const PaletteSpec& spec : paletteSpecs()) {
        INFO("surface: " << std::string(surfaceTextureName(spec.surface)));
        const ImageRgba image = makeSurfaceTexture(spec.surface, 1U);

        // The overall tone is a doc color.
        CHECK(distanceToPalette(averageColor(image), spec.colors) <= 12.0);

        // Nearly every pixel is a doc color or a close shade of one. A few
        // pixels may go further, where stains and dots pile up.
        const auto near = std::ranges::count_if(
            image.pixels(), [&spec](Rgba p) { return distanceToPalette(p, spec.colors) <= 24.0; });
        CHECK(static_cast<double>(near) >= 0.95 * static_cast<double>(image.pixels().size()));
    }
}

TEST_CASE("textures are muted: no candy colors and no white") {
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        INFO("surface: " << std::string(surfaceTextureName(surface)));
        const ImageRgba image = makeSurfaceTexture(surface, 1U);
        int biggestSpread = 0;
        int brightest = 0;
        for (const Rgba& p : image.pixels()) {
            const int high = std::max({p.r, p.g, p.b});
            const int low = std::min({p.r, p.g, p.b});
            biggestSpread = std::max(biggestSpread, high - low);
            brightest = std::max(brightest, high);
        }
        // The spread between a pixel's strongest and weakest channel measures
        // how colorful it is. The most colorful doc color here is the roof
        // tile #97563e, with a spread of 89.
        CHECK(biggestSpread <= 100);
        CHECK(brightest <= 200);
    }
}

TEST_CASE("textures tile with no visible seam") {
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        INFO("surface: " << std::string(surfaceTextureName(surface)));
        CHECK(tilesWithoutSeam(makeSurfaceTexture(surface, 1U)));
    }
}

TEST_CASE("the seam check catches a texture that does not tile") {
    // A left-to-right fade: dark on the left edge, light on the right edge.
    // Side by side, the light edge meets the dark one: a clear seam.
    ImageRgba fade(32, 32, Rgba{0, 0, 0, 255});
    for (int y = 0; y < 32; ++y) {
        for (int x = 0; x < 32; ++x) {
            fade.blend(x, y, Rgba{255, 255, 255, 255}, static_cast<float>(x) / 31.0F);
        }
    }
    CHECK_FALSE(tilesWithoutSeam(fade));
}

// Not a real test. Run it by hand to look at the textures:
//   haganav_tests --no-skip --test-case="*picture*"
// It writes one PPM picture per texture into the current folder.
// Many image viewers open PPM files (for example GIMP or IrfanView).
TEST_CASE("save each surface texture as a PPM picture" * doctest::skip()) {
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        const ImageRgba image = makeSurfaceTexture(surface, 1U);
        std::ofstream out(std::string(surfaceTextureName(surface)) + ".ppm", std::ios::binary);
        out << "P6\n" << image.width() << ' ' << image.height() << "\n255\n";
        for (const Rgba& p : image.pixels()) {
            out.put(static_cast<char>(p.r));
            out.put(static_cast<char>(p.g));
            out.put(static_cast<char>(p.b));
        }
        CHECK(out.good());
    }
}
