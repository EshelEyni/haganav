#include "core/art/surface_textures.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <map>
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
        // The doc gives footpaths one color. So nearly every pixel must stay
        // close to it: a light path, with grit in nearby shades.
        {SurfaceTexture::Footpath, {hex(0xd8c9a8)}},
        {SurfaceTexture::Facade,
         {hex(0xb9b09c), hex(0xada18a), hex(0xc0baae), hex(0xa89b84), hex(0xb3ab98), hex(0x9f988a),
          hex(0x273038), hex(0x5c6b78), hex(0x7d8287), hex(0xcfc9bd)}},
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

// The texture for `surface`, painted from seed 1. A 512-pixel ground texture
// takes a moment to paint in a debug build, and most test cases look at the
// same seed-1 textures. So each one is painted once and kept.
//
// A static local variable is made the first time the function runs, and it
// lives until the program ends. The lambda right after `=` fills it.
const ImageRgba& seedOneTexture(SurfaceTexture surface) {
    static const std::map<SurfaceTexture, ImageRgba> painted = [] {
        std::map<SurfaceTexture, ImageRgba> all;
        for (const SurfaceTexture each : kAllSurfaceTextures) {
            all.emplace(each, makeSurfaceTexture(each, 1U));
        }
        return all;
    }();
    return painted.at(surface);
}

} // namespace

TEST_CASE("every surface texture is an opaque square of the right size") {
    std::set<std::string> names;
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        const std::string name(surfaceTextureName(surface));
        INFO("surface: " << name);
        names.insert(name);
        const ImageRgba& image = seedOneTexture(surface);
        CHECK(image.width() == surfaceTextureSize(surface));
        CHECK(image.height() == surfaceTextureSize(surface));
        CHECK(std::ranges::all_of(image.pixels(), [](Rgba p) { return p.a == 255; }));
    }
    CHECK(names.size() == kAllSurfaceTextures.size()); // every name is different
}

TEST_CASE("the same seed always gives the same pixels") {
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        INFO("surface: " << std::string(surfaceTextureName(surface)));
        // The kept seed-1 texture saves one paint per surface. Big textures
        // are slow to paint in debug and ASan builds.
        const ImageRgba& first = seedOneTexture(surface);
        const ImageRgba again = makeSurfaceTexture(surface, 1U);
        const ImageRgba other = makeSurfaceTexture(surface, 2U);
        CHECK(std::ranges::equal(first.pixels(), again.pixels()));
        CHECK_FALSE(std::ranges::equal(first.pixels(), other.pixels()));
    }
}

TEST_CASE("texture colors stay near the art doc palette") {
    for (const PaletteSpec& spec : paletteSpecs()) {
        INFO("surface: " << std::string(surfaceTextureName(spec.surface)));
        const ImageRgba& image = seedOneTexture(spec.surface);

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
        const ImageRgba& image = seedOneTexture(surface);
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
        // The footpath is the lightest ground in the doc: #d8c9a8 has a
        // red channel of 216. Its pale dust, kFootpathDust in
        // surface_textures.cpp, is rgba(236, 226, 200, 0.2): the lightest
        // paint on a path. Blending only mixes the paints, so no pixel can
        // pass 236. The facade's window frames use the doc color #cfc9bd,
        // with a red channel of 207. Every other texture stays at 200 or
        // darker. Nothing comes near white (255).
        constexpr int kFootpathDustRed = 236;
        int brightLimit = 200;
        if (surface == SurfaceTexture::Footpath) {
            brightLimit = kFootpathDustRed;
        } else if (surface == SurfaceTexture::Facade) {
            brightLimit = 210;
        }
        CHECK(brightest <= brightLimit);
    }
}

TEST_CASE("only roof tiles and facades keep the small size; the rest use ground UVs (#61)") {
    // groundUv() spreads one texture over 48 m. A 128-pixel texture drawn
    // that way would look 4 times too coarse. The flat roof slab uses
    // groundUv() too, so its texture has the ground size. Roof tiles and
    // facades have their own UVs (12 m of slope, and whole window cells).
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        INFO("surface: " << std::string(surfaceTextureName(surface)));
        const bool small =
            surface == SurfaceTexture::RoofTiles || surface == SurfaceTexture::Facade;
        const int expected = small ? kSurfaceTextureSize : kGroundTextureSize;
        CHECK(surfaceTextureSize(surface) == expected);
    }
    CHECK(static_cast<float>(kGroundTextureSize) / kTexelsPerMeter == doctest::Approx(48.0F));
}

TEST_CASE("big textures do not repeat every 12 m inside (#61)") {
    // A 512-pixel texture covers 48 m. If it were only a 12 m texture copied
    // 4 x 4 times, every pixel would match the one 128 pixels (12 m) away,
    // and the old grid would be back. Random dots and patches make
    // neighbors 12 m apart differ. A copied texture would score 0 here.
    constexpr int kOldSize = 128;
    for (const SurfaceTexture surface : kAllSurfaceTextures) {
        if (surfaceTextureSize(surface) != kGroundTextureSize) {
            continue; // roof tiles and facades stay small
        }
        INFO("surface: " << std::string(surfaceTextureName(surface)));
        const ImageRgba& image = seedOneTexture(surface);
        double sum = 0.0;
        for (int y = 0; y < image.height(); ++y) {
            for (int x = 0; x < image.width(); ++x) {
                sum += distance(image.at(x, y), image.at(x + kOldSize, y));
                sum += distance(image.at(x, y), image.at(x, y + kOldSize));
            }
        }
        const double average = sum / (2.0 * static_cast<double>(image.pixels().size()));
        CHECK(average > 3.0);
    }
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

TEST_CASE("every facade cell has one window, with plain wall around it") {
    const ImageRgba image = makeSurfaceTexture(SurfaceTexture::Facade, 1U);
    // Glass is the only dark part of a facade. Its lightest doc color is
    // #7d8287. Plaster, frames and shutters are all lighter.
    const auto isGlass = [&image](int x, int y) {
        const Rgba p = image.at(x, y);
        return std::max({p.r, p.g, p.b}) <= 0x87;
    };
    constexpr int kCell = kFacadeCellSize;
    for (int row = 0; row < kFacadeFloorsPerTexture; ++row) {
        for (int col = 0; col < kFacadeBaysPerTexture; ++col) {
            INFO("cell " << col << ", " << row);
            int glass = 0;
            int glassInMargin = 0;
            for (int y = 0; y < kCell; ++y) {
                for (int x = 0; x < kCell; ++x) {
                    if (!isGlass((col * kCell) + x, (row * kCell) + y)) {
                        continue;
                    }
                    ++glass;
                    const bool margin = x < kFacadeSideMargin || x >= kCell - kFacadeSideMargin ||
                                        y >= kCell - kFacadeFootMargin;
                    glassInMargin += margin ? 1 : 0;
                }
            }
            CHECK(glass >= 10); // some glass always shows under the roller shutter
            CHECK(glassInMargin == 0);
        }
    }
}
