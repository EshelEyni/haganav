#include "core/art/surface_textures.hpp"

#include "core/art/mulberry32.hpp"

#include <array>
#include <numbers>
#include <span>

// A note on random numbers and order.
//
// A texture is only the same every time if its random numbers are drawn in
// the same order every time. C++ does not fix the order in which it works out
// the arguments of a function call. So f(rng.nextFloat(), rng.nextFloat())
// may give its two arguments swapped values on another compiler.
//
// Inside braces the order IS fixed: in PixelVec{rng.range(..), rng.range(..)}
// the x part is drawn first. So this file draws random numbers either into
// named variables, one per line, or inside braces. Never as two arguments of
// one call.

namespace haganav::core {

namespace {

constexpr int kSize = kSurfaceTextureSize; // roof tiles and facades
constexpr auto kSizeF = static_cast<float>(kSurfaceTextureSize);
constexpr int kGroundSize = kGroundTextureSize; // ground, paths, flat roofs
constexpr auto kGroundSizeF = static_cast<float>(kGroundTextureSize);

// A ground-size texture has the area of 4 x 4 small ones. So it gets 16
// times as many dots, patches and cracks, and the grit stays as dense as it
// was when every texture was 128 pixels (#61).
static_assert(kGroundSize % kSize == 0);
constexpr int kGroundArea = (kGroundSize / kSize) * (kGroundSize / kSize);

// An opaque color written like the art doc, for example hex(0x4d4c4b).
constexpr Rgba hex(std::uint32_t rgb) {
    return {static_cast<std::uint8_t>((rgb >> 16U) & 0xFFU),
            static_cast<std::uint8_t>((rgb >> 8U) & 0xFFU), static_cast<std::uint8_t>(rgb & 0xFFU),
            255};
}

// Round a number that is never negative to the nearest whole number.
// (std::lround cannot run at compile time in C++20, and this must.)
constexpr int roundPositive(float value) {
    const auto whole = static_cast<int>(value); // drops the fraction
    return (value - static_cast<float>(whole)) >= 0.5F ? whole + 1 : whole;
}

// A see-through color written like the art doc, for example rgba(20, 18, 16, 0.35).
constexpr Rgba rgba(int r, int g, int b, float alpha) {
    return {static_cast<std::uint8_t>(r), static_cast<std::uint8_t>(g),
            static_cast<std::uint8_t>(b), static_cast<std::uint8_t>(roundPositive(alpha * 255.0F))};
}

// The palette from docs/art-direction.md. Every color that is not in the doc
// is marked "extra" in its comment. The extra shades add variety, shading and
// grime, but no new hue.

constexpr Rgba kAsphalt = hex(0x4d4c4b);
constexpr std::array kAsphaltSpeckle{hex(0x44433f), hex(0x575551), hex(0x5e5c58),
                                     hex(0x3c3b39), hex(0x51504c), hex(0x686661)}; // last 2: extra
constexpr Rgba kAsphaltRepair = rgba(105, 102, 96, 0.35F);
constexpr Rgba kAsphaltOil = rgba(20, 18, 16, 0.35F);
constexpr Rgba kAsphaltCrack = rgba(25, 24, 22, 0.5F);

constexpr Rgba kSidewalkJoint = hex(0x6f6c66);
constexpr std::array kSidewalkPavers{hex(0x8b8780), hex(0x827e77), hex(0x7a766f), hex(0x918c84),
                                     hex(0x857a70)};
constexpr Rgba kSharedJoint = hex(0x6e645a);
constexpr std::array kSharedPavers{hex(0x857a6e), hex(0x7b7064), hex(0x8a7f72), hex(0x776b5f)};
constexpr std::array kPaverGrime{rgba(40, 38, 34, 0.4F)}; // extra: dark grit
constexpr Rgba kPaverStain = rgba(40, 36, 30, 0.18F);     // extra: soft stains

constexpr Rgba kLawn = hex(0x5f6a3e);
constexpr std::array kLawnSpeckle{hex(0x556037), hex(0x6b7547), hex(0x757c4c), hex(0x4b5531),
                                  hex(0x7d7a50), hex(0x686448), hex(0x59613c)}; // last 2: extra
constexpr Rgba kLawnDryPatch = rgba(140, 125, 90, 0.3F);

constexpr Rgba kYard = hex(0x958a76);
constexpr std::array kYardSpeckle{hex(0x8a7f6b), hex(0x9e9380), hex(0x837864),
                                  hex(0xa59a86), hex(0x7a705e), hex(0x8f8471)}; // last: extra
constexpr Rgba kYardStain = rgba(40, 34, 26, 0.2F); // extra: dark stains, from the mockup
constexpr Rgba kYardOlivePatch = rgba(90, 96, 60, 0.3F);

constexpr Rgba kEarth = hex(0x8f8471);
constexpr std::array kEarthSpeckle{hex(0x857a67), hex(0x9a8f7b), hex(0x7d725f), hex(0xa29681),
                                   hex(0x746a59)};               // last: extra
constexpr std::array kEarthClumps{hex(0x746a59), hex(0x6a6248)}; // extra: darker clods

// Each house tints the tiles to one of the four doc tile colors (#44). So
// the texture itself only varies a little: the lightest doc color and a few
// shades right next to it (all but the first: extra).
constexpr std::array kRoofTiles{kRoofTileBase, hex(0x93533c), hex(0x9a5940), hex(0x8f5039)};
constexpr Rgba kTileLight = rgba(230, 200, 170, 0.10F); // extra: sunlit side of a rounded tile
constexpr Rgba kTileShade = rgba(0, 0, 0, 0.12F);       // extra: the side that turns away
constexpr Rgba kTileShadow = rgba(0, 0, 0, 0.3F);       // extra: shadow where tile rows overlap
constexpr Rgba kTileChannel = rgba(0, 0, 0, 0.22F);     // extra: channel between two tiles
constexpr Rgba kTileSoot = rgba(30, 25, 20, 0.22F);     // dark stains
constexpr Rgba kTileLichen = rgba(110, 110, 90, 0.2F);  // dusty, gray-green stains
constexpr std::array kTileSpots{rgba(30, 25, 20, 0.35F),
                                rgba(120, 120, 100, 0.3F)}; // extra: small dark and dusty spots

constexpr Rgba kConcrete = hex(0x9d988e);
constexpr std::array kConcreteSpeckle{hex(0x938e84), hex(0xa8a398), hex(0x8a857b),
                                      hex(0x7f7a70)};    // last: extra
constexpr Rgba kConcreteJoint = rgba(0, 0, 0, 0.12F);    // extra: joints between slabs
constexpr Rgba kConcreteStain = rgba(40, 36, 30, 0.18F); // extra: soft stains

// Footpaths: the doc gives one color, #d8c9a8. Every other footpath color
// is extra: a nearby shade with the same warm hue.
constexpr Rgba kFootpath = hex(0xd8c9a8);
constexpr std::array kFootpathGrain{hex(0xcdbd9b), hex(0xe2d4b5), hex(0xd1c2a0), hex(0xdccfb0)};
constexpr std::array kFootpathStones{hex(0xc4b492), hex(0xbcac8a)}; // extra: darker stones
constexpr Rgba kFootpathWear = rgba(120, 104, 76, 0.14F);           // extra: trodden spots
constexpr Rgba kFootpathDust = rgba(236, 226, 200, 0.2F);           // extra: loose, pale dust

constexpr std::array kWallSpeckle{hex(0xb9b09c), hex(0xb3ab98), hex(0xc6c0b4),
                                  hex(0xb7b1a5)};     // last 2: extra
constexpr Rgba kWallStain = rgba(45, 38, 30, 0.08F);  // extra: soft, old weathering
constexpr Rgba kWallStreak = rgba(45, 38, 30, 0.15F); // extra: rain streak under a sill
constexpr Rgba kSillShadow = rgba(45, 38, 30, 0.3F);  // extra: shadow under a sill
// Dark glass is listed twice, so it comes up half the time.
constexpr std::array kGlass{hex(0x273038), hex(0x273038), hex(0x5c6b78), hex(0x7d8287)};
constexpr Rgba kGlassGlint = rgba(0x7d, 0x82, 0x87, 0.35F); // sky reflected in the glass
constexpr Rgba kWindowFrame = hex(0xcfc9bd);                // frames, sills and shutters
constexpr Rgba kShutterSlat = rgba(0, 0, 0, 0.12F);         // extra: thin lines between slats

// Paver and tile layouts must repeat an exact number of times across the
// texture. Otherwise the last paver would be cut off and a seam would show.
// static_assert checks this when the code compiles.
constexpr int kPaverW = 16; // sidewalk paver with its joint: 1.5 x 0.75 m
constexpr int kPaverH = 8;
static_assert(kGroundSize % kPaverW == 0 && kGroundSize % (2 * kPaverH) == 0);
constexpr int kBrickUnit = 8; // shared-street brick: 2 x 1 units
static_assert(kGroundSize % (4 * kBrickUnit) == 0);
constexpr int kTileW = 8; // one roof tile
constexpr int kTileH = 8;
static_assert(kSize % kTileW == 0 && kSize % kTileH == 0);
constexpr int kSlab = 64; // flat-roof concrete slab, 6 m
static_assert(kGroundSize % kSlab == 0);

// One window in a facade cell, in pixels from the cell's top-left corner.
// A cell is one floor of 3.1 m, so a pixel row is about 10 cm. The frame
// runs from 2.3 m above the floor (row 7) down to the sill, about 1 m up.
constexpr int kCell = kFacadeCellSize;
constexpr int kFrameX = kFacadeSideMargin + 1;
constexpr int kFrameY = 7;
constexpr int kSillY = kCell - kFacadeFootMargin - 2; // the sill row, then its shadow row
constexpr int kFrameW = kCell - (2 * kFrameX);
constexpr int kFrameH = kSillY - kFrameY;
constexpr int kGlassH = kFrameH - 2;
static_assert(kFrameW > 2 && kGlassH > 2);

// A random spot anywhere on `image`.
PixelVec randomPoint(Mulberry32& rng, const ImageRgba& image) {
    return {rng.range(0.0F, static_cast<float>(image.width())),
            rng.range(0.0F, static_cast<float>(image.height()))}; // braces: x is drawn first
}

Rgba pick(Mulberry32& rng, std::span<const Rgba> colors) {
    return colors[rng.below(colors.size())];
}

// `count` soft, turned ellipses: stains, dry patches, oil.
void blobs(ImageRgba& image, Mulberry32& rng, int count, PixelVec minRadii, PixelVec maxRadii,
           Rgba color) {
    for (int i = 0; i < count; ++i) {
        const PixelVec center = randomPoint(rng, image);
        const PixelVec radii{rng.range(minRadii.x, maxRadii.x), rng.range(minRadii.y, maxRadii.y)};
        const float angle = rng.range(0.0F, std::numbers::pi_v<float>);
        fillEllipse(image, center, radii, angle, color);
    }
}

// Paint one paver of the given size, leaving a 1-pixel joint on every side.
// Two neighbors together leave a 2-pixel joint of the base color.
void paver(ImageRgba& image, int x, int y, int width, int height, Rgba color) {
    fillRect(image, {static_cast<float>(x + 1), static_cast<float>(y + 1)},
             {static_cast<float>(width - 2), static_cast<float>(height - 2)}, color);
}

ImageRgba asphalt(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kAsphalt);
    speckle(image, rng, 1800 * kGroundArea, kAsphaltSpeckle, 1.0F, 2.0F);
    for (int i = 0; i < 3 * kGroundArea; ++i) { // repair patches: newer, lighter asphalt
        const PixelVec corner = randomPoint(rng, image);
        const PixelVec size{rng.range(14.0F, 34.0F), rng.range(8.0F, 22.0F)};
        fillRect(image, corner, size, kAsphaltRepair);
    }
    blobs(image, rng, 6 * kGroundArea, {3.0F, 2.0F}, {11.0F, 7.0F}, kAsphaltOil);
    for (int i = 0; i < 3 * kGroundArea; ++i) { // cracks: short random zigzags
        std::array<PixelVec, 5> points{};
        points[0] = randomPoint(rng, image);
        for (std::size_t k = 1; k < points.size(); ++k) {
            const PixelVec step{rng.range(-12.0F, 12.0F), rng.range(-12.0F, 12.0F)};
            points[k] = {points[k - 1].x + step.x, points[k - 1].y + step.y};
        }
        strokePolyline(image, points, 1.0F, kAsphaltCrack);
    }
    return image;
}

// Sidewalk: rectangular pavers in a running bond. Each row is shifted by half
// a paver, like bricks in a wall.
ImageRgba sidewalkPavers(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kSidewalkJoint);
    for (int row = 0; row < kGroundSize / kPaverH; ++row) {
        const int shift = (row % 2) * (kPaverW / 2);
        for (int col = 0; col < kGroundSize / kPaverW; ++col) {
            paver(image, (col * kPaverW) + shift, row * kPaverH, kPaverW, kPaverH,
                  pick(rng, kSidewalkPavers));
        }
    }
    speckle(image, rng, 500 * kGroundArea, kSidewalkPavers, 1.0F, 1.5F); // worn spots and sand
    speckle(image, rng, 400 * kGroundArea, kPaverGrime, 1.0F, 2.0F);
    blobs(image, rng, 5 * kGroundArea, {4.0F, 3.0F}, {10.0F, 6.0F}, kPaverStain);
    return image;
}

// Shared street: bricks in a herringbone, which holds up under car traffic.
// A lying brick (2 x 1 units) has a standing brick (1 x 2 units) under its
// left half. Each pair sits one unit right and one unit down from the last,
// which makes the zigzag. The pattern repeats every 4 units.
ImageRgba sharedStreetPavers(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kSharedJoint);
    constexpr int kUnit = kBrickUnit;
    constexpr int kUnits = kGroundSize / kUnit;
    for (int k = 0; k < kUnits; ++k) {
        for (int band = 0; band < kUnits; band += 4) {
            const int x = (k + band) * kUnit;
            const int y = k * kUnit;
            paver(image, x, y, 2 * kUnit, kUnit, pick(rng, kSharedPavers));
            paver(image, x, y + kUnit, kUnit, 2 * kUnit, pick(rng, kSharedPavers));
        }
    }
    speckle(image, rng, 500 * kGroundArea, kSharedPavers, 1.0F, 1.5F);
    speckle(image, rng, 400 * kGroundArea, kPaverGrime, 1.0F, 2.0F);
    blobs(image, rng, 5 * kGroundArea, {4.0F, 3.0F}, {10.0F, 6.0F}, kPaverStain);
    return image;
}

ImageRgba lawn(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kLawn);
    speckle(image, rng, 3900 * kGroundArea, kLawnSpeckle, 1.0F, 2.0F);
    blobs(image, rng, 14 * kGroundArea, {4.0F, 3.0F}, {12.0F, 8.0F}, kLawnDryPatch);
    return image;
}

ImageRgba yardGround(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kYard);
    speckle(image, rng, 2200 * kGroundArea, kYardSpeckle, 1.0F, 2.0F);
    blobs(image, rng, 8 * kGroundArea, {5.0F, 3.0F}, {17.0F, 9.0F}, kYardStain);
    blobs(image, rng, 10 * kGroundArea, {6.0F, 4.0F}, {16.0F, 10.0F}, kYardOlivePatch);
    return image;
}

ImageRgba bareEarth(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kEarth);
    speckle(image, rng, 2850 * kGroundArea, kEarthSpeckle, 1.0F, 2.0F);
    speckle(image, rng, 90 * kGroundArea, kEarthClumps, 2.0F, 4.0F);
    return image;
}

// Dirt paths and tracks: light packed earth with fine gravel. Small grains
// (about 10 cm) cover most of it, with a few darker stones. Feet and wheels
// leave darker trodden spots, and loose dust lies in pale spots.
ImageRgba footpath(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kFootpath);
    speckle(image, rng, 2600 * kGroundArea, kFootpathGrain, 1.0F, 1.5F);
    speckle(image, rng, 70 * kGroundArea, kFootpathStones, 1.5F, 2.5F);
    blobs(image, rng, 8 * kGroundArea, {4.0F, 3.0F}, {12.0F, 7.0F}, kFootpathWear);
    blobs(image, rng, 6 * kGroundArea, {5.0F, 3.0F}, {14.0F, 8.0F}, kFootpathDust);
    return image;
}

// Weathered terracotta. Interlocking roof tiles sit in straight columns down
// the slope (a staggered layout would look like a brick wall). Each tile is
// rounded: its left side catches the sun, its right side turns away, and a
// dark channel runs along its right edge. A thin shadow line marks where the
// next row overlaps it. Each tile gets one of a few close shades.
ImageRgba roofTiles(Mulberry32& rng) {
    constexpr auto kTileWF = static_cast<float>(kTileW);
    constexpr auto kTileHF = static_cast<float>(kTileH);
    ImageRgba image(kSize, kSize, kRoofTiles[0]);
    for (int row = 0; row < kSize / kTileH; ++row) {
        const auto y = static_cast<float>(row * kTileH);
        for (int col = 0; col < kSize / kTileW; ++col) {
            const auto x = static_cast<float>(col * kTileW);
            fillRect(image, {x, y}, {kTileWF, kTileHF}, pick(rng, kRoofTiles));
            fillRect(image, {x + 1.0F, y}, {3.0F, kTileHF - 1.0F}, kTileLight);
            fillRect(image, {x + 5.0F, y}, {2.0F, kTileHF - 1.0F}, kTileShade);
            fillRect(image, {x + kTileWF - 1.0F, y}, {1.0F, kTileHF}, kTileChannel);
        }
        fillRect(image, {0.0F, y + kTileHF - 1.0F}, {kSizeF, 1.0F}, kTileShadow);
    }
    speckle(image, rng, 300, kTileSpots, 1.0F, 2.0F);
    blobs(image, rng, 6, {4.0F, 3.0F}, {14.0F, 8.0F}, kTileSoot);
    blobs(image, rng, 5, {4.0F, 3.0F}, {12.0F, 7.0F}, kTileLichen);
    return image;
}

// Flat roof concrete. The roof slab is drawn with world-space ground UVs,
// like the ground, so this texture has the ground size too.
ImageRgba flatRoof(Mulberry32& rng) {
    ImageRgba image(kGroundSize, kGroundSize, kConcrete);
    speckle(image, rng, 3500 * kGroundArea, kConcreteSpeckle, 1.0F, 2.0F);
    for (int line = 0; line < kGroundSize; line += kSlab) { // joints between concrete slabs
        const auto at = static_cast<float>(line);
        fillRect(image, {0.0F, at}, {kGroundSizeF, 1.0F}, kConcreteJoint);
        fillRect(image, {at, 0.0F}, {1.0F, kGroundSizeF}, kConcreteJoint);
    }
    blobs(image, rng, 5 * kGroundArea, {5.0F, 4.0F}, {14.0F, 9.0F}, kConcreteStain);
    return image;
}

// One window in the cell whose top-left corner is (x, y): a frame, glass,
// often a roller shutter part way down, a sill, and sometimes a streak of
// dirt that the rain washed down from the sill.
void window(ImageRgba& image, Mulberry32& rng, float x, float y) {
    const Rgba glass = pick(rng, kGlass);
    // 0 to kGlassH - 2 rows: some glass always shows, so the window reads as one.
    const auto shutterRows = static_cast<int>(rng.below(static_cast<std::size_t>(kGlassH - 1)));
    const bool twoPanes = rng.nextFloat() < 0.5F;
    const float streakX = rng.range(0.0F, static_cast<float>(kFrameW));

    constexpr auto kFx = static_cast<float>(kFrameX);
    constexpr auto kFy = static_cast<float>(kFrameY);
    constexpr auto kFw = static_cast<float>(kFrameW);
    constexpr auto kSill = static_cast<float>(kSillY);
    fillRect(image, {x + kFx, y + kFy}, {kFw, static_cast<float>(kFrameH)}, kWindowFrame);
    fillRect(image, {x + kFx + 1.0F, y + kFy + 1.0F}, {kFw - 2.0F, static_cast<float>(kGlassH)},
             glass);
    if (glass == kGlass[2]) { // only the mid-tone glass shows the sky clearly
        fillRect(image, {x + kFx + 2.0F, y + kFy + 2.0F}, {3.0F, 5.0F}, kGlassGlint);
    }
    if (twoPanes) { // a sliding window: a frame bar between its two panes
        fillRect(image, {x + (kCell / 2.0F), y + kFy + 1.0F}, {1.0F, static_cast<float>(kGlassH)},
                 kWindowFrame);
    }
    // The roller shutter comes down from the top, slat by slat.
    fillRect(image, {x + kFx + 1.0F, y + kFy + 1.0F}, {kFw - 2.0F, static_cast<float>(shutterRows)},
             kWindowFrame);
    for (int row = 1; row < shutterRows; row += 2) {
        fillRect(image, {x + kFx + 1.0F, y + kFy + 1.0F + static_cast<float>(row)},
                 {kFw - 2.0F, 1.0F}, kShutterSlat);
    }
    const auto sillX = static_cast<float>(kFacadeSideMargin);
    const float sillW = kFw + 2.0F;
    fillRect(image, {x + sillX, y + kSill}, {sillW, 1.0F}, kWindowFrame);
    fillRect(image, {x + sillX, y + kSill + 1.0F}, {sillW, 1.0F}, kSillShadow);
    fillRect(image, {x + kFx + streakX, y + kSill + 2.0F}, {1.0F, 4.0F}, kWallStreak);
}

// Plastered walls with one window per cell (see kFacadeCellSize). The
// plaster is the lightest doc wall color, so each building's tint can turn
// it into its own wall color.
ImageRgba facade(Mulberry32& rng) {
    ImageRgba image(kSize, kSize, kFacadeWallBase);
    speckle(image, rng, 1400, kWallSpeckle, 1.0F, 2.0F);
    blobs(image, rng, 6, {6.0F, 4.0F}, {16.0F, 10.0F}, kWallStain);
    for (int row = 0; row < kFacadeFloorsPerTexture; ++row) {
        for (int col = 0; col < kFacadeBaysPerTexture; ++col) {
            window(image, rng, static_cast<float>(col * kCell), static_cast<float>(row * kCell));
        }
    }
    return image;
}

} // namespace

int surfaceTextureSize(SurfaceTexture surface) {
    switch (surface) {
    case SurfaceTexture::Asphalt:
    case SurfaceTexture::SidewalkPavers:
    case SurfaceTexture::SharedStreetPavers:
    case SurfaceTexture::Lawn:
    case SurfaceTexture::YardGround:
    case SurfaceTexture::BareEarth:
    case SurfaceTexture::FlatRoof:
    case SurfaceTexture::Footpath:
        return kGroundTextureSize;
    case SurfaceTexture::RoofTiles:
    case SurfaceTexture::Facade:
        return kSurfaceTextureSize;
    }
    return kSurfaceTextureSize;
}

std::string_view surfaceTextureName(SurfaceTexture surface) {
    switch (surface) {
    case SurfaceTexture::Asphalt:
        return "asphalt";
    case SurfaceTexture::SidewalkPavers:
        return "sidewalk_pavers";
    case SurfaceTexture::SharedStreetPavers:
        return "shared_street_pavers";
    case SurfaceTexture::Lawn:
        return "lawn";
    case SurfaceTexture::YardGround:
        return "yard_ground";
    case SurfaceTexture::BareEarth:
        return "bare_earth";
    case SurfaceTexture::RoofTiles:
        return "roof_tiles";
    case SurfaceTexture::FlatRoof:
        return "flat_roof";
    case SurfaceTexture::Footpath:
        return "footpath";
    case SurfaceTexture::Facade:
        return "facade";
    }
    return "unknown";
}

ImageRgba makeSurfaceTexture(SurfaceTexture surface, std::uint32_t seed) {
    // Mix the surface into the seed. Then two surfaces made from the same
    // seed do not get the same pattern of random dots.
    Mulberry32 rng{seed ^ (static_cast<std::uint32_t>(surface) * 0x9E3779B9U)};
    switch (surface) {
    case SurfaceTexture::Asphalt:
        return asphalt(rng);
    case SurfaceTexture::SidewalkPavers:
        return sidewalkPavers(rng);
    case SurfaceTexture::SharedStreetPavers:
        return sharedStreetPavers(rng);
    case SurfaceTexture::Lawn:
        return lawn(rng);
    case SurfaceTexture::YardGround:
        return yardGround(rng);
    case SurfaceTexture::BareEarth:
        return bareEarth(rng);
    case SurfaceTexture::RoofTiles:
        return roofTiles(rng);
    case SurfaceTexture::FlatRoof:
        return flatRoof(rng);
    case SurfaceTexture::Footpath:
        return footpath(rng);
    case SurfaceTexture::Facade:
        return facade(rng);
    }
    return asphalt(rng); // not reached: the switch covers every surface
}

} // namespace haganav::core
