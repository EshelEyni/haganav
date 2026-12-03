#pragma once

// Ground, path and roof textures, painted by code from a seed.
// Colors and rules come from docs/art-direction.md ("Palette", "muted, not
// candy", "grit everywhere"). Because code makes them, they are our own art
// and need no license.

#include "core/art/image.hpp"

#include <array>
#include <cstdint>
#include <string_view>

namespace haganav::core {

// Every surface that gets a texture. Walls and windows come in #44, tree
// canopies in #46.
enum class SurfaceTexture : std::uint8_t {
    Asphalt,
    SidewalkPavers,
    SharedStreetPavers,
    Lawn,       // sun-dried lawn
    YardGround, // dusty yard ground
    BareEarth,
    RoofTiles,
    FlatRoof, // flat-roof concrete
    Footpath, // packed earth and fine gravel on dirt paths and tracks
};

inline constexpr std::array kAllSurfaceTextures{
    SurfaceTexture::Asphalt,   SurfaceTexture::SidewalkPavers, SurfaceTexture::SharedStreetPavers,
    SurfaceTexture::Lawn,      SurfaceTexture::YardGround,     SurfaceTexture::BareEarth,
    SurfaceTexture::RoofTiles, SurfaceTexture::FlatRoof,       SurfaceTexture::Footpath,
};

// Small textures are squares of this many pixels: 12 m. Roof tiles are one.
// A roof face is smaller than that, so it never shows a repeat.
inline constexpr int kSurfaceTextureSize = 128;

// Textures drawn with world-space ground UVs (groundUv() in
// core/map/city_mesh.hpp) are squares of this many pixels, so one covers
// 48 m. That is the ground, paths, pavers, land use and flat roof slabs.
// Open yards and lawns are wide. At 12 m, their patches formed a grid you
// could see: about 10 x 6 repeats at the default view. At 48 m, only about
// 2.5 x 1.5 repeats fit in the view. Each holds hundreds of small patches,
// so the eye finds no pattern (#61).
inline constexpr int kGroundTextureSize = 512;

// Texture pixels per meter of ground. The default view shows 120 m across a
// 1280-pixel window, so one texture pixel is about one screen pixel there.
// That keeps the grit the same size as in the target image.
inline constexpr float kTexelsPerMeter = 1280.0F / 120.0F;

// The width (and height) in pixels of the texture for `surface`:
// kGroundTextureSize for textures drawn with groundUv(), else
// kSurfaceTextureSize.
[[nodiscard]] int surfaceTextureSize(SurfaceTexture surface);

// A short snake_case name, for debug output and file names.
[[nodiscard]] std::string_view surfaceTextureName(SurfaceTexture surface);

// Paint the texture for `surface`. The same surface and seed always give the
// same pixels. Copies placed side by side show no seam.
//
// Roof tiles: tile columns run along y, down the slope. Each tile row ends in
// a thin shadow line where the row below it in the image overlaps it. So the
// eave is toward y = 0 and the ridge toward the bottom of the image.
[[nodiscard]] ImageRgba makeSurfaceTexture(SurfaceTexture surface, std::uint32_t seed);

} // namespace haganav::core
