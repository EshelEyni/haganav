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

// Every surface that gets a texture. Tree canopies come in #46.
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
    Facade,   // plastered walls with windows
};

inline constexpr std::array kAllSurfaceTextures{
    SurfaceTexture::Asphalt,   SurfaceTexture::SidewalkPavers, SurfaceTexture::SharedStreetPavers,
    SurfaceTexture::Lawn,      SurfaceTexture::YardGround,     SurfaceTexture::BareEarth,
    SurfaceTexture::RoofTiles, SurfaceTexture::FlatRoof,       SurfaceTexture::Footpath,
    SurfaceTexture::Facade,
};

// Small textures are squares of this many pixels: 12 m. Roof tiles and
// facades are small. Most roof faces fit in 12 m of slope. A long hip roof
// face can run 20 m or more, so the tiles repeat on it. The repeat has no
// seam, and tiles lie in even rows anyway, so it does not stand out. A facade
// is laid in whole window cells (see below), not in meters.
inline constexpr int kSurfaceTextureSize = 128;

// Textures drawn with world-space ground UVs (groundUv() in
// core/map/city_mesh.hpp) are squares of this many pixels, so one covers
// 48 m. That is the ground, paths, pavers, land use and flat roof slabs.
// Open yards and lawns are wide. At 12 m, their patches formed a grid you
// could see: about 10 x 6 repeats at the 70 m reference view. At 48 m,
// only about 2.5 x 1.5 repeats fit in the view. Each holds hundreds of small
// patches, so the eye finds no pattern (#61).
inline constexpr int kGroundTextureSize = 512;

// The main color of two textures. The GPU can only darken a texture (it
// multiplies it by the vertex color), so each one is painted in the
// lightest color it needs. A building's tint then darkens it to its own
// doc color (see city_mesh.cpp).
inline constexpr Rgba kRoofTileBase{0x97, 0x56, 0x3e, 255};   // the lightest doc tile color
inline constexpr Rgba kFacadeWallBase{0xc0, 0xba, 0xae, 255}; // the lightest doc wall color

// The facade texture is a grid of cells, 4 across and 4 down. One cell is
// one window bay of one floor: its top edge is the ceiling, and its bottom
// edge is the floor. The mesh code lays whole cells on a wall, so a wall
// edge or a floor line never cuts a window in half.
inline constexpr int kFacadeBaysPerTexture = 4;
inline constexpr int kFacadeFloorsPerTexture = 4;
inline constexpr int kFacadeCellSize = kSurfaceTextureSize / kFacadeBaysPerTexture; // pixels
static_assert(kSurfaceTextureSize % kFacadeBaysPerTexture == 0 &&
              kFacadeBaysPerTexture == kFacadeFloorsPerTexture);
inline constexpr float kFacadeBayWidth = 3.4F;    // meters of wall per window bay
inline constexpr float kFacadeFloorHeight = 3.1F; // meters per floor
// Plain wall, in pixels, that every cell keeps on its left and right edges
// and along its bottom edge. Wall pieces with no window (a short wall, the
// parapet) show only these parts.
inline constexpr int kFacadeSideMargin = 9;
inline constexpr int kFacadeFootMargin = 8;

// Texture pixels per meter of ground. The 70 m reference view shows 120 m
// across a 1280-pixel window, so one texture pixel is about one screen pixel
// there. That keeps the grit the same size as in the target image.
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
// eave is toward y = 0 and the ridge toward the bottom of the image. The
// sunlit side of each tile is its low-x side.
[[nodiscard]] ImageRgba makeSurfaceTexture(SurfaceTexture surface, std::uint32_t seed);

} // namespace haganav::core
