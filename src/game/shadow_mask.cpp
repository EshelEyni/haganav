#include "game/shadow_mask.hpp"

#include "core/map/sun_shadow.hpp"

#include <functional>

namespace haganav::game {

namespace {

Color toRaylib(core::Rgba c) {
    return Color{c.r, c.g, c.b, c.a};
}

} // namespace

void ShadowMask::render(const Camera3D& camera, const std::function<void()>& drawShapes) {
    ready_ = false;
    const int width = GetRenderWidth();
    const int height = GetRenderHeight();
    // raylib's render textures keep one color per pixel. So the mask gets no
    // MSAA, the extra color samples that make the screen's edges smooth.
    // Instead, the mask is drawn at twice the screen's width and height.
    // blend() shrinks it back with bilinear filtering. A screen pixel's center
    // then falls right between 2 x 2 mask pixels, so the GPU averages those
    // four. The shadow edges come out about as smooth as with 4x MSAA. A very
    // large window gets a 1x mask, to save GPU memory (see shadowMaskScale).
    const int scale = core::shadowMaskScale(width, height);
    // A safety check. If the size is not positive, or the GPU cannot make
    // the texture, this frame is drawn without shadows.
    if (width <= 0 || height <= 0 || !target_.resize(width * scale, height * scale)) {
        return;
    }
    const RenderTexture2D& mask = target_.get();
    // A new texture starts with the "point" filter, which does no averaging.
    // Setting the filter every frame costs next to nothing, and it also
    // covers the new texture made after a window resize.
    SetTextureFilter(mask.texture, TEXTURE_FILTER_BILINEAR);

    BeginTextureMode(mask);
    // Clear to see-through white. The mask's alpha is the coverage, and its
    // color is white everywhere, even where there is no shadow. So when the
    // filter averages an edge, only the alpha drops. With black, the color
    // would drop too, and the shadow color would be darkened twice there.
    ClearBackground(Color{255, 255, 255, 0});
    BeginMode3D(camera);
    // Add, do not mix. Canopy shadows have soft, partly see-through edges.
    // A normal alpha blend would mix such an edge over a full shadow and
    // lower its coverage, which leaves a light seam. Adding only ever raises
    // coverage, and the GPU stops it at 1, so overlaps still never get darker.
    BeginBlendMode(BLEND_ADD_COLORS);
    // The GPU still skips back faces here. That is fine: core makes every
    // shadow triangle face up, toward this camera, and the tests check it.
    drawShapes();
    EndBlendMode();
    EndMode3D();
    EndTextureMode();
    ready_ = true;
}

void ShadowMask::blend() const {
    if (!ready_) {
        return;
    }
    const Texture2D& texture = target_.get().texture;
    // OpenGL stores render textures bottom row first. A negative source
    // height flips the image, so it is the right way up on the screen.
    const Rectangle source{0.0F, 0.0F, static_cast<float>(texture.width),
                           -static_cast<float>(texture.height)};
    const Rectangle dest{0.0F, 0.0F, static_cast<float>(GetScreenWidth()),
                         static_cast<float>(GetScreenHeight())};
    // The tint turns the white mask into the shadow color, and its alpha
    // into 0.52 times the coverage. raylib's normal alpha blend then mixes
    // that over the ground, once per pixel.
    DrawTexturePro(texture, source, dest, Vector2{0.0F, 0.0F}, 0.0F, toRaylib(core::kShadowColor));
}

} // namespace haganav::game
