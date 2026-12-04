#include "game/grade_pass.hpp"

#include "core/file_io.hpp"
#include "game/asset_finder.hpp"

#include <rlgl.h>

#include <array>
#include <filesystem>
#include <optional>
#include <string>

namespace haganav::game {

namespace {

// OpenGL's GL_COLOR_BUFFER_BIT: copy only the colors, not the depth.
constexpr int kColorBufferBit = 0x00004000;

} // namespace

GradePass::GradePass() {
    const std::optional<std::filesystem::path> file = findAsset("shaders/color_grade.fs");
    if (!file) {
        TraceLog(LOG_WARNING, "color grade shader not found: the game runs without the grade");
        return;
    }
    // We read the file ourselves, so a folder name in any script works
    // (see file_io.hpp). raylib then gets the code, not the path.
    const std::optional<std::string> code = core::readTextFile(*file);
    if (!code) {
        TraceLog(LOG_WARNING, "color grade shader cannot be read: the game runs without the grade");
        return;
    }
    // nullptr: use raylib's default vertex shader. We only need a pixel shader.
    shader_ = LoadShaderFromMemory(nullptr, code->c_str());
    // When a shader does not compile, raylib hands back its own default
    // shader (or id 0) instead. That one would draw the image ungraded.
    if (!IsShaderValid(shader_) || shader_.id == rlGetShaderIdDefault()) {
        // Frees what the failed load made. raylib never frees its default shader here.
        UnloadShader(shader_);
        shader_ = Shader{};
        TraceLog(LOG_WARNING,
                 "color grade shader did not compile: the game runs without the grade");
        return;
    }
    loaded_ = true;
    resolutionLoc_ = GetShaderLocation(shader_, "resolution");
    frameLoc_ = GetShaderLocation(shader_, "frame");
}

GradePass::~GradePass() {
    if (loaded_) {
        UnloadShader(shader_);
    }
}

void GradePass::toggle() {
    if (!loaded_) {
        TraceLog(LOG_INFO, "color grade: not available");
        return;
    }
    enabled_ = !enabled_;
    TraceLog(LOG_INFO, "color grade: %s", enabled_ ? "on" : "off");
}

void GradePass::apply() {
    // Count every rendered frame, even with the grade off, so the frame
    // number always matches the number of frames drawn.
    const std::uint32_t frame = frame_++;
    if (!loaded_ || !enabled_) {
        return;
    }
    // The size of the screen's image in real pixels.
    const int width = GetRenderWidth();
    const int height = GetRenderHeight();
    // A safety check. If the size is not positive, or the GPU cannot make
    // the texture, this frame is drawn without the grade.
    if (width <= 0 || height <= 0 || !target_.resize(width, height)) {
        return;
    }

    // 1. Copy the world image from the screen into our texture.
    // raylib collects drawing in a batch. Send it to the GPU first, so the
    // screen holds the whole world before we copy it.
    rlDrawRenderBatchActive();
    // The screen uses 4x MSAA: it keeps four color samples per pixel, for
    // smooth edges. This copy ("blit") averages them into one color per
    // pixel. Drawing the world straight into a texture would lose the MSAA,
    // because raylib's render textures have one sample per pixel.
    // OpenGL only does this averaging copy when both sides store colors in
    // the same format, and both rectangles are the same size. The screen and
    // raylib's render textures both use 8 bits each for red, green, blue and
    // alpha. If the formats ever differ, the copy does nothing and OpenGL
    // records an error.
    rlBindFramebuffer(RL_READ_FRAMEBUFFER, 0); // 0 is the screen
    rlBindFramebuffer(RL_DRAW_FRAMEBUFFER, target_.get().id);
    rlBlitFramebuffer(0, 0, width, height, 0, 0, width, height, kColorBufferBit);
    if (!blitChecked_) {
        // rlCheckErrors() logs every OpenGL error so far, such as a failed
        // copy. Asking OpenGL for errors can make the CPU wait for the GPU,
        // so we only check the first copy. The formats never change later.
        rlCheckErrors();
        blitChecked_ = true;
    }
    rlDisableFramebuffer(); // draw to the screen again

    // 2. Draw the texture back over the whole screen, through the shader.
    const std::array<float, 2> resolution{static_cast<float>(width), static_cast<float>(height)};
    SetShaderValue(shader_, resolutionLoc_, resolution.data(), SHADER_UNIFORM_VEC2);
    SetShaderValue(shader_, frameLoc_, &frame, SHADER_UNIFORM_UINT);
    const Texture2D& texture = target_.get().texture;
    // OpenGL stores render textures bottom row first. A negative source
    // height flips the image, so it is the right way up on the screen.
    const Rectangle source{0.0F, 0.0F, static_cast<float>(texture.width),
                           -static_cast<float>(texture.height)};
    const Rectangle dest{0.0F, 0.0F, static_cast<float>(GetScreenWidth()),
                         static_cast<float>(GetScreenHeight())};
    BeginShaderMode(shader_);
    DrawTexturePro(texture, source, dest, Vector2{0.0F, 0.0F}, 0.0F, WHITE);
    EndShaderMode();
}

} // namespace haganav::game
