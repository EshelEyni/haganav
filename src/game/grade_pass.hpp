#pragma once

#include <raylib.h>

#include <cstdint>

namespace haganav::game {

// Owns one raylib render texture: an image on the GPU that we can draw into
// instead of the screen. RAII: the destructor frees it. RenderTexture2D is a
// plain C struct of GPU ids, so a copy would free the same ids twice.
// Copies and moves are deleted.
class RenderTarget {
public:
    RenderTarget() = default;
    ~RenderTarget();

    RenderTarget(const RenderTarget&) = delete;
    RenderTarget& operator=(const RenderTarget&) = delete;
    RenderTarget(RenderTarget&&) = delete;
    RenderTarget& operator=(RenderTarget&&) = delete;

    // Makes the texture `width` x `height` pixels. It only reloads when the
    // size changes, for example after the player resizes the window.
    // Returns false if the GPU could not make it.
    bool resize(int width, int height);

    [[nodiscard]] const RenderTexture2D& get() const { return target_; }

private:
    void unload();

    RenderTexture2D target_{};
};

// The color grade from docs/art-direction.md: desaturate, tint, film grain
// and vignette. The math lives in core/color_grade.hpp. The GPU runs a copy
// of it in assets/shaders/color_grade.fs.
//
// Use: draw the world to the screen, call apply(), then draw the HUD. The
// HUD comes after the grade, so it stays crisp.
class GradePass {
public:
    // Loads the grade shader. Call it after the window opens: the shader
    // lives on the GPU. If the file is missing or does not compile, it logs
    // a warning and apply() does nothing, so the game runs without the grade.
    GradePass();
    ~GradePass();

    GradePass(const GradePass&) = delete;
    GradePass& operator=(const GradePass&) = delete;
    GradePass(GradePass&&) = delete;
    GradePass& operator=(GradePass&&) = delete;

    // Turns the grade on or off (the F2 key), to compare the two looks.
    void toggle();

    // Grades everything drawn on the screen so far. Call it once per
    // rendered frame. It counts the calls: that count is the render frame
    // number, which seeds the grain. So the grain changes every frame, and
    // a given frame number always gets the same grain.
    void apply();

private:
    Shader shader_{};
    bool loaded_ = false; // the shader compiled; shader_ is ours to free
    bool enabled_ = true; // F2 flips this
    int resolutionLoc_ = -1;
    int frameLoc_ = -1;
    std::uint32_t frame_ = 0; // wraps to 0 after 2^32 frames; that is fine
    RenderTarget target_;
};

} // namespace haganav::game
