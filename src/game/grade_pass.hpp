#pragma once

#include "game/gpu_resources.hpp"

#include <raylib.h>

#include <cstdint>

namespace haganav::game {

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
    bool loaded_ = false;      // the shader compiled; shader_ is ours to free
    bool enabled_ = true;      // F2 flips this
    bool blitChecked_ = false; // the first screen copy was checked for OpenGL errors
    int resolutionLoc_ = -1;
    int frameLoc_ = -1;
    std::uint32_t frame_ = 0; // wraps to 0 after 2^32 frames; that is fine
    RenderTarget target_;
};

} // namespace haganav::game
