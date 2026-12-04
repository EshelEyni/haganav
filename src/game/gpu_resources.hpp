#pragma once

#include <raylib.h>
#include <rlgl.h>

#include <utility>

// Small RAII owners for raylib GPU resources. raylib hands out plain C
// structs that hold GPU ids. A struct like that does not free itself, and a
// copy of it would free the same ids a second time. Each class here owns one
// such struct, frees it in its destructor, and deletes its copy operations.
//
// The classes are small, so they live in this header. A member function
// written inside its class is "inline": every .cpp file that includes the
// header may compile it, and the linker keeps one copy.

namespace haganav::game {

// Owns one raylib render texture: an image on the GPU that we can draw into
// instead of the screen. The grade pass and the minimap bake both use one.
// Copies and moves are deleted, so a RenderTarget stays where it was made.
class RenderTarget {
public:
    RenderTarget() = default;
    ~RenderTarget() { unload(); }

    RenderTarget(const RenderTarget&) = delete;
    RenderTarget& operator=(const RenderTarget&) = delete;
    RenderTarget(RenderTarget&&) = delete;
    RenderTarget& operator=(RenderTarget&&) = delete;

    // Makes the texture `width` x `height` pixels. It only reloads when the
    // size changes, for example after the player resizes the window.
    // Returns false if the GPU could not make it.
    bool resize(int width, int height) {
        if (IsRenderTextureValid(target_) && target_.texture.width == width &&
            target_.texture.height == height) {
            return true;
        }
        unload();
        target_ = LoadRenderTexture(width, height);
        return IsRenderTextureValid(target_);
    }

    [[nodiscard]] const RenderTexture2D& get() const { return target_; }

private:
    void unload() {
        if (target_.id != 0) {
            UnloadRenderTexture(target_);
        }
        target_ = RenderTexture2D{};
    }

    RenderTexture2D target_{};
};

// Owns one raylib texture: an image in GPU memory. It works like
// std::unique_ptr: one owner at a time. Copies are deleted. A move hands the
// texture to the new object and leaves the old one empty (id 0), so only
// one of them ever frees it.
class UniqueTexture {
public:
    UniqueTexture() = default;
    // Takes ownership of `texture`. It may be a failed load (id 0).
    explicit UniqueTexture(Texture2D texture) : texture_(texture) {}
    ~UniqueTexture() { unload(); }

    UniqueTexture(const UniqueTexture&) = delete;
    UniqueTexture& operator=(const UniqueTexture&) = delete;

    // std::exchange puts an empty texture into `other` and returns what was
    // there before. noexcept: a move cannot fail, so containers such as
    // std::vector may move these objects instead of copying them.
    UniqueTexture(UniqueTexture&& other) noexcept
        : texture_(std::exchange(other.texture_, Texture2D{})) {}
    UniqueTexture& operator=(UniqueTexture&& other) noexcept {
        if (this != &other) { // moving into itself must not free the texture
            // Take the new texture first, then free the old one. The other
            // order (unload(), then std::exchange) is correct C++ too, but
            // MSVC 19.52 with /O2 compiled it wrong when `other` was a
            // temporary: texture_ ended up empty, and the texture leaked (#64).
            const Texture2D incoming = std::exchange(other.texture_, Texture2D{});
            unload();
            texture_ = incoming;
        }
        return *this;
    }

    [[nodiscard]] bool valid() const { return IsTextureValid(texture_); }
    [[nodiscard]] const Texture2D& get() const { return texture_; }

private:
    void unload() {
        if (texture_.id != 0) {
            UnloadTexture(texture_);
        }
        texture_ = Texture2D{};
    }

    Texture2D texture_{};
};

// Owns one raylib shader: a small program that the GPU runs for each pixel
// it draws. Copies and moves are deleted, so a UniqueShader stays where it
// was made. Models that use it only borrow it, so it must outlive them.
class UniqueShader {
public:
    // Compiles `fragmentCode`, a pixel shader in GLSL, with raylib's default
    // vertex shader. If it does not compile, valid() is false.
    explicit UniqueShader(const char* fragmentCode) {
        const Shader loaded = LoadShaderFromMemory(nullptr, fragmentCode);
        // When a shader does not compile, raylib hands back its own default
        // shader (or id 0) instead. That one is not ours to keep.
        if (IsShaderValid(loaded) && loaded.id != rlGetShaderIdDefault()) {
            shader_ = loaded;
            return;
        }
        // Frees what the failed load made. raylib never frees its default shader here.
        UnloadShader(loaded);
    }
    ~UniqueShader() {
        if (valid()) {
            UnloadShader(shader_);
        }
    }

    UniqueShader(const UniqueShader&) = delete;
    UniqueShader& operator=(const UniqueShader&) = delete;
    UniqueShader(UniqueShader&&) = delete;
    UniqueShader& operator=(UniqueShader&&) = delete;

    [[nodiscard]] bool valid() const { return shader_.id != 0; }
    [[nodiscard]] const Shader& get() const { return shader_; }

private:
    Shader shader_{}; // id 0 means "no shader"
};

} // namespace haganav::game
