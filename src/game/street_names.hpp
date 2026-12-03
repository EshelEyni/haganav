#pragma once

#include "core/map/city_map.hpp"
#include "core/map/street_labels.hpp"

#include <raylib.h>

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace haganav::game {

// Owns one raylib font that can draw Hebrew. RAII: the constructor loads it
// into GPU memory and the destructor frees it. A raylib Font is a plain C
// struct, so copying it would free the same texture twice. Copies are deleted.
class TextFont {
public:
    // Loads the font file at `pixelSize`. Check valid() afterwards: if the
    // file is missing or broken, the font is not usable.
    TextFont(const std::filesystem::path& file, int pixelSize);
    ~TextFont();

    TextFont(const TextFont&) = delete;
    TextFont& operator=(const TextFont&) = delete;
    TextFont(TextFont&&) = delete;
    TextFont& operator=(TextFont&&) = delete;

    [[nodiscard]] bool valid() const { return loaded_; }
    [[nodiscard]] const Font& font() const { return font_; }

private:
    Font font_{};
    bool loaded_ = false;
};

// Finds the bundled label font: first under ./assets, then in the repo's
// assets folder (known at build time).
[[nodiscard]] std::optional<std::filesystem::path> findLabelFont();

// Draws Hebrew street names over the 3D city. The label places come from
// core::buildStreetLabels. Text sizes are measured once, here, not per frame.
class StreetNameLayer {
public:
    // `font` is not owned. It must outlive this layer.
    StreetNameLayer(const core::CityMap& map, const TextFont& font);

    // Draws in 2D, after EndMode3D. Labels hide when the camera is far away,
    // or when they would cover a more important label.
    void draw(const Camera3D& camera, float cameraDistance) const;

private:
    const TextFont* font_; // non-owning
    std::vector<core::StreetLabel> labels_;
    std::vector<Vector2> sizes_; // text size in pixels, one per label
};

// Draws the OpenStreetMap credit at the bottom center of the screen.
// `font` may be null: then raylib's built-in font is used, which has no
// "©" sign, so the sign is spelled "(c)". `fromMap` is the credit text from
// the map file; when it is empty, the standard OSM line is shown.
void drawAttribution(const std::string& fromMap, const TextFont* font);

} // namespace haganav::game
