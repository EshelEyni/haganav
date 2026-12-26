#include "game/street_names.hpp"

#include "core/file_io.hpp"
#include "core/math.hpp"
#include "core/text/label_font.hpp"
#include "game/hud_scale.hpp"

#include <raymath.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace haganav::game {

namespace {

constexpr float kLabelFontSize = 18.0F;     // pixels on screen
constexpr float kLabelSpacing = 1.0F;       // pixels between letters
constexpr float kLabelPadding = 4.0F;       // pixels around the text
constexpr float kLabelMaxDistance = 800.0F; // meters: farther out, names hide
constexpr float kLabelHeight = 2.0F;        // meters above the road
constexpr std::size_t kMaxLabelsOnScreen = 80;
constexpr float kHudBand = 40.0F; // pixels kept free at the top and bottom

constexpr Color kLabelText{246, 240, 226, 255};
constexpr Color kLabelBack{28, 30, 40, 180};

// The characters as the int list raylib wants. The lists themselves live in
// core (label_font.hpp), so tests can check them without a window.
std::vector<int> toCodepoints(std::span<const char32_t> characters) {
    std::vector<int> codepoints;
    codepoints.reserve(characters.size());
    for (const char32_t c : characters) {
        // Every code point fits in an int, so this cast loses nothing.
        codepoints.push_back(static_cast<int>(c));
    }
    return codepoints;
}

} // namespace

TextFont::TextFont(const std::filesystem::path& file, int pixelSize,
                   std::span<const char32_t> characters) {
    // We read the file ourselves and give raylib only the bytes. raylib
    // would open the file with a narrow path, which breaks in a folder
    // whose name has letters outside the system code page (see file_io.hpp).
    const std::optional<std::vector<unsigned char>> bytes = core::readFileBytes(file);
    if (!bytes) {
        return;
    }
    // raylib picks the font parser from the file type, such as ".ttf".
    const std::string fileType = core::pathToUtf8(file.extension());
    const std::vector<int> codepoints = toCodepoints(characters);
    // raylib copies what it needs, so the bytes may be freed after this call.
    font_ = LoadFontFromMemory(fileType.c_str(), bytes->data(), static_cast<int>(bytes->size()),
                               pixelSize, codepoints.data(), static_cast<int>(codepoints.size()));
    // On failure raylib hands back its built-in font. That one has no Hebrew.
    loaded_ = IsFontValid(font_) && font_.texture.id != GetFontDefault().texture.id;
    if (loaded_) {
        // Smooth scaling. Text is drawn smaller than the atlas: labels a
        // little, the map credit about a third. Mipmaps are smaller copies of
        // the atlas, made in advance. The GPU reads the copy nearest in size,
        // so small text stays smooth instead of grainy.
        GenTextureMipmaps(&font_.texture);
        SetTextureFilter(font_.texture, TEXTURE_FILTER_TRILINEAR);
    }
}

TextFont::~TextFont() {
    if (loaded_) {
        UnloadFont(font_);
    }
}

StreetNameLayer::StreetNameLayer(const core::CityMap& map, const TextFont& font)
    : font_(&font), labels_(core::buildStreetLabels(map)) {
    sizes_.reserve(labels_.size());
    for (const core::StreetLabel& label : labels_) {
        sizes_.push_back(
            MeasureTextEx(font.font(), label.visualText.c_str(), kLabelFontSize, kLabelSpacing));
    }
}

void StreetNameLayer::draw(const Camera3D& camera, float cameraDistance) const {
    if (!font_->valid() || cameraDistance > kLabelMaxDistance) {
        return;
    }
    const Vector3 forward = Vector3Normalize(Vector3Subtract(camera.target, camera.position));
    const auto screenW = static_cast<float>(GetScreenWidth());
    const auto screenH = static_cast<float>(GetScreenHeight());

    // Labels come most important first. A label that would overlap one
    // already drawn this frame is skipped, so text never piles up.
    std::vector<Rectangle> drawn;
    for (std::size_t i = 0; i < labels_.size() && drawn.size() < kMaxLabelsOnScreen; ++i) {
        const core::Vec3 ground = core::groundToRender(labels_[i].position, kLabelHeight);
        const Vector3 world{ground.x, ground.y, ground.z};
        // Points behind the camera project to nonsense screen positions.
        if (Vector3DotProduct(Vector3Subtract(world, camera.position), forward) <= 0.0F) {
            continue;
        }
        const Vector2 center = GetWorldToScreen(world, camera);
        const Vector2 size = sizes_[i];
        const Rectangle box{center.x - (size.x / 2.0F) - kLabelPadding,
                            center.y - (size.y / 2.0F) - kLabelPadding,
                            size.x + (2.0F * kLabelPadding), size.y + (2.0F * kLabelPadding)};
        // Keep clear of the HUD line at the top and the credit at the bottom.
        if (box.x < 0.0F || box.y < kHudBand || box.x + box.width > screenW ||
            box.y + box.height > screenH - kHudBand) {
            continue;
        }
        bool overlaps = false;
        for (const Rectangle& other : drawn) {
            if (CheckCollisionRecs(box, other)) {
                overlaps = true;
                break;
            }
        }
        if (overlaps) {
            continue;
        }
        drawn.push_back(box);
        DrawRectangleRounded(box, 0.4F, 6, kLabelBack);
        DrawTextEx(font_->font(), labels_[i].visualText.c_str(),
                   Vector2{box.x + kLabelPadding, box.y + kLabelPadding}, kLabelFontSize,
                   kLabelSpacing, kLabelText);
    }
}

void drawAttribution(const std::string& fromMap, const TextFont* font) {
    // The map file carries the credit text. Fall back to the standard line
    // if it is missing, so the credit is always on screen.
    const std::string attribution =
        fromMap.empty() ? std::string("Map data © OpenStreetMap contributors, ODbL") : fromMap;
    // The art doc's HUD: 12 px text on an 800 pixel tall window, centered at
    // the bottom. Like the rest of the HUD, it scales with the window height.
    constexpr Color kCreditText{255, 255, 255, 191}; // rgba(255, 255, 255, 0.75)
    // A thin dark edge keeps the light text readable on light ground. It is
    // the text drawn dark, one pixel off in four directions, under the text.
    constexpr Color kCreditEdge{20, 16, 24, 150};
    constexpr std::array<Vector2, 4> kEdgeOffsets{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
    const auto screenW = static_cast<float>(GetScreenWidth());
    const auto screenH = static_cast<float>(GetScreenHeight());
    const float scale = hudScale();
    const float size = 12.0F * scale;
    const float bottom = 7.0F * scale; // from the window bottom to the text box
    if (font != nullptr && font->valid()) {
        const Vector2 extent = MeasureTextEx(font->font(), attribution.c_str(), size, 1.0F);
        const Vector2 at{(screenW - extent.x) / 2.0F, screenH - bottom - extent.y};
        for (const Vector2 offset : kEdgeOffsets) {
            DrawTextEx(font->font(), attribution.c_str(), Vector2{at.x + offset.x, at.y + offset.y},
                       size, 1.0F, kCreditEdge);
        }
        DrawTextEx(font->font(), attribution.c_str(), at, size, 1.0F, kCreditText);
        return;
    }
    // The built-in font is ASCII only, and too blurry below 10 px.
    const char* ascii = "Map data (c) OpenStreetMap contributors, ODbL";
    const int pixels = std::max(10, static_cast<int>(size));
    const int x = (static_cast<int>(screenW) - MeasureText(ascii, pixels)) / 2;
    const int y = static_cast<int>(screenH - bottom) - pixels;
    for (const Vector2 offset : kEdgeOffsets) {
        DrawText(ascii, x + static_cast<int>(offset.x), y + static_cast<int>(offset.y), pixels,
                 kCreditEdge);
    }
    DrawText(ascii, x, y, pixels, kCreditText);
}

} // namespace haganav::game
