#include "game/street_names.hpp"

#include "core/math.hpp"

#include <raymath.h>

#include <cstddef>
#include <string>
#include <system_error>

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

// The characters the font needs: printable ASCII, the copyright sign, and
// the Hebrew block (letters and the common marks). Loading only these keeps
// the font texture small.
std::vector<int> labelCodepoints() {
    std::vector<int> codepoints;
    for (int c = 0x20; c <= 0x7E; ++c) {
        codepoints.push_back(c);
    }
    codepoints.push_back(0xA9); // ©
    for (int c = 0x05B0; c <= 0x05F4; ++c) {
        codepoints.push_back(c);
    }
    return codepoints;
}

} // namespace

TextFont::TextFont(const std::filesystem::path& file, int pixelSize) {
    std::error_code ec;
    if (!std::filesystem::exists(file, ec)) {
        return;
    }
    std::vector<int> codepoints = labelCodepoints();
    font_ = LoadFontEx(file.string().c_str(), pixelSize, codepoints.data(),
                       static_cast<int>(codepoints.size()));
    // On failure raylib hands back its built-in font. That one has no Hebrew.
    loaded_ = IsFontValid(font_) && font_.texture.id != GetFontDefault().texture.id;
    if (loaded_) {
        // Smooth scaling: labels are drawn a little smaller than the atlas.
        SetTextureFilter(font_.texture, TEXTURE_FILTER_BILINEAR);
    }
}

TextFont::~TextFont() {
    if (loaded_) {
        UnloadFont(font_);
    }
}

std::optional<std::filesystem::path> findLabelFont() {
    const std::filesystem::path name = std::filesystem::path("fonts") / "DejaVuSans.ttf";
    std::error_code ec;
    for (const std::filesystem::path& dir :
         {std::filesystem::path("assets"), std::filesystem::path(HAGANAV_ASSETS_DIR)}) {
        if (std::filesystem::exists(dir / name, ec)) {
            return dir / name;
        }
    }
    return std::nullopt;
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
    constexpr float kSize = 18.0F;
    constexpr float kMargin = 12.0F;
    const auto screenH = static_cast<float>(GetScreenHeight());
    if (font != nullptr && font->valid()) {
        const Vector2 size = MeasureTextEx(font->font(), attribution.c_str(), kSize, 1.0F);
        const Vector2 at{kMargin, screenH - kMargin - size.y};
        DrawRectangleRec(Rectangle{at.x - 6.0F, at.y - 3.0F, size.x + 12.0F, size.y + 6.0F},
                         kLabelBack);
        DrawTextEx(font->font(), attribution.c_str(), at, kSize, 1.0F, kLabelText);
        return;
    }
    // The built-in font is ASCII only.
    DrawText("Map data (c) OpenStreetMap contributors, ODbL", static_cast<int>(kMargin),
             static_cast<int>(screenH - kMargin - kSize), static_cast<int>(kSize), kLabelText);
}

} // namespace haganav::game
