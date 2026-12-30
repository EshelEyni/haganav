#include "game/hud.hpp"

#include "core/combat/clinic.hpp"
#include "core/text/bidi.hpp"
#include "core/text/label_font.hpp"
#include "game/gpu_resources.hpp"
#include "game/hud_scale.hpp"

#include <rlgl.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::game {

namespace {

// Colors from the "HUD colors" table in docs/art-direction.md. Sizes below
// are pixels on an 800 pixel tall window; hudScale() fits them to the window.
constexpr Color kPanelFill{18, 20, 30, 184};     // rgba(18, 20, 30, 0.72)
constexpr Color kPanelBorder{255, 255, 255, 31}; // rgba(255, 255, 255, 0.12)
constexpr Color kPlateFill{0x24, 0x46, 0x7a, 255};
constexpr Color kPlateBorder{0xf4, 0xf1, 0xea, 255};
constexpr Color kStreetText{255, 255, 255, 255};
constexpr Color kAreaText{0xd8, 0xdb, 0xe6, 255};
constexpr Color kMinimapBack{150, 140, 120, 235}; // rgba(150, 140, 120, 0.92); roads are opaque
constexpr Color kMainRoad{0x3b, 0x3f, 0x47, 255};
constexpr Color kMinorRoad{0x6b, 0x6f, 0x78, 255};
constexpr Color kViewBox{255, 255, 255, 64}; // rgba(255, 255, 255, 0.25)
constexpr Color kRingDark{0x14, 0x10, 0x18, 255};
constexpr Color kRingGold{0xc9, 0xa6, 0x45, 255};
constexpr Color kPlayer{0xc8, 0x64, 0x1c, 255};
constexpr Color kOutline{0x14, 0x10, 0x18, 255};
constexpr Color kNorth{255, 255, 255, 255};
constexpr Color kWeaponSpot{0xe3, 0xb9, 0x4a, 255};
constexpr Color kClinic{255, 255, 255, 255};
constexpr Color kLabelText{0xe8, 0xe8, 0xee, 255};
constexpr Color kCash{0xe3, 0xb9, 0x4a, 255};
constexpr Color kLightSocket{18, 20, 30, 191}; // rgba(18, 20, 30, 0.75)
constexpr Color kLightOff{0x3a, 0x3d, 0x4a, 255};
constexpr Color kBlueLight{0x79, 0xa6, 0xff, 255};
constexpr Color kBlueGlow{0x3b, 0x7b, 0xff, 255};
constexpr Color kRedLight{0xff, 0x6b, 0x6b, 255};
constexpr Color kRedGlow{0xff, 0x3b, 0x3b, 255};
constexpr Color kHealthTop{0x8f, 0xc4, 0x6a, 255};
constexpr Color kHealthBottom{0x4a, 0x8a, 0x3c, 255};
constexpr Color kArmorTop{0x8f, 0xb4, 0xd6, 255};
constexpr Color kArmorBottom{0x3d, 0x63, 0x90, 255};
constexpr Color kEmptyTop{0x2b, 0x2e, 0x3a, 255};
constexpr Color kEmptyBottom{0x22, 0x24, 0x2e, 255};
constexpr Color kNoticeText{255, 255, 255, 255};
constexpr Color kAimMark{0xc8, 0x64, 0x1c, 255};

// The street-name plate (top left).
constexpr float kPanelX = 20.0F;
constexpr float kPanelY = 18.0F;
constexpr float kPanelPadding = 10.0F; // between the panel edge and the blue plate
constexpr float kPanelRadius = 10.0F;
constexpr float kPanelBorderWidth = 1.5F;
constexpr float kPlateMinWidth = 280.0F;
constexpr float kPlateHeight = 38.0F;
constexpr float kPlateRadius = 6.0F;
constexpr float kPlateTextPadding = 18.0F; // room beside a long street name
constexpr float kPlateBorderInset = 3.0F;  // the white line sits this far inside the plate
constexpr float kPlateBorderWidth = 2.0F;
constexpr float kPlateBorderRadius = 4.0F;
constexpr float kAreaBand = 26.0F; // the strip under the plate that holds the area name
constexpr float kStreetFontSize = 24.0F;
constexpr float kAreaFontSize = 14.0F;
constexpr float kTextSpacing = 1.0F;
constexpr int kCornerSegments = 8;

// The minimap (bottom right).
constexpr float kMinimapRadius = 88.0F;
constexpr float kMinimapInset = 108.0F; // from the right and bottom edges to its center
constexpr float kMainRoadWidth = 4.0F;
constexpr float kMinorRoadWidth = 2.2F;
constexpr float kRingDarkWidth = 5.0F;
constexpr float kRingGoldWidth = 2.0F;
constexpr float kNorthFontSize = 14.0F;
constexpr float kNorthDrop = 11.0F;        // from the top of the ring to the middle of the N
constexpr float kNorthOutline = 2.0F;      // dark edge around the N
constexpr float kWeaponSpotSize = 8.0F;    // the side of the square
constexpr float kClinicRadius = 7.0F;      // of the dot
constexpr float kMarkerOutline = 1.5F;     // dark edge around both
constexpr float kClinicFontSize = 14.0F;   // of the letter in the dot
constexpr const char* kClinicLetter = "מ"; // for the Hebrew word for "clinic"
constexpr int kCircleSegments = 72;

// The cash (top right). Its place is in core/hud/status_panel.hpp.
constexpr float kCashStroke = 1.0F;    // makes the thin font heavier
constexpr float kCashOutline = 3.0F;   // what shows of the 6 px line around each letter
constexpr float kCashLetterGap = 3.0F; // so the outlines do not run into the next letter

// The status panel (bottom left) and the lines at a weapon spot. Their places
// are in core/hud/status_panel.hpp.
constexpr float kLabelFontSize = 13.0F;
constexpr float kSegmentRadius = 3.0F;

// A chase light, as in the mockup: a half-round dome on a flat foot, in a dark
// round socket. The box of the socket comes from core/hud/status_panel.hpp.
constexpr float kDomeRadius = 7.0F;
constexpr float kDomeDrop = 2.0F; // the flat side of the dome is this far under the middle
constexpr float kFootWidth = 18.0F;
constexpr float kFootHeight = 4.0F;
constexpr float kGlowRadius = 18.0F; // wider than the socket

// The notice of the clinic screen.
constexpr float kNoticeTitleSize = 24.0F;
constexpr float kNoticeCostSize = 18.0F;
constexpr float kNoticePadding = 18.0F;
constexpr float kNoticeLineGap = 8.0F; // between the two lines
constexpr float kNoticeRise = 50.0F;   // from the window's middle up to the panel

// The aim mark at the cursor.
constexpr float kAimRadius = 9.0F;
constexpr float kAimWidth = 2.0F;
constexpr float kAimEdge = 1.0F; // dark edge on both sides of the ring

// The baked street map. 0.4 pixels per meter is about 1.5 times the detail
// the minimap shows on an 800 pixel tall window, so it stays sharp on bigger
// windows too. A whole city must fit in one texture, so the side is capped.
constexpr float kStreetMapPixelsPerMeter = 0.4F;
constexpr int kStreetMapMaxSize = 4096;
constexpr int kRoadDotSegments = 8; // a dot a few pixels wide needs few corners

Vector2 toVector(core::Vec2 v) {
    return Vector2{v.x, v.y};
}

// raylib sets corner size as "roundness": 0 is square, 1 is fully round on
// the short side. This turns a radius in pixels into a roundness.
float roundness(Rectangle box, float radius) {
    const float shortSide = std::min(box.width, box.height);
    return shortSide > 0.0F ? std::min(1.0F, (2.0F * radius) / shortSide) : 0.0F;
}

void drawRoundedBox(Rectangle box, float radius, Color color) {
    DrawRectangleRounded(box, roundness(box, radius), kCornerSegments, color);
}

// raylib draws an outline inside the box. Growing the box by half the line
// width centers the line on the box edge instead, like the art doc mockup.
void drawRoundedLine(Rectangle box, float radius, float width, Color color) {
    const float half = width / 2.0F;
    const Rectangle outer{box.x - half, box.y - half, box.width + width, box.height + width};
    DrawRectangleRoundedLinesEx(outer, roundness(outer, radius + half), kCornerSegments, width,
                                color);
}

// The bundled font has no bold style. Drawing the text twice, a pixel
// apart, makes every stroke a little thicker.
void drawBoldText(const Font& font, const std::string& text, Vector2 at, float size, Color color) {
    DrawTextEx(font, text.c_str(), at, size, kTextSpacing, color);
    DrawTextEx(font, text.c_str(), Vector2{at.x + (size / kStreetFontSize), at.y}, size,
               kTextSpacing, color);
}

// Text, its size and the space between its letters. All sizes are in pixels.
struct TextStyle {
    float size = 0.0F;
    float spacing = kTextSpacing;
};

// Draws the text `copies` times, each one moved by `radius` in another
// direction. That makes every stroke of the letters thicker by `radius`.
void drawThickText(const Font& font, const char* text, Vector2 at, TextStyle style, float radius,
                   int copies, Color color) {
    const float step = 2.0F * std::numbers::pi_v<float> / static_cast<float>(copies);
    for (int i = 0; i < copies; ++i) {
        const float angle = step * static_cast<float>(i);
        DrawTextEx(font, text,
                   Vector2{at.x + (radius * std::cos(angle)), at.y + (radius * std::sin(angle))},
                   style.size, style.spacing, color);
    }
}

// Text with a dark edge: thick text in the edge color, then the text itself
// on top.
void drawOutlinedText(const Font& font, const char* text, Vector2 at, float size, float edge,
                      Color fill, Color edgeColor) {
    drawThickText(font, text, at, TextStyle{.size = size}, edge, 8, edgeColor);
    DrawTextEx(font, text, at, size, kTextSpacing, fill);
}

// A core::HudBox on the real window.
Rectangle toRectangle(const core::HudBox& box, float scale) {
    return Rectangle{box.x * scale, box.y * scale, box.width * scale, box.height * scale};
}

void drawPanel(Rectangle box, float scale) {
    drawRoundedBox(box, kPanelRadius * scale, kPanelFill);
    drawRoundedLine(box, kPanelRadius * scale, kPanelBorderWidth * scale, kPanelBorder);
}

// A box with round corners whose color runs from `top` down to `bottom`.
// raylib has round boxes and boxes with two colors, but not both in one. So
// this makes a fan of triangles around the middle, with rlgl. Each corner of a
// triangle gets the color for its height, and the GPU blends in between.
void drawGradientBox(Rectangle box, float radius, Color top, Color bottom) {
    constexpr int kSteps = 4; // per round corner
    constexpr float kQuarter = std::numbers::pi_v<float> / 2.0F;
    // The middles of the four round corners, clockwise on screen from the
    // bottom right. The angle grows clockwise too, because screen y grows down.
    const float left = box.x + radius;
    const float right = box.x + box.width - radius;
    const float upper = box.y + radius;
    const float lower = box.y + box.height - radius;
    const std::array<Vector2, 4> middles{
        {{right, lower}, {left, lower}, {left, upper}, {right, upper}}};
    std::array<Vector2, std::size_t{4} * (kSteps + 1)> outline{};
    for (std::size_t i = 0; i < outline.size(); ++i) {
        const std::size_t corner = i / (kSteps + 1);
        const std::size_t step = i % (kSteps + 1);
        const float angle =
            kQuarter * (static_cast<float>(corner) + (static_cast<float>(step) / kSteps));
        outline.at(i) = {middles.at(corner).x + (radius * std::cos(angle)),
                         middles.at(corner).y + (radius * std::sin(angle))};
    }
    const auto vertex = [&](Vector2 at) {
        const Color color = ColorLerp(top, bottom, (at.y - box.y) / box.height);
        rlColor4ub(color.r, color.g, color.b, color.a);
        rlVertex2f(at.x, at.y);
    };
    const Vector2 center{box.x + (box.width / 2.0F), box.y + (box.height / 2.0F)};
    rlBegin(RL_TRIANGLES);
    for (std::size_t i = 0; i < outline.size(); ++i) {
        // Counter-clockwise on screen, or the GPU would skip the triangle.
        vertex(center);
        vertex(outline.at((i + 1) % outline.size()));
        vertex(outline.at(i));
    }
    rlEnd();
}

// Draws the part of the baked street map around `focus`, inside a circle.
// raylib has no call for a textured circle, so this builds one from thin
// triangles with rlgl, raylib's lower drawing layer. Each corner gets a
// texture coordinate: the spot in the street map that lies under it.
void drawStreetCircle(const Texture2D& texture, const core::MinimapImage& image, core::Vec2 focus,
                      Vector2 center, float radius, float pixelsPerMeter) {
    // One corner of a triangle, (dx, dy) screen pixels from the center.
    const auto corner = [&](float dx, float dy) {
        const core::Vec2 ground{focus.x + (dx / pixelsPerMeter), focus.y - (dy / pixelsPerMeter)};
        const core::Vec2 pixel = image.toPixel(ground);
        // Texture coordinates run from 0 to 1 across the image. The street
        // map was drawn as a render texture, and OpenGL stores those upside
        // down. The copy kept that order, so v counts up from the bottom.
        rlTexCoord2f(pixel.x / static_cast<float>(image.width),
                     1.0F - (pixel.y / static_cast<float>(image.height)));
        rlVertex2f(center.x + dx, center.y + dy);
    };
    rlSetTexture(texture.id);
    // rlgl puts textures on quads. Each triangle is a quad whose last corner repeats.
    rlBegin(RL_QUADS);
    // White leaves the colors as they are. The see-through background is
    // already in the street map's pixels.
    rlColor4ub(255, 255, 255, 255);
    const float step = 2.0F * std::numbers::pi_v<float> / static_cast<float>(kCircleSegments);
    for (int i = 0; i < kCircleSegments; ++i) {
        const float a0 = step * static_cast<float>(i);
        const float a1 = step * static_cast<float>(i + 1);
        // The corners go counter-clockwise on screen. raylib skips triangles
        // that face the other way (this is called back-face culling).
        corner(0.0F, 0.0F);
        corner(radius * std::cos(a0), -radius * std::sin(a0));
        corner(radius * std::cos(a1), -radius * std::sin(a1));
        corner(radius * std::cos(a1), -radius * std::sin(a1));
    }
    rlEnd();
    rlSetTexture(0);
}

// The ground the camera sees, as a polygon: where the rays through the four
// screen corners hit the ground. Empty if a corner shows sky.
std::vector<core::Vec2> visibleGround(const Camera3D& camera) {
    const auto w = static_cast<float>(GetScreenWidth());
    const auto h = static_cast<float>(GetScreenHeight());
    // Counter-clockwise as seen on screen: top left, bottom left, bottom right, top right.
    const std::array<Vector2, 4> corners{{{0.0F, 0.0F}, {0.0F, h}, {w, h}, {w, 0.0F}}};
    std::vector<core::Vec2> ground;
    for (const Vector2 corner : corners) {
        const Ray ray = GetScreenToWorldRay(corner, camera);
        const std::optional<core::Vec2> hit =
            core::rayGroundHit({ray.position.x, ray.position.y, ray.position.z},
                               {ray.direction.x, ray.direction.y, ray.direction.z});
        if (!hit) {
            return {};
        }
        ground.push_back(*hit);
    }
    return ground;
}

// The player marker: an arrow that points the way the player faces.
// core::minimapArrow() works out the corners. Its two triangles go
// counter-clockwise on screen.
void drawPlayerArrow(Vector2 center, float facing, float scale) {
    const core::MinimapArrow arrow = core::minimapArrow(facing);
    const auto at = [&](core::Vec2 offset) {
        return Vector2{center.x + (offset.x * scale), center.y + (offset.y * scale)};
    };
    const Vector2 tip = at(arrow.tip);
    const Vector2 left = at(arrow.left);
    const Vector2 notch = at(arrow.notch);
    const Vector2 right = at(arrow.right);
    DrawTriangle(tip, left, notch, kPlayer);
    DrawTriangle(tip, notch, right, kPlayer);
    const float line = 1.5F * scale;
    DrawLineEx(tip, left, line, kOutline);
    DrawLineEx(left, notch, line, kOutline);
    DrawLineEx(notch, right, line, kOutline);
    DrawLineEx(right, tip, line, kOutline);
}

// Draws one road into the street map. raylib draws each thick segment as a
// plain rectangle, which leaves notches at the bends. Round dots fill them.
void drawRoad(const core::Road& road, const core::MinimapImage& image, float width, Color color) {
    for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
        DrawLineEx(toVector(image.toPixel(road.points[i])),
                   toVector(image.toPixel(road.points[i + 1])), width, color);
    }
    for (const core::Vec2& point : road.points) {
        DrawCircleSector(toVector(image.toPixel(point)), width / 2.0F, 0.0F, 360.0F,
                         kRoadDotSegments, color);
    }
}

// Owns a raylib Image (pixels in CPU memory) until the end of the scope.
// RAII: the destructor frees the pixels on every way out. Image is a plain
// C struct with a pointer, so a copy would free the same memory twice.
// Copies and moves are deleted.
class ScopedImage {
public:
    explicit ScopedImage(Image image) : image_(image) {}
    ~ScopedImage() { UnloadImage(image_); } // safe when the load failed: data is null

    ScopedImage(const ScopedImage&) = delete;
    ScopedImage& operator=(const ScopedImage&) = delete;
    ScopedImage(ScopedImage&&) = delete;
    ScopedImage& operator=(ScopedImage&&) = delete;

    [[nodiscard]] const Image& get() const { return image_; }

private:
    Image image_;
};

// Draws every car road of the city into one texture, north up, laid out as
// `image` says. The returned UniqueTexture owns the texture and frees it.
// On failure it is empty (not valid).
//
// It draws into a render texture: a texture you can draw into. That also
// carries a depth buffer as big as itself, which a flat map does not need.
// So the finished pixels are copied into a plain texture. The render
// texture and the copy in CPU memory are scoped objects, so they are freed
// when this function ends, however it ends.
UniqueTexture bakeStreetMap(const core::CityMap& map, const core::MinimapImage& image) {
    RenderTarget target;
    if (!target.resize(image.width, image.height)) {
        TraceLog(LOG_WARNING, "minimap: cannot make a %dx%d texture", image.width, image.height);
        return UniqueTexture{};
    }
    // The art doc gives line widths in screen pixels on an 800 pixel tall
    // window. The street map has more pixels per meter, so lines get wider.
    const float widthScale = image.pixelsPerMeter / (kMinimapRadius / core::kMinimapRadiusMeters);
    BeginTextureMode(target.get());
    // The background is 92% opaque, as the doc asks. ClearBackground writes
    // that alpha straight into the pixels. The roads drawn on top are opaque.
    ClearBackground(kMinimapBack);
    // Thin roads first, so the main roads run on top of them at junctions.
    for (const core::MinimapRoadClass roadClass :
         {core::MinimapRoadClass::Minor, core::MinimapRoadClass::Main}) {
        const bool main = roadClass == core::MinimapRoadClass::Main;
        const float width = (main ? kMainRoadWidth : kMinorRoadWidth) * widthScale;
        for (const core::Road& road : map.roads) {
            if (core::minimapRoadClass(road) == roadClass) {
                drawRoad(road, image, width, main ? kMainRoad : kMinorRoad);
            }
        }
    }
    EndTextureMode();
    const ScopedImage pixels(LoadImageFromTexture(target.get().texture));
    return UniqueTexture(LoadTextureFromImage(pixels.get()));
}

// The segments of a bar. The first `lit` of them run from `top` to `bottom`.
void drawSegments(const core::BarRow& row, std::size_t lit, Color top, Color bottom, float scale) {
    for (std::size_t i = 0; i < row.segments.size(); ++i) {
        const bool on = i < lit;
        drawGradientBox(toRectangle(row.segments.at(i), scale), kSegmentRadius * scale,
                        on ? top : kEmptyTop, on ? bottom : kEmptyBottom);
    }
}

// One chase light in its box. A dim light is a mix of the lit and the unlit
// color, and its glow lets more of the socket through.
void drawChaseLight(const core::HudBox& box, const core::ChaseLight& light, float scale) {
    const Rectangle socket = toRectangle(box, scale);
    const Vector2 middle{socket.x + (socket.width / 2.0F), socket.y + (socket.height / 2.0F)};
    const bool blue = light.color == core::LightColor::Blue;
    DrawCircleV(middle, socket.width / 2.0F, kLightSocket);
    if (light.brightness > 0.0F) {
        const Color glow = blue ? kBlueGlow : kRedGlow;
        DrawCircleGradient(middle, kGlowRadius * scale, Fade(glow, light.brightness),
                           Fade(glow, 0.0F));
    }
    const Color color = ColorLerp(kLightOff, blue ? kBlueLight : kRedLight, light.brightness);
    const float flat = middle.y + (kDomeDrop * scale);
    // raylib's angles grow clockwise on screen. So 180 to 360 is the upper half.
    DrawCircleSector(Vector2{middle.x, flat}, kDomeRadius * scale, 180.0F, 360.0F, kCornerSegments,
                     color);
    DrawRectangleV(Vector2{middle.x - (kFootWidth * scale / 2.0F), flat},
                   Vector2{kFootWidth * scale, kFootHeight * scale}, color);
}

} // namespace

Hud::Hud(const core::CityMap& map, std::span<const core::Vec2> weaponSpots, HudFonts fonts)
    : font_(fonts.text), cashFont_(fonts.cash), streets_(map),
      chaseLabel_(core::toVisualOrder(core::kChaseLabel)),
      healthLabel_(core::toVisualOrder(core::kHealthLabel)),
      armorLabel_(core::toVisualOrder(core::kArmorLabel)),
      ammoLabel_(core::toVisualOrder(core::kAmmoLabel)),
      weaponSpots_(weaponSpots.begin(), weaponSpots.end()),
      image_(core::fitMinimapImage(map, kStreetMapPixelsPerMeter, kStreetMapMaxSize)) {
    streetNames_.reserve(map.roads.size());
    for (const core::Road& road : map.roads) {
        std::string name = core::toVisualOrder(std::string_view(road.nameHe));
        // A name the font cannot draw would show as "?" marks. Keep it empty,
        // so the plate shows the area name there instead.
        if (!core::labelFontCanDraw(name)) {
            name.clear();
        }
        streetNames_.push_back(std::move(name));
    }
    // The Hebrew city name, or the English one if the map has no Hebrew name.
    areaName_ = map.city.nameHe.empty() ? map.city.name
                                        : core::toVisualOrder(std::string_view(map.city.nameHe));

    // A hospital counts as a clinic (see wakeKindOf()), so it gets the same
    // marker. A police station gets none.
    for (const core::MapPlace& place : map.places) {
        if (core::wakeKindOf(place.kind) == core::WakeKind::Clinic) {
            clinics_.push_back(place.point);
        }
    }

    // Bake the street map once. Each frame then only cuts a circle out of it.
    // The move assignment hands the new texture to streetMap_.
    streetMap_ = bakeStreetMap(map, image_);
    if (streetMap_.valid()) {
        // The map is scaled when drawn, so blend between pixels. Clamp: past
        // the edge, repeat the plain background border instead of wrapping.
        SetTextureFilter(streetMap_.get(), TEXTURE_FILTER_BILINEAR);
        SetTextureWrap(streetMap_.get(), TEXTURE_WRAP_CLAMP);
    }
}

void Hud::draw(const Camera3D& camera, core::Vec2 player, float facing) const {
    const float scale = hudScale();
    drawPlate(player, scale);
    drawMinimap(camera, player, facing, scale);
}

void Hud::drawStatus(const core::PlayerStatus& status, std::optional<Vector2> cursor) const {
    const float scale = hudScale();
    drawCash(status.cash, scale);
    const core::StatusPanelLayout layout = core::layoutStatusPanel(core::panelRows(status));
    drawStatusPanel(status, layout, scale);
    if (status.spotLines) {
        drawSpotLines(*status.spotLines, layout.panel, scale);
    }
    if (status.aimMark && cursor) {
        // Last, so nothing hides where the player aims.
        const float middle = kAimRadius * scale;
        const float half = kAimWidth * scale / 2.0F;
        const float edge = half + (kAimEdge * scale);
        DrawRing(*cursor, middle - edge, middle + edge, 0.0F, 360.0F, kCircleSegments, kOutline);
        DrawRing(*cursor, middle - half, middle + half, 0.0F, 360.0F, kCircleSegments, kAimMark);
    }
}

void Hud::drawCash(const std::string& cash, float scale) const {
    if (cashFont_ == nullptr || !cashFont_->valid()) {
        return;
    }
    const Font& font = cashFont_->font();
    const TextStyle style{.size = core::kCashFontSize * scale, .spacing = kCashLetterGap * scale};
    const float width = MeasureTextEx(font, cash.c_str(), style.size, style.spacing).x;
    const Vector2 at{static_cast<float>(GetScreenWidth()) - (core::kCashRight * scale) - width,
                     core::kCashTop * scale};
    const float stroke = kCashStroke * scale;
    drawThickText(font, cash.c_str(), at, style, stroke + (kCashOutline * scale), 16, kOutline);
    drawThickText(font, cash.c_str(), at, style, stroke, 8, kCash);
}

void Hud::drawStatusPanel(const core::PlayerStatus& status, const core::StatusPanelLayout& layout,
                          float scale) const {
    drawPanel(toRectangle(layout.panel, scale), scale);
    if (layout.chase) {
        const std::array<core::ChaseLight, core::kChaseLights> lights = core::chaseLights(status);
        for (std::size_t i = 0; i < lights.size(); ++i) {
            drawChaseLight(layout.chase->lights.at(i), lights.at(i), scale);
        }
    }
    drawSegments(layout.health, status.litSegments, kHealthTop, kHealthBottom, scale);
    if (status.armorSegments && layout.armor) {
        drawSegments(*layout.armor, *status.armorSegments, kArmorTop, kArmorBottom, scale);
    }
    if (font_ == nullptr || !font_->valid()) {
        return;
    }
    const Font& font = font_->font();
    const float size = kLabelFontSize * scale;
    const auto drawLabel = [&](const std::string& text, const core::HudBox& box) {
        drawBoldText(font, text, Vector2{box.x * scale, box.y * scale}, size, kLabelText);
    };
    if (layout.chase) {
        drawLabel(chaseLabel_, layout.chase->label); // over the glow of the lights
    }
    drawLabel(healthLabel_, layout.health.label);
    if (layout.armor) {
        drawLabel(armorLabel_, layout.armor->label);
    }
    if (status.ammo && layout.ammo) {
        drawLabel(ammoLabel_, *layout.ammo);
        const float width = MeasureTextEx(font, status.ammo->c_str(), size, kTextSpacing).x;
        drawBoldText(font, *status.ammo,
                     Vector2{(layout.ammo->right() * scale) - width, layout.ammo->y * scale}, size,
                     kLabelText);
    }
}

void Hud::drawSpotLines(const core::SpotLines& lines, const core::HudBox& statusPanel,
                        float scale) const {
    if (font_ == nullptr || !font_->valid()) {
        return;
    }
    const Font& font = font_->font();
    const float size = core::kSpotLineHeight * scale;
    // placeSpotLines() works in design pixels, so divide by the scale first.
    const auto widthOf = [&](const std::string& text) {
        return MeasureTextEx(font, text.c_str(), size, kTextSpacing).x / scale;
    };
    const float windowWidth = static_cast<float>(GetScreenWidth()) / scale;
    constexpr float kRingReach = kMinimapRadius + (kRingDarkWidth / 2.0F);
    const core::HudBox minimap{.x = windowWidth - kMinimapInset - kRingReach,
                               .y = core::kHudDesignHeight - kMinimapInset - kRingReach,
                               .width = 2.0F * kRingReach,
                               .height = 2.0F * kRingReach};
    const core::SpotLinesLayout layout =
        core::placeSpotLines(windowWidth, {widthOf(lines.weapon), widthOf(lines.armor)},
                             std::array{statusPanel, minimap});
    drawPanel(toRectangle(layout.panel, scale), scale);
    const auto drawLine = [&](const std::string& text, const core::HudBox& box) {
        drawBoldText(font, text, Vector2{box.x * scale, box.y * scale}, size, kLabelText);
    };
    drawLine(lines.weapon, layout.lines[0]);
    drawLine(lines.armor, layout.lines[1]);
}

void Hud::drawClinicNotice(const core::ClinicNotice& notice) const {
    if (font_ == nullptr || !font_->valid()) {
        return;
    }
    const Font& font = font_->font();
    const float scale = hudScale();
    const float padding = kNoticePadding * scale;
    const auto measure = [&font, scale](const std::string& text, float size) {
        return MeasureTextEx(font, text.c_str(), size * scale, kTextSpacing);
    };
    const Vector2 title = measure(notice.title, kNoticeTitleSize);
    // With no cost there is no second line, and the panel is lower.
    const Vector2 cost = notice.cost ? measure(*notice.cost, kNoticeCostSize) : Vector2{};
    const float gap = notice.cost ? kNoticeLineGap * scale : 0.0F;

    const float width = std::max(title.x, cost.x) + (2.0F * padding);
    const float height = title.y + gap + cost.y + (2.0F * padding);
    const float middle = static_cast<float>(GetScreenWidth()) / 2.0F;
    const float bottom = (static_cast<float>(GetScreenHeight()) / 2.0F) - (kNoticeRise * scale);
    const Rectangle box{middle - (width / 2.0F), bottom - height, width, height};
    drawPanel(box, scale);
    drawBoldText(font, notice.title, Vector2{middle - (title.x / 2.0F), box.y + padding},
                 kNoticeTitleSize * scale, kNoticeText);
    if (notice.cost) {
        drawBoldText(font, *notice.cost,
                     Vector2{middle - (cost.x / 2.0F), box.y + padding + title.y + gap},
                     kNoticeCostSize * scale, kCash);
    }
}

void Hud::drawPlate(core::Vec2 player, float scale) const {
    if (font_ == nullptr || !font_->valid()) {
        return;
    }
    const Font& font = font_->font();
    const std::optional<core::NearestStreet> street =
        streets_.nearest(player, core::kStreetNearbyDistance);
    // Away from named streets (in a park or a field) the plate shows the
    // area name alone. So does a street whose name the font cannot draw:
    // the constructor left that name empty.
    const std::string& name = street ? streetNames_[street->road] : areaName_;
    const bool showArea = street && !name.empty();
    const std::string& title = showArea ? name : areaName_;

    const float titleSize = kStreetFontSize * scale;
    const Vector2 titleExtent = MeasureTextEx(font, title.c_str(), titleSize, kTextSpacing);
    const float padding = kPanelPadding * scale;
    // A long street name makes the plate wider, so the name never spills out.
    const float plateWidth =
        std::max(kPlateMinWidth * scale, titleExtent.x + (2.0F * kPlateTextPadding * scale));
    const Rectangle plate{(kPanelX * scale) + padding, (kPanelY * scale) + padding, plateWidth,
                          kPlateHeight * scale};
    const float bottomBand = (showArea ? kAreaBand : kPanelPadding) * scale;
    const Rectangle panel{kPanelX * scale, kPanelY * scale, plate.width + (2.0F * padding),
                          padding + plate.height + bottomBand};

    drawPanel(panel, scale);
    drawRoundedBox(plate, kPlateRadius * scale, kPlateFill);
    const float inset = kPlateBorderInset * scale;
    const Rectangle border{plate.x + inset, plate.y + inset, plate.width - (2.0F * inset),
                           plate.height - (2.0F * inset)};
    drawRoundedLine(border, kPlateBorderRadius * scale, kPlateBorderWidth * scale, kPlateBorder);

    const float centerX = plate.x + (plate.width / 2.0F);
    drawBoldText(font, title,
                 Vector2{centerX - (titleExtent.x / 2.0F),
                         plate.y + ((plate.height - titleExtent.y) / 2.0F)},
                 titleSize, kStreetText);
    if (showArea) {
        const float areaSize = kAreaFontSize * scale;
        const Vector2 areaExtent = MeasureTextEx(font, areaName_.c_str(), areaSize, kTextSpacing);
        const float bandTop = plate.y + plate.height;
        DrawTextEx(font, areaName_.c_str(),
                   Vector2{centerX - (areaExtent.x / 2.0F),
                           bandTop + ((bottomBand - areaExtent.y) / 2.0F)},
                   areaSize, kTextSpacing, kAreaText);
    }
}

void Hud::drawMinimap(const Camera3D& camera, core::Vec2 player, float facing, float scale) const {
    const Vector2 center{static_cast<float>(GetScreenWidth()) - (kMinimapInset * scale),
                         static_cast<float>(GetScreenHeight()) - (kMinimapInset * scale)};
    const float radius = kMinimapRadius * scale;
    const float pixelsPerMeter = radius / core::kMinimapRadiusMeters;

    // 1. The streets around the player, north up.
    if (streetMap_.valid()) {
        drawStreetCircle(streetMap_.get(), image_, player, center, radius, pixelsPerMeter);
    } else {
        DrawCircleV(center, radius, kMinimapBack);
    }

    // 2. The ground that is on screen, cut to the round edge of the minimap.
    // It is off center while the camera trails the player, or in free camera.
    const std::vector<core::Vec2> view = core::clipConvexPolygon(
        visibleGround(camera),
        core::circlePolygon(player, core::kMinimapRadiusMeters, kCircleSegments));
    if (view.size() >= 3) {
        // Ground to minimap: north is up, and the player is in the middle.
        std::vector<Vector2> points;
        points.reserve(view.size());
        for (const core::Vec2& p : view) {
            points.push_back(Vector2{center.x + ((p.x - player.x) * pixelsPerMeter),
                                     center.y - ((p.y - player.y) * pixelsPerMeter)});
        }
        DrawTriangleFan(points.data(), static_cast<int>(points.size()), kViewBox);
    }

    // 3. The ring: a dark line under a gold one, both centered on the edge.
    const float dark = kRingDarkWidth * scale / 2.0F;
    const float gold = kRingGoldWidth * scale / 2.0F;
    DrawRing(center, radius - dark, radius + dark, 0.0F, 360.0F, kCircleSegments, kRingDark);
    DrawRing(center, radius - gold, radius + gold, 0.0F, 360.0F, kCircleSegments, kRingGold);

    // 4. N for north, at the top of the ring.
    const Font& font = (font_ != nullptr && font_->valid()) ? font_->font() : GetFontDefault();
    const float northSize = kNorthFontSize * scale;
    const Vector2 northExtent = MeasureTextEx(font, "N", northSize, kTextSpacing);
    drawOutlinedText(font, "N",
                     Vector2{center.x - (northExtent.x / 2.0F),
                             center.y - radius + (kNorthDrop * scale) - (northExtent.y / 2.0F)},
                     northSize, kNorthOutline * scale, kNorth, kOutline);

    // 5. The markers, over the N: a clinic straight to the north must not hide
    // under it. The player comes last, so the arrow is always whole.
    drawMarkers(center, player, scale);
    drawPlayerArrow(center, facing, scale);
}

void Hud::drawMarkers(Vector2 center, core::Vec2 player, float scale) const {
    const float radius = kMinimapRadius * scale;
    const float edge = kMarkerOutline * scale;
    const auto onScreen = [&](core::Vec2 marker) {
        return Vector2{center.x + (marker.x * radius), center.y + (marker.y * radius)};
    };
    const auto drawSquare = [](Vector2 middle, float side, Color color) {
        DrawRectangleV(Vector2{middle.x - (side / 2.0F), middle.y - (side / 2.0F)},
                       Vector2{side, side}, color);
    };
    for (const core::Vec2 marker : core::minimapMarkers(player, weaponSpots_)) {
        const Vector2 at = onScreen(marker);
        const float side = kWeaponSpotSize * scale;
        drawSquare(at, side + (2.0F * edge), kOutline);
        drawSquare(at, side, kWeaponSpot);
    }
    for (const core::Vec2 marker : core::minimapMarkers(player, clinics_)) {
        const Vector2 at = onScreen(marker);
        DrawCircleV(at, (kClinicRadius * scale) + edge, kOutline);
        DrawCircleV(at, kClinicRadius * scale, kClinic);
        // Only the label font has Hebrew letters. Without it, the dot is plain.
        if (font_ != nullptr && font_->valid()) {
            const float size = kClinicFontSize * scale;
            const Vector2 extent = MeasureTextEx(font_->font(), kClinicLetter, size, kTextSpacing);
            drawBoldText(font_->font(), kClinicLetter,
                         Vector2{at.x - (extent.x / 2.0F), at.y - (extent.y / 2.0F)}, size,
                         kOutline);
        }
    }
}

} // namespace haganav::game
