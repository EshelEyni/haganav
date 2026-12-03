#include "game/window_app.hpp"

#include "core/camera_rig.hpp"
#include "core/fixed_timestep.hpp"
#include "game/asset_finder.hpp"
#include "game/city_renderer.hpp"
#include "game/grade_pass.hpp"
#include "game/hud.hpp"
#include "game/street_names.hpp"

#include <raylib.h>
#include <rlgl.h>

#include <array>
#include <format>
#include <optional>
#include <string>

namespace haganav::game {

namespace {

// Haganav's own palette: a warm dusk over pale limestone streets.
constexpr Color kSky{34, 40, 58, 255};
constexpr Color kGround{205, 192, 164, 255};
constexpr Color kWall{120, 104, 86, 255};
constexpr Color kCrate{232, 120, 52, 255};
constexpr Color kOutline{40, 36, 44, 255};
constexpr Color kHudText{240, 232, 214, 255};
constexpr std::array<Color, 4> kBuildingPalette{{
    {94, 140, 136, 255},  // weathered teal
    {196, 120, 92, 255},  // terracotta
    {226, 214, 186, 255}, // cream stone
    {136, 150, 108, 255}, // sage
}};

// The art direction sizes the camera view and the HUD for a 1280 x 800 window.
constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 800;

Vector3 toRaylib(core::Vec3 v) {
    return Vector3{v.x, v.y, v.z};
}

// RAII guard for the raylib window. The constructor opens it and the
// destructor closes it, so every way out of runWindowed() closes the window.
class WindowGuard {
public:
    // `hidden` opens the window without showing it and without keyboard
    // focus. --screenshot uses it: agents take many screenshots, and a
    // window that flashes up each time disturbs the person at the computer.
    // The GPU still draws into a hidden window's back buffer, so the grade
    // pass and the screenshot read the same pixels as in a visible window.
    WindowGuard(int width, int height, const char* title, bool hidden) {
        // The flags are bits in one number. "|" (bitwise OR) turns on each
        // flag's bit, so several flags travel in one value.
        unsigned int flags = FLAG_VSYNC_HINT | FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE;
        if (hidden) {
            flags |= FLAG_WINDOW_HIDDEN | FLAG_WINDOW_UNFOCUSED;
        }
        SetConfigFlags(flags);
        InitWindow(width, height, title);
    }
    ~WindowGuard() { CloseWindow(); }

    WindowGuard(const WindowGuard&) = delete;
    WindowGuard& operator=(const WindowGuard&) = delete;
    WindowGuard(WindowGuard&&) = delete;
    WindowGuard& operator=(WindowGuard&&) = delete;
};

// Reads the keyboard into an InputState. -1, 0, or +1 on each axis.
core::InputState readKeyboard() {
    core::InputState input;
    const auto axis = [](int negA, int negB, int posA, int posB) {
        float value = 0.0F;
        if (IsKeyDown(negA) || IsKeyDown(negB)) {
            value -= 1.0F;
        }
        if (IsKeyDown(posA) || IsKeyDown(posB)) {
            value += 1.0F;
        }
        return value;
    };
    input.panX = axis(KEY_A, KEY_LEFT, KEY_D, KEY_RIGHT);
    input.panY = axis(KEY_S, KEY_DOWN, KEY_W, KEY_UP);
    return input;
}

void drawWorld(const core::World& world, float alpha) {
    DrawPlane(Vector3{0.0F, 0.0F, 0.0F},
              Vector2{2.0F * core::kTestAreaHalfSize, 2.0F * core::kTestAreaHalfSize}, kGround);
    DrawGrid(24, 10.0F);

    for (const core::Building& b : world.buildings()) {
        const Vector3 center = toRaylib(core::groundToRender(b.center, b.height / 2.0F));
        const Color color =
            kBuildingPalette.at(static_cast<std::size_t>(b.paletteIndex) % kBuildingPalette.size());
        // Ground size.x is east-west (render x); size.y is north-south (render z).
        DrawCube(center, b.size.x, b.height, b.size.y, color);
        DrawCubeWires(center, b.size.x, b.height, b.size.y, kOutline);
    }

    // Low walls around the test area.
    // Same geometry as the physics walls in core::World.
    constexpr float kWallHeight = 1.5F;
    constexpr float kThick = core::kTestWallThickness;
    constexpr float kEdge = core::kTestAreaHalfSize + (kThick / 2.0F);
    constexpr float kLong = 2.0F * (core::kTestAreaHalfSize + kThick);
    constexpr float kY = kWallHeight / 2.0F;
    DrawCube(Vector3{0.0F, kY, -kEdge}, kLong, kWallHeight, kThick, kWall);
    DrawCube(Vector3{0.0F, kY, kEdge}, kLong, kWallHeight, kThick, kWall);
    DrawCube(Vector3{-kEdge, kY, 0.0F}, kThick, kWallHeight, kLong, kWall);
    DrawCube(Vector3{kEdge, kY, 0.0F}, kThick, kWallHeight, kLong, kWall);

    const std::optional<core::Vec2> cratePosition = world.cratePosition();
    if (!cratePosition) {
        return;
    }
    const core::Vec2 crate = core::lerp(world.previousCratePosition(), *cratePosition, alpha);
    const core::Vec2 half = core::World::crateHalfSize();
    const Vector3 crateCenter = toRaylib(core::groundToRender(crate, half.x));
    DrawCube(crateCenter, 2.0F * half.x, 2.0F * half.x, 2.0F * half.y, kCrate);
    DrawCubeWires(crateCenter, 2.0F * half.x, 2.0F * half.x, 2.0F * half.y, kOutline);
}

} // namespace

int runWindowed(core::World& world, const core::CityMap* map, const std::string& screenshotPath) {
    int framesDrawn = 0;
    const bool screenshotMode = !screenshotPath.empty();
    const WindowGuard window(kWindowWidth, kWindowHeight, "Haganav", screenshotMode);
    // A city is several kilometers wide. Push the far clip plane out so the
    // whole city stays visible. The near plane moves out a little too, which
    // gives the depth buffer more precision for buildings. (The flat road and
    // land use layers do not need it: CityRenderer draws them in order.)
    rlSetClipPlanes(2.0, 12000.0);
    // The color grade needs the GPU, so it is made after the window opens.
    // Declared after the window, it is destroyed before the window closes.
    GradePass grade;
    // Built after the window opens: uploading meshes needs the GPU context.
    std::optional<CityRenderer> city;
    // The label font is declared before the label layer, so it is destroyed
    // after it: C++ destroys local variables in reverse order.
    std::optional<TextFont> font;
    std::optional<StreetNameLayer> streetNames;
    std::optional<Hud> cityHud; // the street plate and the minimap
    if (map != nullptr) {
        city.emplace(*map);
        if (const auto fontPath = findAsset("fonts/DejaVuSans.ttf")) {
            constexpr int kFontAtlasSize = 32; // pixels; drawn smaller, so it stays sharp
            font.emplace(*fontPath, kFontAtlasSize);
        }
        if (font && font->valid()) {
            streetNames.emplace(*map, *font);
        } else {
            TraceLog(LOG_WARNING, "label font not found: street names are hidden");
        }
        cityHud.emplace(*map, font ? &*font : nullptr);
    }
    core::FixedTimestep timestep;
    float pendingZoom = 0.0F;

    while (!WindowShouldClose()) {
        // 1. Input: sample once per rendered frame.
        core::InputState input = readKeyboard();
        pendingZoom += GetMouseWheelMove();
        if (IsKeyPressed(KEY_F2)) {
            grade.toggle();
        }

        // 2. Simulation: zero or more fixed 60 Hz steps.
        const int steps = timestep.advance(static_cast<double>(GetFrameTime()));
        for (int i = 0; i < steps; ++i) {
            input.zoom = pendingZoom; // the wheel is applied once, in the first step
            pendingZoom = 0.0F;
            world.update(input);
        }

        // 3. Render: interpolate between the last two sim states.
        const auto alpha = static_cast<float>(timestep.alpha());
        const core::Vec2 focus =
            core::lerp(world.previousCameraFocus(), world.cameraFocus(), alpha);
        const float distance =
            core::lerp(world.previousCameraDistance(), world.cameraDistance(), alpha);
        const core::CameraPose pose =
            core::computeCameraPose(focus, distance, core::kCameraPitchDegrees);

        Camera3D camera{};
        camera.position = toRaylib(pose.position);
        camera.target = toRaylib(pose.target);
        // The camera looks straight down, so (0, 1, 0) would point along the
        // view. The pose gives an up vector that puts north at the top.
        camera.up = toRaylib(pose.up);
        camera.fovy = core::kCameraFovyDegrees;
        camera.projection = CAMERA_PERSPECTIVE;

        BeginDrawing();
        ClearBackground(kSky);
        if (city) {
            city->draw(camera); // runs its own 3D passes, with the sun shadows
        } else {
            BeginMode3D(camera);
            drawWorld(world, alpha);
            EndMode3D();
        }
        // Grade the world image. Everything drawn after this stays crisp.
        grade.apply();
        if (streetNames) {
            streetNames->draw(camera, distance);
        }
        if (cityHud) {
            cityHud->draw(camera, focus);
        }

        const std::string place = map != nullptr ? map->city.name : std::string("test scene");
        const std::string hud =
            std::format("Haganav - {}   tick {}   WASD pan, wheel zoom", place, world.tick());
        // In a city the street plate holds the top-left corner, so this line
        // moves to the top right, under the frame counter.
        const int hudX = cityHud ? GetScreenWidth() - MeasureText(hud.c_str(), 20) - 12 : 12;
        const int hudY = cityHud ? 40 : 12;
        DrawText(hud.c_str(), hudX, hudY, 20, kHudText);
        if (map != nullptr) {
            drawAttribution(map->attribution, font ? &*font : nullptr);
        }
        DrawFPS(GetScreenWidth() - 100, 12);

        // --screenshot: let the first frames settle, then save this frame and quit.
        constexpr int kScreenshotFrame = 30;
        ++framesDrawn;
        if (screenshotMode && framesDrawn == kScreenshotFrame) {
            rlDrawRenderBatchActive(); // flush queued 2D drawing before reading pixels
            const Image image = LoadImageFromScreen();
            const bool saved = ExportImage(image, screenshotPath.c_str());
            UnloadImage(image);
            EndDrawing();
            return saved ? 0 : 1;
        }
        EndDrawing();
    }
    return 0;
}

} // namespace haganav::game
