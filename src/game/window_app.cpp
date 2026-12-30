#include "game/window_app.hpp"

#include "core/art/phone_mesh.hpp"
#include "core/art/pickup_mesh.hpp"
#include "core/art/shot_mesh.hpp"
#include "core/camera_rig.hpp"
#include "core/car_figures.hpp"
#include "core/fixed_timestep.hpp"
#include "core/frame_stats.hpp"
#include "core/hud/clinic_notice.hpp"
#include "core/hud/minimap.hpp"
#include "core/hud/status_panel.hpp"
#include "core/hud/title_lines.hpp"
#include "core/input.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/wall_colors.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp"
#include "core/player_figure.hpp"
#include "core/text/label_font.hpp"
#include "game/asset_finder.hpp"
#include "game/city_renderer.hpp"
#include "game/grade_pass.hpp"
#include "game/hud.hpp"
#include "game/hud_scale.hpp"
#include "game/street_names.hpp"
#include "game/triangle_drawing.hpp"

#include <raylib.h>
#include <rlgl.h>

#include <array>
#include <cstddef>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace haganav::game {

namespace {

// Haganav's own palette: a warm dusk over pale limestone streets.
constexpr Color kSky{34, 40, 58, 255};
constexpr Color kGround{205, 192, 164, 255};
constexpr Color kWall{120, 104, 86, 255};
constexpr Color kCrate{232, 120, 52, 255};
constexpr Color kOutline{40, 36, 44, 255};
constexpr Color kHudText{240, 232, 214, 255};
constexpr Color kDark{0x14, 0x10, 0x18, 255}; // the dark view at the clinic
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

// Draws the debug text: the frame counter, the title line and the controls hints.
// In a city the street plate holds the top-left corner, so all the lines hug
// the right edge, under the frame counter. They are short lines because
// one long line reached back under the plate (issue #126).
// The cash is in the top-right corner. It stays there in the debug view, and
// all the debug text goes below it.
void drawDebugText(const core::TitleLines& lines, bool withHud) {
    constexpr int kFontSize = 20;
    constexpr int kMargin = 12;   // from the window edge
    constexpr int kLineStep = 24; // from one line's top to the next one's
    constexpr int kFpsStep = 28;  // from the frame counter's top to the title's

    int y = kMargin; // the top of the next line
    // raylib wants a C string, which ends with a zero byte. A string_view does
    // not promise that byte, so the text becomes a std::string first.
    const auto drawLine = [withHud, &y](const std::string& text) {
        const int x =
            withHud ? GetScreenWidth() - MeasureText(text.c_str(), kFontSize) - kMargin : kMargin;
        DrawText(text.c_str(), x, y, kFontSize, kHudText);
        y += kLineStep;
    };
    const int fpsTop = withHud ? static_cast<int>(core::kCashBottom * hudScale()) : kMargin;
    DrawFPS(GetScreenWidth() - 100, fpsTop);
    if (withHud) {
        y = fpsTop + kFpsStep;
    }
    drawLine(lines.title);
    for (const std::string_view hint : lines.hints) {
        drawLine(std::string(hint));
    }
}

// Covers the whole window with the dark of the clinic screen, `amount` of the
// way: 0 leaves it clear, 1 hides all that was drawn before.
void drawDarkness(float amount) {
    if (amount > 0.0F) {
        DrawRectangle(0, 0, GetScreenWidth(), GetScreenHeight(), ColorAlpha(kDark, amount));
    }
}

// The debug view is one mode: the free camera and the debug text (the title
// line, the controls hints and the frame counter) go on and off together. So
// the text has no on/off flag of its own. It asks the world about the free
// camera, and the two can never disagree.
// A screenshot never shows the text, not even with --look-at, which uses the
// free camera. The tick and the frame rate change from run to run, so they
// would make two shots of the same place differ.
bool showDebugText(const core::World& world, bool screenshotMode) {
    return world.freeCamera() && !screenshotMode;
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
    // `vsync` makes each frame wait for the monitor. --bench turns it off,
    // so its frame times show the game's own work, not the monitor's rate.
    WindowGuard(int width, int height, const char* title, bool hidden, bool vsync) {
        // The flags are bits in one number. "|" (bitwise OR) turns on each
        // flag's bit, so several flags travel in one value.
        unsigned int flags = FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE;
        if (vsync) {
            flags |= FLAG_VSYNC_HINT;
        }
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

// The camera for one drawn frame, `alpha` of the way from the previous
// simulation step to the current one.
Camera3D makeCamera(const core::World& world, float alpha) {
    const core::Vec2 focus = core::lerp(world.previousCameraFocus(), world.cameraFocus(), alpha);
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
    return camera;
}

// The ground point the mouse aims at: the one right under the spot at chest
// height that the cursor covers.
std::optional<core::Vec2> aimUnderCursor(const Camera3D& camera) {
    const Ray ray = GetScreenToWorldRay(GetMousePosition(), camera);
    return core::rayGroundHit({ray.position.x, ray.position.y, ray.position.z},
                              {ray.direction.x, ray.direction.y, ray.direction.z},
                              core::kAimHeight);
}

// The aim mark takes the place of the arrow cursor, so only one of the two shows.
void showArrowCursor(bool show) {
    if (show && IsCursorHidden()) {
        ShowCursor();
    } else if (!show && !IsCursorHidden()) {
        HideCursor();
    }
}

// Reads the keyboard and the mouse of one drawn frame into an InputState.
// -1, 0, or +1 on each move axis. The raw keys go to core as they are. Core
// decides how to use them. `camera` is the one the player saw when they moved
// the mouse: the camera of the frame on screen.
core::InputState readControls(const Camera3D& camera) {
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
    input.move.x = axis(KEY_A, KEY_LEFT, KEY_D, KEY_RIGHT);
    input.move.y = axis(KEY_S, KEY_DOWN, KEY_W, KEY_UP);
    input.run = IsKeyDown(KEY_LEFT_SHIFT);
    // The same keys drive a car. Core reads `move` on foot and `drive` in a
    // car, so filling both here is safe.
    const auto pedal = [](int keyA, int keyB) {
        return (IsKeyDown(keyA) || IsKeyDown(keyB)) ? 1.0F : 0.0F;
    };
    input.drive.throttle = pedal(KEY_W, KEY_UP);
    input.drive.brake = pedal(KEY_S, KEY_DOWN);
    input.drive.steer = axis(KEY_A, KEY_LEFT, KEY_D, KEY_RIGHT); // left is -1
    // Space is only the handbrake. Core reads `drive` only in a car, and in
    // the free camera it gives the car no drive input at all. So on foot and
    // in the free camera, Space does nothing.
    input.drive.handbrake = IsKeyDown(KEY_SPACE) ? 1.0F : 0.0F;

    // F fires with no aim point, for players on a trackpad. If both are down,
    // the mouse wins, because it brings its aim point.
    const bool mouseFire = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    input.fire = mouseFire || IsKeyDown(KEY_F);
    if (mouseFire) {
        input.aimPoint = aimUnderCursor(camera);
    }

    // These act once. core::InputBuffer keeps them until the next step.
    input.zoom = GetMouseWheelMove();
    // F3 is the debug view key. It switches the free camera, and the debug
    // text follows the free camera (see showDebugText()).
    input.toggleFreeCamera = IsKeyPressed(KEY_F3);
    input.enterExit = IsKeyPressed(KEY_E);
    input.buy = IsKeyPressed(KEY_B);
    input.buyArmor = IsKeyPressed(KEY_V);
    return input;
}

// Makes the CPU wait until the GPU has drawn everything sent so far.
// The GPU normally runs behind the CPU. A visible window holds the CPU
// back at the buffer swap, but a hidden one may not. Then --bench would
// only time how fast the CPU queues work: about 0.5 ms a frame, with one
// stall of seconds when the driver's queue is full. Reading back one pixel
// forces the wait, because that pixel is only known once all drawing is done.
void waitForGpu() {
    rlDrawRenderBatchActive(); // send raylib's queued shapes and text first
    // raylib allocates the pixel with C's calloc. The unique_ptr frees it
    // with MemFree when it goes out of scope.
    const std::unique_ptr<unsigned char, decltype(&MemFree)> pixel(rlReadScreenPixels(1, 1),
                                                                   &MemFree);
}

// How strongly the player, or the car they drive, shows through a tree
// canopy above them.
constexpr float kHiddenPlayerOpacity = 0.5F;

// Tree canopies write depth, so a canopy hides the player who walks under
// it, as it should (#77). But the player must stay easy to find. So a faint
// copy of the player is drawn first, over everything. The normal player
// drawn next covers this copy wherever the player is in plain view. So the
// faint copy is only seen where something hides the player.
// Call it inside BeginMode3D(), right before drawing the body.
void drawHiddenPlayer(const core::MeshData& body) {
    // raylib collects shapes in a batch and draws them later. Send what is
    // queued first, so the depth test is off for these triangles only.
    rlDrawRenderBatchActive();
    rlDisableDepthTest(); // with the test off, nothing is written to depth either
    drawTriangles(body, kHiddenPlayerOpacity);
    rlDrawRenderBatchActive();
    rlEnableDepthTest();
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

int runWindowed(core::World& world, const core::CityMap* map, const core::CityProps& props,
                const ScreenshotSettings& shot) {
    int framesDrawn = 0;
    const bool screenshotMode = !shot.path.empty();
    const bool benchMode = screenshotMode && shot.benchFrames > 0;
    const WindowGuard window(kWindowWidth, kWindowHeight, "Haganav", screenshotMode, !benchMode);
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
    std::optional<TextFont> cashFont;
    std::optional<StreetNameLayer> streetNames;
    std::optional<Hud> cityHud; // the street plate, the minimap and the status
    if (map != nullptr) {
        city.emplace(*map, props);
        if (const auto fontPath = findAsset("fonts/DejaVuSans.ttf")) {
            constexpr int kFontAtlasSize = 32; // pixels; drawn smaller, so it stays sharp
            font.emplace(*fontPath, kFontAtlasSize, core::labelFontCodepoints());
            // The cash is 44 pixels tall, and 99 on a window 1800 pixels tall.
            constexpr int kCashAtlasSize = 96;
            cashFont.emplace(*fontPath, kCashAtlasSize, core::cashFontCodepoints());
        }
        if (font && font->valid()) {
            streetNames.emplace(*map, *font);
        } else {
            TraceLog(LOG_WARNING, "label font not found: street names are hidden");
        }
        cityHud.emplace(
            *map, world.weaponSpots(),
            HudFonts{.text = font ? &*font : nullptr, .cash = cashFont ? &*cashFont : nullptr});
    }
    // The dust of a shot has the color of the wall it hit.
    const core::WallColors wallColors =
        map != nullptr ? core::WallColors(*map, props) : core::WallColors{};
    // The weapon spots never move. The test scene has none.
    const std::vector<core::WeaponCrate> weaponCrates =
        map != nullptr ? core::placeWeaponCrates(*map, world.weaponSpots())
                       : std::vector<core::WeaponCrate>{};
    core::FixedTimestep timestep;
    // Keeps the parked cars' meshes from one frame to the next.
    core::CarFigureBuilder carFigures;
    // The pedestrians and the officers of one frame, in one mesh. It lives
    // outside the loop, so each frame refills the same memory instead of asking
    // for new.
    core::MeshData pedestrians;
    // Their GPU buffer, with room for the most people ever drawn.
    StreamingMesh pedestrianBuffer(3 * core::kMaxPeopleTriangles);
    // A frame may run no sim step at all. A press waits here for the next one.
    core::InputBuffer inputBuffer;

    // --screenshot: let the first frames settle, then save one frame and quit.
    // --bench times its frames after those warmup frames, so the shot waits.
    constexpr int kScreenshotFrame = 30;
    const int shotFrame = kScreenshotFrame + (benchMode ? shot.benchFrames : 0);
    std::vector<double> frameMs; // --bench: one time per timed frame, in ms
    frameMs.reserve(static_cast<std::size_t>(benchMode ? shot.benchFrames : 0));
    double lastFrameEnd = 0.0; // seconds, from raylib's clock

    while (!WindowShouldClose()) {
        // 1. Input: sample once per rendered frame. No step has run since the
        // last frame was drawn, so this makes the same camera again.
        inputBuffer.addFrame(readControls(makeCamera(world, static_cast<float>(timestep.alpha()))));
        if (IsKeyPressed(KEY_F2)) {
            grade.toggle();
        }

        // 2. Simulation: zero or more fixed 60 Hz steps.
        const int steps = timestep.advance(static_cast<double>(GetFrameTime()));
        for (int i = 0; i < steps; ++i) {
            world.update(inputBuffer.takeStep());
        }

        // 3. Render: interpolate between the last two sim states.
        const auto alpha = static_cast<float>(timestep.alpha());
        const Camera3D camera = makeCamera(world, alpha);

        const core::MeshData figure = core::buildPlayerFigure(world, alpha);
        const core::GroundBox view = groundInView(camera);
        const core::CarFigures& cars = carFigures.build(world, alpha, view);
        // The officers on foot, the walkers and the dead people.
        const std::vector<core::PedestrianPose> people =
            core::pedestriansInView(world, alpha, view);
        core::buildPedestrianFigures(people, pedestrians);
        const core::MeshData shots = core::buildShotMesh(world.shots(), wallColors);
        const core::MeshData phones = core::buildPhoneMesh(core::phonePlaces(world, alpha), view);
        const core::MeshData pickups = core::buildPickupMesh(weaponCrates, world.cashDrops(), view);

        BeginDrawing();
        ClearBackground(kSky);
        if (city) {
            // The city runs its own 3D passes, with its shadow mask. The car
            // shadows go into that mask too. The cars, the pedestrians and
            // the player are drawn after it, so no shadow falls on them.
            // The player and the pedestrians cast no shadow.
            // A tree canopy hides a pedestrian, as it hides a parked car.
            // Only the player and the player's car get a faint copy.
            // The stains lie on the ground, so they go under the shadows.
            city->draw(camera, cars.shadows, core::buildStains(people));
            BeginMode3D(camera);
            drawTriangles(pickups); // no shadow falls on them, so they are easy to spot
            drawTriangles(cars.parked);
            pedestrianBuffer.draw(pedestrians);
            drawTriangles(cars.playerCar);
            drawHiddenPlayer(figure);
            drawTriangles(figure);
            drawTriangles(phones); // a tree canopy hides them, as it hides the callers
            // See-through, so after all that is solid.
            drawTriangles(shots);
            // Last, as it wipes the depth buffer. Where the car is in plain
            // view, the copy lands on the very same faces in the same colors,
            // so it changes nothing there.
            drawFaintCopy(cars.playerCar, kHiddenPlayerOpacity);
            EndMode3D();
        } else {
            // The test scene has no sun shadows.
            BeginMode3D(camera);
            drawWorld(world, alpha);
            drawTriangles(pickups);
            drawTriangles(cars.parked);
            pedestrianBuffer.draw(pedestrians); // empty: the test scene has none
            drawTriangles(cars.playerCar);
            drawTriangles(figure);
            drawTriangles(shots);
            EndMode3D();
        }
        // Grade the world image. Everything drawn after this stays crisp.
        grade.apply();
        if (streetNames) {
            const float distance =
                core::lerp(world.previousCameraDistance(), world.cameraDistance(), alpha);
            streetNames->draw(camera, distance);
        }
        if (cityHud) {
            // The HUD follows the player, not the camera, which trails it.
            const core::Vec2 player =
                core::lerp(world.previousPlayerPosition(), world.playerPosition(), alpha);
            const float facing =
                core::lerpFacing(world.previousPlayerFacing(), world.playerFacing(), alpha);
            cityHud->draw(camera, player, facing);

            const core::PlayerStatus status = core::playerStatus(world);
            // A screenshot shows no aim mark. The mouse can be anywhere, so
            // two shots of the same place would differ.
            const std::optional<Vector2> cursor =
                screenshotMode ? std::nullopt : std::optional<Vector2>(GetMousePosition());
            cityHud->drawStatus(status, cursor);
            showArrowCursor(!(status.aimMark && cursor));
        }

        // The dark covers the HUD too, because the minimap and the street name
        // also jump to the clinic. The notice goes on top of it, and so does
        // the map credit, which must always be visible.
        drawDarkness(core::clinicDarkness(world));
        const std::optional<core::ClinicNotice> notice = core::clinicNotice(world);
        if (cityHud && notice) {
            cityHud->drawClinicNotice(*notice);
        }
        if (map != nullptr) {
            drawAttribution(map->attribution, font ? &*font : nullptr);
        }
        if (showDebugText(world, screenshotMode)) {
            const std::string place = map != nullptr ? map->city.name : std::string("test scene");
            drawDebugText(core::makeTitleLines(place, world.tick()), cityHud.has_value());
        }

        ++framesDrawn;
        if (screenshotMode && framesDrawn == shotFrame) {
            if (benchMode) {
                // raylib logs to stdout too. The fixed word at the start lets
                // agents find this line, as with HEADLESS_RESULT.
                std::cout << "BENCH_RESULT " << core::toJson(core::computeFrameStats(frameMs))
                          << '\n'
                          << std::flush;
            }
            rlDrawRenderBatchActive(); // flush queued 2D drawing before reading pixels
            const Image image = LoadImageFromScreen();
            const bool saved = ExportImage(image, shot.path.c_str());
            UnloadImage(image);
            EndDrawing();
            return saved ? 0 : 1;
        }
        if (benchMode) {
            waitForGpu(); // so the frame time below includes the GPU's work
        }
        EndDrawing();
        if (benchMode) {
            // A frame's time runs from the end of the frame before it to its
            // own end: input, simulation, CPU and GPU drawing, and the buffer
            // swap. The core does the math; this layer only reads the clock.
            const double now = GetTime();
            if (framesDrawn >= kScreenshotFrame) {
                frameMs.push_back((now - lastFrameEnd) * 1000.0);
            }
            lastFrameEnd = now;
        }
    }
    return 0;
}

} // namespace haganav::game
