#include "core/headless.hpp"

#include "core/fixed_timestep.hpp"
#include "core/player.hpp"

#include <array>
#include <cmath>
#include <format>
#include <string_view>

namespace haganav::core {

namespace {

// Escapes text for a JSON string. Our messages are plain ASCII, but quotes
// and backslashes must still be escaped.
std::string jsonEscape(std::string_view text) {
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
        }
        out.push_back(c);
    }
    return out;
}

// JSON has no NaN or infinity. A broken position is written as null.
std::string jsonNumber(float value) {
    return std::isfinite(value) ? std::format("{:.3f}", value) : std::string("null");
}

} // namespace

InputState scriptedInput(std::uint64_t frame) {
    constexpr std::uint64_t kLegFrames = std::uint64_t{2} * kSimHz; // one side of the square
    constexpr std::uint64_t kSquareFrames = 4 * kLegFrames;
    constexpr std::uint64_t kPushFrames = std::uint64_t{3} * kSimHz; // each way of the push
    static_assert((2 * kSquareFrames) + (2 * kPushFrames) == kScriptCycleFrames,
                  "the parts of the script must fill one cycle exactly");
    // The four sides of the square, in order.
    constexpr std::array<Vec2, 4> kSquare{{
        {1.0F, 0.0F},  // east
        {0.0F, 1.0F},  // north
        {-1.0F, 0.0F}, // west
        {0.0F, -1.0F}, // south
    }};

    InputState input;
    const std::uint64_t t = frame % kScriptCycleFrames; // the frame within this cycle
    if (t < 2 * kSquareFrames) {
        // The first square walks. The second one runs.
        input.move = kSquare.at((t / kLegFrames) % 4);
        input.run = t >= kSquareFrames;
    } else {
        // The push: run out one way, then come back. Each cycle pushes a
        // different way: north, west, south, then east. From most places,
        // at least one of them reaches a wall.
        const std::uint64_t way = ((frame / kScriptCycleFrames) + 1) % 4;
        const bool out = t - (2 * kSquareFrames) < kPushFrames;
        input.move = kSquare.at(out ? way : (way + 2) % 4); // + 2 is the opposite way
        input.run = true;
    }
    // Zoom in, then out, once every few seconds.
    constexpr std::uint64_t kZoomPeriod = std::uint64_t{5} * kSimHz;
    if (frame % kZoomPeriod == 0) {
        input.zoom = ((frame / kZoomPeriod) % 2 == 0) ? 2.0F : -2.0F;
    }
    return input;
}

HeadlessReport runHeadless(World& world, std::uint64_t frames, const ExtraCheck& extraCheck,
                           bool requireWallContact) {
    HeadlessReport report;
    report.framesRequested = frames;
    // Check the start before any step. The first step could push a player
    // out of a solid it started in, and then no later check would see it.
    for (const std::string& message : world.checkInvariants()) {
        report.violations.push_back(std::format("before frame 0: {}", message));
    }
    report.ok = report.violations.empty();
    // The loop runs only while all is well. So it stops after the first
    // broken frame, and never starts when the start itself is broken.
    for (std::uint64_t frame = 0; report.ok && frame < frames; ++frame) {
        world.update(scriptedInput(frame));
        ++report.framesRun;
        // In a car, the player's position is the car's center, so this test
        // would not mean "the player touches a wall".
        if (!world.playerCar() &&
            world.touchesSolid(world.playerPosition(), kPlayerRadius + kWallContactMargin)) {
            ++report.wallContactFrames;
        }
        auto broken = world.checkInvariants();
        // An empty std::function is "false", so this only runs when a check was given.
        if (extraCheck) {
            auto extra = extraCheck(world, frame);
            broken.insert(broken.end(), extra.begin(), extra.end());
        }
        if (!broken.empty()) {
            report.ok = false;
            for (auto& message : broken) {
                report.violations.push_back(std::format("frame {}: {}", frame, message));
            }
        }
    }
    if (report.ok && world.tick() != frames) {
        report.ok = false;
        report.violations.emplace_back("tick count does not match frames run");
    }
    // From the default start, the first script cycle reaches a wall. A full
    // cycle with no contact means "not inside a solid" was never really
    // tested, so the run fails.
    if (requireWallContact && report.ok && report.framesRun >= kScriptCycleFrames &&
        report.wallContactFrames == 0) {
        report.ok = false;
        report.violations.emplace_back("the player never touched a solid in a full script cycle");
    }
    report.finalCameraFocus = world.cameraFocus();
    report.finalPlayerPosition = world.playerPosition();
    report.finalCratePosition = world.cratePosition();
    return report;
}

std::string toJson(const HeadlessReport& report) {
    std::string violations;
    for (const auto& v : report.violations) {
        if (!violations.empty()) {
            violations += ",";
        }
        violations += "\"" + jsonEscape(v) + "\"";
    }
    const std::string crate = report.finalCratePosition
                                  ? std::format("[{},{}]", jsonNumber(report.finalCratePosition->x),
                                                jsonNumber(report.finalCratePosition->y))
                                  : std::string("null");
    return std::format(R"({{"ok":{},"frames_requested":{},"frames_run":{},)"
                       R"("wall_contact_frames":{},)"
                       R"("camera":[{},{}],"player":[{},{}],"crate":{},"violations":[{}]}})",
                       report.ok, report.framesRequested, report.framesRun,
                       report.wallContactFrames, jsonNumber(report.finalCameraFocus.x),
                       jsonNumber(report.finalCameraFocus.y),
                       jsonNumber(report.finalPlayerPosition.x),
                       jsonNumber(report.finalPlayerPosition.y), crate, violations);
}

} // namespace haganav::core
