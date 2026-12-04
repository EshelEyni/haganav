#include "core/headless.hpp"

#include "core/fixed_timestep.hpp"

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
    constexpr std::uint64_t kLegFrames =
        std::uint64_t{2} * kSimHz; // two seconds per side of the square
    InputState input;
    switch ((frame / kLegFrames) % 4) {
    case 0:
        input.move = {1.0F, 0.0F}; // east
        break;
    case 1:
        input.move = {0.0F, 1.0F}; // north
        break;
    case 2:
        input.move = {-1.0F, 0.0F}; // west
        break;
    default:
        input.move = {0.0F, -1.0F}; // south
        break;
    }
    // Walk one lap of the square, then run the next one.
    input.run = (frame / (4 * kLegFrames)) % 2 == 1;
    // Zoom in, then out, once every few seconds.
    constexpr std::uint64_t kZoomPeriod = std::uint64_t{5} * kSimHz;
    if (frame % kZoomPeriod == 0) {
        input.zoom = ((frame / kZoomPeriod) % 2 == 0) ? 2.0F : -2.0F;
    }
    return input;
}

HeadlessReport runHeadless(World& world, std::uint64_t frames, const ExtraCheck& extraCheck) {
    HeadlessReport report;
    report.framesRequested = frames;
    for (std::uint64_t frame = 0; frame < frames; ++frame) {
        world.update(scriptedInput(frame));
        ++report.framesRun;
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
            break;
        }
    }
    if (report.ok && world.tick() != frames) {
        report.ok = false;
        report.violations.emplace_back("tick count does not match frames run");
    }
    report.finalCameraFocus = world.cameraFocus();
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
                       R"("camera":[{},{}],"crate":{},"violations":[{}]}})",
                       report.ok, report.framesRequested, report.framesRun,
                       jsonNumber(report.finalCameraFocus.x), jsonNumber(report.finalCameraFocus.y),
                       crate, violations);
}

} // namespace haganav::core
