#pragma once

#include "core/math.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace haganav::core {

// What the player (or an agent) asked for on the command line.
struct Options {
    bool headless = false;
    std::uint64_t frames = 600; // only used in headless mode
    bool showHelp = false;
    std::string mapPath;        // --map PATH; empty means "use the default map"
    bool testScene = false;     // --test-scene: ignore maps, show the milestone 1 scene
    std::string screenshotPath; // --screenshot PATH: hidden window, save one frame as PNG, quit

    // Where the camera starts. Empty means the usual start.
    std::optional<Vec2> lookAt;        // --look-at X,Y: ground point in map meters
    std::optional<float> cameraHeight; // --camera-height H: meters above the ground
    int benchFrames = 0; // --bench N: time N frames before the screenshot; 0 means no timing

    // Where the player starts. Empty means the usual start.
    std::optional<Vec2> playerAt; // --player-at X,Y: ground point in map meters
    bool armed = false;           // --armed: the player starts with the gun and full ammo
    bool unarmed = false;         // --unarmed: the player starts without the gun
    int wantedLevel = 0;          // --wanted N: the game starts with a search at this level

    // --warmup N: steps to run before the first frame of a screenshot. Empty
    // means that the option was not given. With 0 steps, the game still prints
    // the line about the warmup.
    std::optional<int> warmupSteps;
};

// For now, a normal game in a window starts with the gun and full ammo, so
// that everything is easy to try. Set this to false and the player has to
// buy the gun again (#459).
inline constexpr bool kGameStartsArmed = true;

// Whether the player starts with the gun and full ammo. --armed and --unarmed
// decide it. Without them, only a normal game in a window follows
// kGameStartsArmed. Headless runs and screenshots start without the gun, so
// that their results stay comparable with older ones.
[[nodiscard]] bool startsArmed(const Options& options);

// --bench draws at most this many timed frames. The cap stops a typo such
// as 1000000000 from running for hours, and it keeps the count in an int.
inline constexpr int kMaxBenchFrames = 100000;

// Either valid options, or an error message. Never both.
struct ParseResult {
    std::optional<Options> options;
    std::string error;
};

// Parses the arguments AFTER the program name.
// Supported: --headless, --frames N, --map PATH, --test-scene, --screenshot PATH,
// --look-at X,Y, --camera-height H, --bench N, --player-at X,Y, --armed,
// --unarmed, --wanted N, --warmup N, --help.
[[nodiscard]] ParseResult parseOptions(std::span<const std::string_view> args);

[[nodiscard]] std::string_view usageText();

} // namespace haganav::core
