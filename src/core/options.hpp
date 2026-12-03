#pragma once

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
};

// Either valid options, or an error message. Never both.
struct ParseResult {
    std::optional<Options> options;
    std::string error;
};

// Parses the arguments AFTER the program name.
// Supported: --headless, --frames N, --map PATH, --test-scene, --help.
[[nodiscard]] ParseResult parseOptions(std::span<const std::string_view> args);

[[nodiscard]] std::string_view usageText();

} // namespace haganav::core
