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
};

// Either valid options, or an error message. Never both.
struct ParseResult {
    std::optional<Options> options;
    std::string error;
};

// Parses the arguments AFTER the program name.
// Supported: --headless, --frames N, --help.
[[nodiscard]] ParseResult parseOptions(std::span<const std::string_view> args);

[[nodiscard]] std::string_view usageText();

} // namespace haganav::core
