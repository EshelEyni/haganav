#include "core/options.hpp"

#include <charconv>
#include <system_error>

namespace haganav::core {

namespace {

// Reads a whole string as a positive integer. Returns nothing on any junk.
std::optional<std::uint64_t> parsePositive(std::string_view text) {
    std::uint64_t value = 0;
    const char* first = text.data();
    const char* last = text.data() + text.size();
    const auto [end, ec] = std::from_chars(first, last, value);
    if (ec != std::errc{} || end != last || value == 0) {
        return std::nullopt;
    }
    return value;
}

} // namespace

ParseResult parseOptions(std::span<const std::string_view> args) {
    Options options;
    bool framesGiven = false;

    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string_view arg = args[i];
        if (arg == "--headless") {
            options.headless = true;
        } else if (arg == "--help" || arg == "-h") {
            options.showHelp = true;
        } else if (arg == "--frames") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--frames needs a number"};
            }
            ++i;
            const auto frames = parsePositive(args[i]);
            if (!frames) {
                return {std::nullopt, "--frames needs a positive whole number, got '" +
                                          std::string(args[i]) + "'"};
            }
            options.frames = *frames;
            framesGiven = true;
        } else {
            return {std::nullopt, "unknown option '" + std::string(arg) + "'"};
        }
    }

    if (framesGiven && !options.headless) {
        return {std::nullopt, "--frames only works with --headless"};
    }
    return {options, {}};
}

std::string_view usageText() {
    return "Usage: haganav [--headless [--frames N]] [--help]\n"
           "\n"
           "  --headless   Run the simulation without a window.\n"
           "  --frames N   Number of 60 Hz simulation frames in headless mode (default 600).\n"
           "  --help       Show this text.\n"
           "\n"
           "Map data (c) OpenStreetMap contributors, ODbL.\n";
}

} // namespace haganav::core
