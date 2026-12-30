#include "core/options.hpp"

#include "core/police/wanted.hpp"
#include "core/warmup.hpp"

#include <charconv>
#include <cmath>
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

// Reads a whole string as a whole number from 0 to `most`.
std::optional<int> parseUpTo(std::string_view text, int most) {
    int value = 0;
    const char* first = text.data();
    const char* last = text.data() + text.size();
    // A number too big for an int is an error here too, so it never wraps.
    const auto [end, ec] = std::from_chars(first, last, value);
    if (ec != std::errc{} || end != last || value < 0 || value > most) {
        return std::nullopt;
    }
    return value;
}

// Reads a whole string as a finite number, such as "-156.8" or "70".
std::optional<float> parseNumber(std::string_view text) {
    float value = 0.0F;
    const char* first = text.data();
    const char* last = text.data() + text.size();
    const auto [end, ec] = std::from_chars(first, last, value);
    // from_chars also reads "inf" and "nan". Neither is a place on the map.
    if (ec != std::errc{} || end != last || !std::isfinite(value)) {
        return std::nullopt;
    }
    return value;
}

// Reads "X,Y" as a ground point. There are no spaces, so the shell passes
// it as one argument.
std::optional<Vec2> parsePoint(std::string_view text) {
    const std::size_t comma = text.find(',');
    if (comma == std::string_view::npos) {
        return std::nullopt;
    }
    const auto x = parseNumber(text.substr(0, comma));
    const auto y = parseNumber(text.substr(comma + 1)); // a second comma makes this fail
    if (!x || !y) {
        return std::nullopt;
    }
    return Vec2{*x, *y};
}

} // namespace

ParseResult parseOptions(std::span<const std::string_view> args) {
    Options options;
    bool framesGiven = false;

    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string_view arg = args[i];
        if (arg == "--headless") {
            options.headless = true;
        } else if (arg == "--test-scene") {
            options.testScene = true;
        } else if (arg == "--armed") {
            options.armed = true;
        } else if (arg == "--unarmed") {
            options.unarmed = true;
        } else if (arg == "--map") {
            if (i + 1 >= args.size() || args[i + 1].empty()) {
                return {std::nullopt, "--map needs a file path"};
            }
            ++i;
            options.mapPath = std::string(args[i]);
        } else if (arg == "--screenshot") {
            if (i + 1 >= args.size() || args[i + 1].empty()) {
                return {std::nullopt, "--screenshot needs a file path"};
            }
            ++i;
            options.screenshotPath = std::string(args[i]);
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
        } else if (arg == "--look-at") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--look-at needs a ground point X,Y in meters"};
            }
            ++i;
            const auto point = parsePoint(args[i]);
            if (!point) {
                return {std::nullopt, "--look-at needs a ground point X,Y in meters, such as "
                                      "-156.8,134.7, got '" +
                                          std::string(args[i]) + "'"};
            }
            options.lookAt = point;
        } else if (arg == "--player-at") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--player-at needs a ground point X,Y in meters"};
            }
            ++i;
            const auto point = parsePoint(args[i]);
            if (!point) {
                return {std::nullopt, "--player-at needs a ground point X,Y in meters, such as "
                                      "-156.8,134.7, got '" +
                                          std::string(args[i]) + "'"};
            }
            options.playerAt = point;
        } else if (arg == "--camera-height") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--camera-height needs a number of meters"};
            }
            ++i;
            const auto height = parseNumber(args[i]);
            if (!height || *height <= 0.0F) {
                return {std::nullopt, "--camera-height needs a positive number of meters, got '" +
                                          std::string(args[i]) + "'"};
            }
            options.cameraHeight = height;
        } else if (arg == "--bench") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--bench needs a number of frames"};
            }
            ++i;
            const auto frames = parsePositive(args[i]);
            if (!frames || *frames > static_cast<std::uint64_t>(kMaxBenchFrames)) {
                return {std::nullopt, "--bench needs a whole number from 1 to " +
                                          std::to_string(kMaxBenchFrames) + ", got '" +
                                          std::string(args[i]) + "'"};
            }
            // The check above keeps the value small enough for an int.
            options.benchFrames = static_cast<int>(*frames);
        } else if (arg == "--wanted") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--wanted needs a level"};
            }
            ++i;
            const auto level = parseUpTo(args[i], kMaxLevel);
            if (!level) {
                return {std::nullopt, "--wanted needs a level from 0 to " +
                                          std::to_string(kMaxLevel) + ", got '" +
                                          std::string(args[i]) + "'"};
            }
            options.wantedLevel = *level;
        } else if (arg == "--warmup") {
            if (i + 1 >= args.size()) {
                return {std::nullopt, "--warmup needs a number of steps"};
            }
            ++i;
            const auto steps = parseUpTo(args[i], kMaxWarmupSteps);
            if (!steps) {
                return {std::nullopt, "--warmup needs a whole number from 0 to " +
                                          std::to_string(kMaxWarmupSteps) + ", got '" +
                                          std::string(args[i]) + "'"};
            }
            options.warmupSteps = steps;
        } else {
            return {std::nullopt, "unknown option '" + std::string(arg) + "'"};
        }
    }

    if (options.headless && !options.screenshotPath.empty()) {
        return {std::nullopt, "--screenshot needs a window, so it cannot be used with --headless"};
    }
    if (options.testScene && !options.mapPath.empty()) {
        return {std::nullopt, "--map and --test-scene cannot be used together"};
    }
    if (options.armed && options.unarmed) {
        return {std::nullopt, "--armed and --unarmed cannot be used together"};
    }
    if (framesGiven && !options.headless) {
        return {std::nullopt, "--frames only works with --headless"};
    }
    if (options.benchFrames > 0 && options.screenshotPath.empty()) {
        return {std::nullopt, "--bench only works with --screenshot"};
    }
    if (options.warmupSteps && options.screenshotPath.empty()) {
        return {std::nullopt, "--warmup only works with --screenshot"};
    }
    return {options, {}};
}

bool startsArmed(const Options& options) {
    if (options.armed || options.unarmed) {
        return options.armed;
    }
    const bool normalGame = !options.headless && options.screenshotPath.empty();
    return normalGame && kGameStartsArmed;
}

std::string_view usageText() {
    return "Usage: haganav [--map PATH | --test-scene] [--headless [--frames N]]\n"
           "               [--look-at X,Y] [--camera-height H] [--player-at X,Y]\n"
           "               [--armed | --unarmed] [--wanted N]\n"
           "               [--screenshot PATH [--warmup N] [--bench N]] [--help]\n"
           "\n"
           "  --headless   Run the simulation without a window.\n"
           "  --frames N   Number of 60 Hz simulation frames in headless mode (default 600).\n"
           "  --map PATH   Load this city map file. Without it, the game loads\n"
           "               data/rosh-haayin.json if it can find it.\n"
           "  --test-scene Show the small test scene instead of a city.\n"
           "  --look-at X,Y\n"
           "               Start in free camera over the ground point (X, Y), in map meters.\n"
           "               X points east and Y points north. No spaces around the comma.\n"
           "  --camera-height H\n"
           "               Start the camera H meters above the ground (default 45).\n"
           "               Heights outside the zoom limits (45 to 1500) are clamped.\n"
           "  --player-at X,Y\n"
           "               Start the player at the free spot closest to (X, Y), in map\n"
           "               meters. Without it, a city starts the player on a sidewalk\n"
           "               near its center.\n"
           "  --armed      Start the player with the gun and full ammo (300 shots).\n"
           "               For now, a normal game in a window always starts like this.\n"
           "  --unarmed    Start the player without the gun. They must buy it at a\n"
           "               weapon spot. --headless and --screenshot start like this.\n"
           "  --wanted N   Start with the police searching for the player at level N,\n"
           "               from 0 to 5. The search starts at the player's place.\n"
           "               0 means that nobody is searching, as usual.\n"
           "  --screenshot PATH\n"
           "               Open a hidden window, save one frame as a PNG file, and quit.\n"
           "  --warmup N   With --screenshot: run N simulation steps (0 to 36000) before\n"
           "               the first frame. 60 steps are 1 s of game time. The player\n"
           "               stands still. Prints one line to stderr: the steps, the\n"
           "               wanted level, the active AI cars and people, and the\n"
           "               player's place.\n"
           "  --bench N    With --screenshot: turn vsync off and time N frames before\n"
           "               the shot. Each timed frame waits for the GPU to finish.\n"
           "               Prints one line: BENCH_RESULT, then JSON with the frame\n"
           "               count and the median, p95 and max frame time in ms.\n"
           "  --help       Show this text.\n"
           "\n"
           "Example: a screenshot and frame times at the Jabotinsky / Zayit junction\n"
           "in Rosh HaAyin:\n"
           "  haganav --map data\\rosh-haayin.json --look-at -156.8,134.7"
           " --screenshot shot.png --bench 600\n"
           "\n"
           "Map data (c) OpenStreetMap contributors, ODbL.\n";
}

} // namespace haganav::core
