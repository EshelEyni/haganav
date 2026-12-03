#include "core/headless.hpp"
#include "core/options.hpp"
#include "core/world.hpp"
#include "game/window_app.hpp"

#include <cstdio>
#include <exception>
#include <iostream>
#include <span>
#include <string_view>
#include <vector>

namespace {

// Exit codes. CI and the playtester agent read these.
constexpr int kExitOk = 0;
constexpr int kExitInvariantBroken = 1;
constexpr int kExitBadArguments = 2;
constexpr int kExitCrash = 3;

int run(int argc, char** argv) {
    using namespace haganav;

    // Copy the C-style argv array into a vector of string views. A span gives
    // safe, bounds-aware access to the raw array.
    const std::span<char*> rawArgs(argv, static_cast<std::size_t>(argc));
    std::vector<std::string_view> args;
    for (std::size_t i = 1; i < rawArgs.size(); ++i) {
        args.emplace_back(rawArgs[i]);
    }

    const core::ParseResult parsed = core::parseOptions(args);
    if (!parsed.options) {
        std::cerr << "error: " << parsed.error << "\n\n" << core::usageText();
        return kExitBadArguments;
    }
    const core::Options& options = *parsed.options;
    if (options.showHelp) {
        std::cout << core::usageText();
        return kExitOk;
    }

    core::World world;
    if (options.headless) {
        const core::HeadlessReport report = core::runHeadless(world, options.frames);
        std::cout << "HEADLESS_RESULT " << core::toJson(report) << '\n';
        return report.ok ? kExitOk : kExitInvariantBroken;
    }
    return game::runWindowed(world);
}

} // namespace

// main() only catches errors. An exception that escapes main() ends the
// program with no message, so we report it and return an exit code instead.
int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        // C stdio here, because it never throws. A throw inside a catch
        // block would end the program anyway. (void) says we knowingly
        // ignore the return value.
        (void)std::fputs("fatal error: ", stderr);
        (void)std::fputs(e.what(), stderr);
        (void)std::fputs("\n", stderr);
    } catch (...) {
        (void)std::fputs("fatal error: unknown exception\n", stderr);
    }
    return kExitCrash;
}
