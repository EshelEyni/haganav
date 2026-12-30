#include "core/combat/weapon.hpp"
#include "core/file_io.hpp"
#include "core/headless.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/options.hpp"
#include "core/spawn.hpp"
#include "core/warmup.hpp"
#include "core/world.hpp"
#include "game/window_app.hpp"

#include <cstdio>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace {

// Exit codes. CI and the playtester agent read these.
constexpr int kExitOk = 0;
constexpr int kExitInvariantBroken = 1;
constexpr int kExitBadArguments = 2;
constexpr int kExitCrash = 3;

// The folder must be a u8"..." (UTF-8) literal. A plain literal would be read
// in the system code page and garble a non-ASCII folder (see src/CMakeLists.txt).
static_assert(std::is_same_v<std::remove_cvref_t<decltype(HAGANAV_DATA_DIR[0])>, char8_t>,
              "HAGANAV_DATA_DIR must be a u8 literal (see src/CMakeLists.txt)");

// Where to look for the default city when no --map is given: first the
// current folder, then the repo's data folder (known at build time).
std::optional<std::filesystem::path> findDefaultMap() {
    const std::filesystem::path name = "rosh-haayin.json";
    std::error_code ec; // the non-throwing overload of exists() reports errors here
    for (const std::filesystem::path& dir :
         {std::filesystem::path("data"), std::filesystem::path(HAGANAV_DATA_DIR)}) {
        if (std::filesystem::exists(dir / name, ec)) {
            return dir / name;
        }
    }
    return std::nullopt;
}

// --look-at and --camera-height move the camera before the first step.
// The world keeps the camera inside its area and the zoom limits. When it
// has to change a value, it says so. A screenshot that quietly shows
// another place would confuse the agent that asked for it.
// The clamp check lives in core, where a test covers it. Here we only print.
void placeStartCamera(haganav::core::World& world, const haganav::core::Options& options) {
    const haganav::core::StartCameraClamps clamps =
        haganav::core::placeStartCamera(world, options.lookAt, options.cameraHeight);
    if (clamps.focus) {
        std::cerr << "note: --look-at is outside the camera area, so the camera looks at "
                  << clamps.focus->x << "," << clamps.focus->y << " instead\n";
    }
    if (clamps.height) {
        std::cerr << "note: --camera-height is outside the zoom limits, so the camera is "
                  << *clamps.height << " m up instead\n";
    }
}

// --player-at moves the player before the first step. If that spot is not
// free, the player starts at the closest free spot, and we say so.
void placeStartPlayer(haganav::core::World& world, const haganav::core::Options& options) {
    const std::optional<haganav::core::Vec2> moved =
        haganav::core::placeStartPlayer(world, options.playerAt);
    if (moved) {
        std::cerr << "note: --player-at is not a free spot, so the player starts at " << moved->x
                  << "," << moved->y << " instead\n";
    }
}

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

    // Pick the map: --map, else the default city if we can find it, else none.
    std::optional<std::filesystem::path> mapPath;
    if (!options.mapPath.empty()) {
        mapPath = std::filesystem::path(options.mapPath);
    } else if (!options.testScene) {
        mapPath = findDefaultMap();
    }

    std::optional<core::CityMap> map;
    if (mapPath) {
        core::MapLoadResult loaded = core::loadCityMap(*mapPath);
        if (!loaded.map) {
            std::cerr << "error: cannot load map " << core::pathToUtf8(*mapPath) << ": "
                      << loaded.error << '\n';
            return kExitBadArguments;
        }
        map = std::move(loaded.map);
        // pathToUtf8, not string(): string() throws for a folder name with
        // letters outside the system code page.
        std::cerr << "loaded " << core::pathToUtf8(*mapPath) << ": " << map->roads.size()
                  << " roads, " << map->buildings.size() << " buildings\n";
    }

    // The garden walls, plants and lamps are placed once. The world makes
    // the walls, trunks and poles solid, and the renderer draws them all, so
    // both get the same list. The test scene has none.
    const core::CityProps props = map ? core::placeCityProps(*map) : core::CityProps{};

    // std::optional<World> lets us choose the constructor at run time
    // without a heap allocation.
    std::optional<core::World> world;
    if (map) {
        world.emplace(*map, props);
        // carCount() would also count the traffic cars and the police cars
        // that wait in their pools.
        std::cerr << "placed " << world->parkedCarCount() << " parked cars\n";
    } else {
        world.emplace();
    }
    // The player first, so a camera that follows the player starts over it.
    placeStartPlayer(*world, options);
    if (core::startsArmed(options)) {
        world->giveWeapon(core::kMaxAmmo);
    }
    placeStartCamera(*world, options);
    // After the player is in place, because the search starts there.
    world->startWanted(options.wantedLevel);

    if (options.headless) {
        core::HeadlessReport report;
        if (map) {
            report.violations = core::checkMapInvariants(*map);
            report.ok = report.violations.empty();
        }
        if (report.ok) {
            // A start the user picked may be far from any wall or car. Then a
            // run with no wall contact, no drive or no shot is no error, so
            // we only print a note.
            const bool requireContactAndDrive = !options.playerAt;
            report = core::runHeadless(*world, options.frames, {}, requireContactAndDrive);
            const bool fullCycle = report.framesRun >= core::kScriptCycleFrames;
            if (!requireContactAndDrive && fullCycle && report.wallContactFrames == 0) {
                std::cerr << "note: the player never touched a solid from this --player-at "
                             "start, so the run did not test the collisions\n";
            }
            if (!requireContactAndDrive && fullCycle && report.driveFrames == 0) {
                std::cerr << "note: the player never drove from this --player-at start, so "
                             "the run did not test the cars\n";
            }
            if (!requireContactAndDrive && fullCycle && world->hasSidewalks() &&
                report.peakPedestrians == 0) {
                std::cerr << "note: no pedestrian appeared near this --player-at start, so "
                             "the run did not test the pedestrians\n";
            }
            if (!requireContactAndDrive && fullCycle && world->hasTrafficLanes() &&
                report.peakTrafficCars == 0) {
                std::cerr << "note: no AI car appeared near this --player-at start, so "
                             "the run did not test the traffic\n";
            }
            if (!requireContactAndDrive && fullCycle && report.shotsFired == 0) {
                std::cerr << "note: the player never fired from this --player-at start, so "
                             "the run did not test the gun\n";
            }
        }
        std::cout << "HEADLESS_RESULT " << core::toJson(report) << '\n';
        return report.ok ? kExitOk : kExitInvariantBroken;
    }
    // Before the window opens. So the steps do not depend on the frame rate, and
    // --bench never times them.
    if (options.warmupSteps) {
        core::runWarmup(*world, *options.warmupSteps);
        std::cerr << core::warmupLine(*world, *options.warmupSteps) << '\n';
    }
    return game::runWindowed(*world, map ? &*map : nullptr, props,
                             game::ScreenshotSettings{options.screenshotPath, options.benchFrames});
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
