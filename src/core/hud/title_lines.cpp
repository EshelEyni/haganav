#include "core/hud/title_lines.hpp"

#include <cstdint>
#include <format>
#include <string>
#include <string_view>

namespace haganav::core {

TitleLines makeTitleLines(std::string_view place, std::uint64_t tick) {
    return TitleLines{
        .title = std::format("Haganav - {}   tick {}", place, tick),
        // New controls go here. Keep each line under kTitleLineMaxChars, or
        // add another line, so none ever runs under the plate.
        .hints =
            {"WASD or arrows walk and drive, Shift run, E get in/out, Space handbrake",
             "Click or F fire, B buy, V armor, wheel zoom, F2 color grade, F3 debug, Esc quit"},
    };
}

} // namespace haganav::core
