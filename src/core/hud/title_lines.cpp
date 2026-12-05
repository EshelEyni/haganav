#include "core/hud/title_lines.hpp"

#include <cstdint>
#include <format>
#include <string>
#include <string_view>

namespace haganav::core {

TitleLines makeTitleLines(std::string_view place, std::uint64_t tick) {
    return TitleLines{
        .title = std::format("Haganav - {}   tick {}", place, tick),
        // New controls go here. Keep the line under kTitleLineMaxChars, or
        // start a third line, so it never runs under the plate.
        .hint = "WASD walk, Shift run, E get in/out, Space handbrake, wheel zoom, F2 tint, F3 cam",
    };
}

} // namespace haganav::core
