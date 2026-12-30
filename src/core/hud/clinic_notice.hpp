#pragma once

// The clinic screen (#353): the view goes dark just before the player moves
// to a clinic, and clears again there. A notice then says what happened and
// what it cost. The game layer (src/game/) only draws it. An arrest shows
// nothing yet (#432).
//
// All times count simulation steps. So the screen always fits the move, on a
// slow computer too.

#include "core/fixed_timestep.hpp"

#include <optional>
#include <string>

namespace haganav::core {

// A forward declaration, as in status_panel.hpp.
class World;

inline constexpr int kDarkenSteps = kSimHz / 2;       // the last 0.5 s before the move
inline constexpr int kClearSteps = kSimHz;            // the first 1 s after it
inline constexpr int kClinicNoticeSteps = 4 * kSimHz; // how long the notice shows

// How dark the view is, from 0 (clear) to 1 (nothing of the world shows).
// It is 1 in the last step before the move and in the step of the move. So
// nobody sees the view jump, or the streets at the clinic fill up.
[[nodiscard]] float clinicDarkness(const World& world);

// The notice, in visual order (see bidi.hpp), ready to draw.
struct ClinicNotice {
    std::string title;               // "You woke up at the clinic"
    std::optional<std::string> cost; // "You paid 40 shekels", if it took any
};

// The notice for a clinic that took `fee` shekels.
[[nodiscard]] ClinicNotice makeClinicNotice(int fee);

// The notice to show now, or std::nullopt. It shows from the step of the
// move, for kClinicNoticeSteps steps.
[[nodiscard]] std::optional<ClinicNotice> clinicNotice(const World& world);

} // namespace haganav::core
