#include "core/hud/clinic_notice.hpp"

#include "core/combat/cash.hpp"
#include "core/text/bidi.hpp"
#include "core/world.hpp"

#include <algorithm>
#include <cstdint>
#include <format>
#include <optional>
#include <string>
#include <string_view>

namespace haganav::core {

namespace {

// The last time the player woke up, if that was at a clinic. A police station
// gets its own screen (#432).
std::optional<WakeVisit> lastClinicVisit(const World& world) {
    const std::optional<WakeVisit>& visit = world.lastWakeVisit();
    return visit && visit->kind == WakeKind::Clinic ? visit : std::nullopt;
}

// How many steps ended since the player woke up in `visit`: 0 right after the
// step of the move. The visit keeps the tick from before its step, and the
// step added 1.
std::uint64_t stepsSince(const World& world, const WakeVisit& visit) {
    return world.tick() - visit.tick - 1;
}

} // namespace

float clinicDarkness(const World& world) {
    float before = 0.0F;
    if (const std::optional<int> down = world.playerDownSteps()) {
        const int stepsToMove = kPlayerDownSteps - *down;
        before = 1.0F - (static_cast<float>(stepsToMove) / static_cast<float>(kDarkenSteps));
    }
    float after = 0.0F;
    if (const std::optional<WakeVisit> visit = lastClinicVisit(world)) {
        const auto since = static_cast<float>(stepsSince(world, *visit));
        after = 1.0F - (since / static_cast<float>(kClearSteps));
    }
    // A player can fall again while the view still clears. The darker one
    // counts then, so the view never jumps from dark to clear.
    return std::clamp(std::max(before, after), 0.0F, 1.0F);
}

ClinicNotice makeClinicNotice(int fee) {
    ClinicNotice notice{.title = toVisualOrder(std::string_view("התעוררת במרפאה")), .cost = {}};
    if (fee > 0) {
        const std::string cost = std::format("שילמת {}", formatPriceInHebrew(fee));
        notice.cost = toVisualOrder(std::string_view(cost));
    }
    return notice;
}

std::optional<ClinicNotice> clinicNotice(const World& world) {
    const std::optional<WakeVisit> visit = lastClinicVisit(world);
    if (!visit || stepsSince(world, *visit) >= static_cast<std::uint64_t>(kClinicNoticeSteps)) {
        return std::nullopt;
    }
    return makeClinicNotice(visit->fee);
}

} // namespace haganav::core
