#include "core/combat/fallen.hpp"

#include "core/people/walker.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core {

namespace {

constexpr float kFallSteps = kFallSeconds * static_cast<float>(kSimHz);

} // namespace

float downAmount(const FallenPerson& person) {
    return std::min(static_cast<float>(person.age) / kFallSteps, 1.0F);
}

int stepsFallen(float down) {
    return static_cast<int>(std::lround(down * kFallSteps));
}

Fallen::Fallen() {
    // As in CashDrops: the list never grows past this, so the vector asks for
    // memory only once.
    people_.reserve(kMaxFallen);
}

void Fallen::add(const FallenPerson& person) {
    if (people_.size() >= kMaxFallen) {
        people_.erase(people_.begin()); // new ones go to the back, so this is the oldest
    }
    people_.push_back(person);
}

void Fallen::step(Vec2 viewCenter, float reach) {
    for (FallenPerson& person : people_) {
        ++person.age;
    }
    std::erase_if(people_, [viewCenter, reach](const FallenPerson& person) {
        const float away =
            std::hypot(person.position.x - viewCenter.x, person.position.y - viewCenter.y);
        // Written as "not within" on purpose: a broken place goes too.
        return person.age >= kFallenSteps || !(away <= reach);
    });
}

std::optional<std::string_view> fallenProblem(std::span<const FallenPerson> people, Vec2 areaMin,
                                              Vec2 areaMax) {
    if (people.size() > kMaxFallen) {
        return "too many fallen people";
    }
    // NaN fails every comparison, so a broken place is never inside.
    const bool allInside = std::ranges::all_of(people, [&](const FallenPerson& person) {
        const Vec2 p = person.position;
        return p.x >= areaMin.x && p.x <= areaMax.x && p.y >= areaMin.y && p.y <= areaMax.y;
    });
    if (!allInside) {
        return "a fallen person is outside the area or not finite";
    }
    return std::nullopt;
}

} // namespace haganav::core
