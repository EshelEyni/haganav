#include "core/police/trail.hpp"

#include <cmath>
#include <limits>

namespace haganav::core {

namespace {

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// The crumb closest to `from`. Only distances, no strips, so it is cheap.
std::optional<std::uint64_t> closestCrumb(const Trail& trail, Vec2 from) {
    std::optional<std::uint64_t> best;
    float bestDistance = std::numeric_limits<float>::infinity();
    // The numbers have no sign, so counting down past 0 gives a huge number.
    // No crumb has that number, so the loop ends there too.
    std::uint64_t number = trail.newest().value_or(0);
    for (auto place = trail.at(number); place; place = trail.at(--number)) {
        const float distance = distanceBetween(from, *place);
        if (distance < bestDistance) {
            bestDistance = distance;
            best = number;
        }
    }
    return best;
}

// The crumb where an officer at `from` starts to follow the trail.
std::optional<std::uint64_t> firstCrumb(const Trail& trail, const CollisionMap& solids, Vec2 from) {
    std::uint64_t number = trail.newest().value_or(0);
    for (int look = 0; look < kCrumbLooks; ++look, --number) {
        const std::optional<Vec2> place = trail.at(number);
        if (!place) {
            return std::nullopt; // that was the whole trail
        }
        if (stripIsFree(solids, from, *place)) {
            return number;
        }
    }
    // The officer is far behind, but may still stand right on the trail.
    const std::optional<std::uint64_t> closest = closestCrumb(trail, from);
    if (closest && stripIsFree(solids, from, trail.at(*closest).value_or(from))) {
        return closest;
    }
    return std::nullopt;
}

} // namespace

TurnedBox stripBetween(Vec2 from, Vec2 to, float width) {
    return {
        .center = lerp(from, to, 0.5F),
        .halfSize = {distanceBetween(from, to) / 2.0F, width / 2.0F},
        .heading = std::atan2(to.y - from.y, to.x - from.x),
    };
}

bool stripIsFree(const CollisionMap& solids, Vec2 from, Vec2 to) {
    return !solids.overlapsBox(stripBetween(from, to, kOfficerStripWidth));
}

void Trail::add(Vec2 place) {
    if (!isFinite(place)) {
        return;
    }
    if (next_ > first_) {
        const float moved = distanceBetween(crumbs_[(next_ - 1) % kMaxCrumbs], place);
        if (moved < kCrumbStep) {
            return;
        }
        if (moved > kTrailJump) {
            clear();
        }
    }
    crumbs_[next_ % kMaxCrumbs] = place;
    ++next_;
    if (next_ - first_ > kMaxCrumbs) {
        ++first_; // the new crumb took the slot of the oldest one
    }
}

void Trail::clear() {
    // Leave one number out. An officer at the end of the old trail waits for
    // crumb next_. The first crumb of a new trail must not be that one.
    ++next_;
    first_ = next_;
}

std::optional<Vec2> Trail::at(std::uint64_t number) const {
    if (number < first_ || number >= next_) {
        return std::nullopt;
    }
    return crumbs_[number % kMaxCrumbs];
}

std::optional<std::uint64_t> Trail::newest() const {
    if (next_ == first_) {
        return std::nullopt;
    }
    return next_ - 1;
}

std::optional<Vec2> nextOnTrail(const Trail& trail, const CollisionMap& solids, Vec2 from,
                                Vec2 target, std::optional<std::uint64_t>& crumb) {
    if (!isFinite(from) || !isFinite(target)) {
        return std::nullopt;
    }
    if (stripIsFree(solids, from, target)) {
        // The crumb is behind the officer now. If the player gets out of
        // reach again, a newer one is the better way.
        crumb.reset();
        return target;
    }
    // An officer who passed the newest crumb waits for the next one, which does
    // not exist yet. That is no reason to choose again: they would turn back.
    const std::optional<std::uint64_t> newest = trail.newest();
    const bool waits = crumb && newest && *crumb == *newest + 1;
    if (!waits && (!crumb || !trail.at(*crumb))) {
        crumb = firstCrumb(trail, solids, from);
    }
    while (crumb) {
        const std::optional<Vec2> place = trail.at(*crumb);
        if (!place) {
            return target; // past the newest crumb: the player is right there
        }
        if (distanceBetween(from, *place) > kCrumbReach) {
            return place;
        }
        ++*crumb;
    }
    return std::nullopt;
}

} // namespace haganav::core
