#include "core/people/pedestrians_in_view.hpp"

#include "core/player.hpp"     // lerpFacing
#include "core/walk_cycle.hpp" // lerpWalk

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <utility>

namespace haganav::core {

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// The ways a person who is down may turn, the smaller turns first. So a
// person turns no more than the wall makes them.
constexpr std::array<float, 8> kFallTurns{
    0.0F,        kPi / 4.0F,        -kPi / 4.0F,        kPi / 2.0F,
    -kPi / 2.0F, 3.0F * kPi / 4.0F, -3.0F * kPi / 4.0F, kPi};

// How many times keepFallClear() halves the range while it looks for the
// deepest fall that fits. After 8 halvings the fall is within 1/256 of the
// best one: well under a pixel.
constexpr int kFitHalvings = 8;

// Bad input (NaN or below 0) counts as standing, and more than 1 as lying.
// The test `down > 0` is false for NaN, because every comparison with NaN
// is false.
float clampDown(float down) {
    return down > 0.0F ? std::min(down, 1.0F) : 0.0F;
}

} // namespace

GroundBox pedestrianFigureBounds(Vec2 feet) {
    return {{feet.x - kPedestrianFigureReach, feet.y - kPedestrianFigureReach},
            {feet.x + kPedestrianFigureReach, feet.y + kPedestrianFigureReach}};
}

TurnedBox fallStrip(Vec2 feet, float facing, float down) {
    // The figure turns around the line across its feet. So the top of the
    // head swings along a circle, and lands sin(angle) of its height behind
    // the feet.
    const float reach = kLyingLength * std::sin(clampDown(down) * kPi / 2.0F);
    const Vec2 back{-std::cos(facing), -std::sin(facing)};
    return {.center = {feet.x + (back.x * reach / 2.0F), feet.y + (back.y * reach / 2.0F)},
            .halfSize = {reach / 2.0F, kLyingHalfWidth},
            .heading = facing};
}

PedestrianPose keepFallClear(const PedestrianPose& pose, const CollisionMap& solids) {
    const float down = clampDown(pose.down);
    if (down == 0.0F) {
        return pose; // a standing person needs no room behind them
    }
    PedestrianPose clear = pose;
    // The way is picked for the person lying flat, not for how far they
    // have fallen so far. So it stays the same through the whole fall.
    for (const float turn : kFallTurns) {
        if (!solids.overlapsBox(fallStrip(pose.position, pose.facing + turn, 1.0F))) {
            clear.facing = pose.facing + (down * turn);
            return clear;
        }
    }
    // No way is clear, as in a narrow gap. Find the deepest fall that fits,
    // by halving: `fits` always fits and `tooFar` never does. A longer strip
    // holds every shorter one, so a fall that does not fit never fits
    // deeper either. At 0 the strip has no length, and the physics circle
    // keeps the feet out of walls. So 0 is a safe start.
    float fits = 0.0F;
    float tooFar = 1.0F;
    for (int i = 0; i < kFitHalvings; ++i) {
        const float middle = (fits + tooFar) / 2.0F;
        if (solids.overlapsBox(fallStrip(pose.position, pose.facing, middle))) {
            tooFar = middle;
        } else {
            fits = middle;
        }
    }
    clear.down = std::min(down, fits);
    return clear;
}

std::vector<PedestrianPose> pedestriansInView(const World& world, float alpha, GroundBox view,
                                              std::size_t maxCount) {
    std::vector<PedestrianPose> poses;
    if (view.max.y - view.min.y > kMaxPedestrianViewHeight) {
        return poses; // too far out: people would be specks, and pop in and out
    }
    const Vec2 middle{(view.min.x + view.max.x) / 2.0F, (view.min.y + view.max.y) / 2.0F};
    // A person in view, and how far they are from the middle (squared: no
    // square root is needed to compare distances).
    struct Seen {
        float distanceSquared = 0.0F;
        std::size_t index = 0;
        PedestrianPose pose;
    };
    std::vector<Seen> seen;
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        // A free slot of the pool is not in the world, so it is not drawn.
        if (!world.pedestrianActive(i)) {
            continue;
        }
        const Vec2 at =
            lerp(world.previousPedestrianPosition(i), world.pedestrianPosition(i), alpha);
        // A broken (NaN) position fails every comparison, so it is never in view.
        if (!overlaps(pedestrianFigureBounds(at), view)) {
            continue;
        }
        PedestrianPose pose;
        pose.position = at;
        // The short way round, so a person never spins at the -pi/pi seam.
        pose.facing =
            lerpFacing(world.previousPedestrianFacing(i), world.pedestrianFacing(i), alpha);
        pose.walk = lerpWalk(world.previousPedestrianWalk(i), world.pedestrianWalk(i), alpha);
        // The world keeps no down amount from the step before, so this one
        // is not blended. A fall takes 15 steps, so the figure is at most one
        // step ahead of the rest of the pose.
        pose.down = world.pedestrianDown(i);
        pose.look = world.pedestrianLook(i);
        const float dx = at.x - middle.x;
        const float dy = at.y - middle.y;
        seen.push_back({.distanceSquared = (dx * dx) + (dy * dy), .index = i, .pose = pose});
    }
    if (seen.size() > maxCount) {
        // nth_element only sorts part of the list: the closest maxCount
        // people end up in front, in no special order. Equal distances go by
        // index, so the same world always keeps the same people.
        const auto closer = [](const Seen& a, const Seen& b) {
            return std::pair(a.distanceSquared, a.index) < std::pair(b.distanceSquared, b.index);
        };
        const auto cut = seen.begin() + static_cast<std::ptrdiff_t>(maxCount);
        std::nth_element(seen.begin(), cut, seen.end(), closer);
        seen.erase(cut, seen.end());
    }
    std::ranges::sort(seen, {}, &Seen::index);

    poses.reserve(seen.size());
    for (const Seen& s : seen) {
        // Only a city has solids to keep clear of. The test scene has no
        // pedestrians anyway.
        poses.push_back(world.solids() ? keepFallClear(s.pose, *world.solids()) : s.pose);
    }
    return poses;
}

} // namespace haganav::core
