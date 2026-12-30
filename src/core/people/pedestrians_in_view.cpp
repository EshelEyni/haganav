#include "core/people/pedestrians_in_view.hpp"

#include "core/fixed_timestep.hpp"
#include "core/player.hpp"        // lerpFacing
#include "core/police/wanted.hpp" // atLevel, kMaxShooters
#include "core/walk_cycle.hpp"    // lerpWalk

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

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

// How far along the lying body the stain is: 0 at the feet, 1 at the top of
// the head. This is at the chest.
constexpr float kStainAlongBody = 0.65F;

// Bad input (NaN or below 0) counts as standing, and more than 1 as lying.
// The test `down > 0` is false for NaN, because every comparison with NaN
// is false.
float clampDown(float down) {
    return down > 0.0F ? std::min(down, 1.0F) : 0.0F;
}

// How someone stood after one simulation step.
struct Stand {
    Vec2 position;
    float facing = 0.0F;
    WalkState walk;
};

// A living person, `alpha` of the way from one step to the next.
PedestrianPose blended(const Stand& before, const Stand& now, float alpha) {
    PedestrianPose pose;
    pose.position = lerp(before.position, now.position, alpha);
    // The short way round, so a person never spins at the -pi/pi seam.
    pose.facing = lerpFacing(before.facing, now.facing, alpha);
    pose.walk = lerpWalk(before.walk, now.walk, alpha);
    return pose;
}

// A broken (NaN) position fails every comparison, so it is never in view.
bool inView(Vec2 feet, GroundBox view) {
    return overlaps(pedestrianFigureBounds(feet), view);
}

// Turns a person who is down away from the walls, and puts the stain in its
// place. Only a city has solids to keep clear of (null means none).
PedestrianPose settled(PedestrianPose pose, const CollisionMap* solids) {
    if (solids != nullptr) {
        pose = keepFallClear(pose, *solids);
    }
    if (pose.stain.width > 0.0F) {
        // After keepFallClear(), because that may turn the body.
        pose.stain = placeStain(pose, pose.stain.width, solids);
    }
    return pose;
}

// Adds every officer on foot in view to `poses`. The test scene has none.
void addOfficers(std::vector<PedestrianPose>& poses, const World& world, float alpha,
                 GroundBox view, const CollisionMap* solids) {
    const std::optional<Officers>& officers = world.officers();
    if (!officers) {
        return;
    }
    // Not policeOrders().level: the orders are empty while the player lies
    // down, and the officers would drop their guns.
    const Hands hands = officerHands(world.wanted().level());
    for (std::size_t i = 0; i < officers->count(); ++i) {
        if (!officers->active(i)) {
            continue; // in the car
        }
        PedestrianPose pose = blended(
            {officers->previousPosition(i), officers->previousFacing(i), officers->previousWalk(i)},
            {officers->position(i), officers->facing(i), officers->walk(i)}, alpha);
        if (!inView(pose.position, view)) {
            continue;
        }
        pose.down = officers->down(i);
        pose.look = officerLook(i);
        pose.outfit = Outfit::Police;
        pose.hands = hands;
        poses.push_back(settled(pose, solids));
    }
}

} // namespace

Hands officerHands(int level) {
    return atLevel(kMaxShooters, level) > 0 ? Hands::Gun : Hands::Empty;
}

GroundBox pedestrianFigureBounds(Vec2 feet) {
    return {{feet.x - kPedestrianFigureReach, feet.y - kPedestrianFigureReach},
            {feet.x + kPedestrianFigureReach, feet.y + kPedestrianFigureReach}};
}

TurnedBox fallStrip(Vec2 feet, float facing, float down, float scale) {
    // The figure turns around the line across its feet. So the top of the
    // head swings along a circle, and lands sin(angle) of its height behind
    // the feet.
    const float reach = kPersonHeight * scale * std::sin(clampDown(down) * kPi / 2.0F);
    const Vec2 back{-std::cos(facing), -std::sin(facing)};
    return {.center = {feet.x + (back.x * reach / 2.0F), feet.y + (back.y * reach / 2.0F)},
            .halfSize = {reach / 2.0F, kPersonBodyHalfWidth * scale},
            .heading = facing};
}

PedestrianPose keepFallClear(const PedestrianPose& pose, const CollisionMap& solids, float scale) {
    const float down = clampDown(pose.down);
    if (down == 0.0F) {
        return pose; // a standing person needs no room behind them
    }
    PedestrianPose clear = pose;
    // The way is picked for the person lying flat, not for how far they
    // have fallen so far. So it stays the same through the whole fall.
    for (const float turn : kFallTurns) {
        if (!solids.overlapsBox(fallStrip(pose.position, pose.facing + turn, 1.0F, scale))) {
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
        if (solids.overlapsBox(fallStrip(pose.position, pose.facing, middle, scale))) {
            tooFar = middle;
        } else {
            fits = middle;
        }
    }
    clear.down = std::min(down, fits);
    return clear;
}

float stainWidth(const FallenPerson& person) {
    const auto stepsFlat = static_cast<float>(person.age - stepsFallen(1.0F));
    const float grown = stepsFlat / (kStainGrowSeconds * static_cast<float>(kSimHz));
    return kStainWidth * std::clamp(grown, 0.0F, 1.0F);
}

Stain placeStain(const PedestrianPose& pose, float width, const CollisionMap* solids) {
    // The strip's middle is halfway from the feet to the head.
    const TurnedBox body = fallStrip(pose.position, pose.facing, pose.down);
    const Vec2 feetToMiddle{body.center.x - pose.position.x, body.center.y - pose.position.y};
    const Vec2 chest{pose.position.x + (2.0F * kStainAlongBody * feetToMiddle.x),
                     pose.position.y + (2.0F * kStainAlongBody * feetToMiddle.y)};
    const auto onSide = [&](float side) {
        const Vec2 left{-std::sin(pose.facing), std::cos(pose.facing)};
        return Stain{.center = {chest.x + (side * kStainAside * left.x),
                                chest.y + (side * kStainAside * left.y)},
                     .width = width};
    };
    const float side = pose.look % 2 == 0 ? 1.0F : -1.0F;
    // Ask for the room of a grown stain, not of one that still grows. So it
    // never changes sides.
    const auto blocked = [solids](const Stain& stain) {
        const float half = kStainWidth / 2.0F;
        return solids != nullptr &&
               solids->overlapsBox({.center = stain.center, .halfSize = {half, half}});
    };
    const Stain first = onSide(side);
    const Stain other = onSide(-side);
    return blocked(first) && !blocked(other) ? other : first;
}

std::vector<PedestrianPose> pedestriansInView(const World& world, float alpha, GroundBox view,
                                              std::size_t maxCount) {
    std::vector<PedestrianPose> poses;
    if (view.max.y - view.min.y > kMaxPedestrianViewHeight) {
        return poses; // too far out: people would be specks, and pop in and out
    }
    const CollisionMap* solids = world.solids() ? &*world.solids() : nullptr;
    addOfficers(poses, world, alpha, view, solids);

    const Vec2 middle{(view.min.x + view.max.x) / 2.0F, (view.min.y + view.max.y) / 2.0F};
    // A person in view, and how far they are from the middle (squared: no
    // square root is needed to compare distances).
    struct Seen {
        float distanceSquared = 0.0F;
        std::size_t index = 0;
        PedestrianPose pose;
    };
    std::vector<Seen> seen;
    const auto see = [&seen, middle](std::size_t index, const PedestrianPose& pose) {
        const float dx = pose.position.x - middle.x;
        const float dy = pose.position.y - middle.y;
        seen.push_back({.distanceSquared = (dx * dx) + (dy * dy), .index = index, .pose = pose});
    };
    for (std::size_t i = 0; i < world.pedestrianCount(); ++i) {
        // A free slot of the pool is not in the world, so it is not drawn.
        if (!world.pedestrianActive(i)) {
            continue;
        }
        PedestrianPose pose = blended(
            {world.previousPedestrianPosition(i), world.previousPedestrianFacing(i),
             world.previousPedestrianWalk(i)},
            {world.pedestrianPosition(i), world.pedestrianFacing(i), world.pedestrianWalk(i)},
            alpha);
        if (!inView(pose.position, view)) {
            continue;
        }
        // The world keeps no down amount from the step before, so this one
        // is not blended. A fall takes 15 steps, so the figure is at most one
        // step ahead of the rest of the pose.
        pose.down = world.pedestrianDown(i);
        pose.look = world.pedestrianLook(i);
        see(i, pose);
    }
    const std::span<const FallenPerson> dead = world.fallen();
    for (std::size_t i = 0; i < dead.size(); ++i) {
        const FallenPerson& person = dead[i];
        if (!inView(person.position, view)) {
            continue;
        }
        PedestrianPose pose;
        pose.position = person.position;
        pose.facing = person.facing;
        pose.down = downAmount(person);
        pose.look = person.look;
        pose.outfit = person.outfit;           // a dead officer keeps the police clothes
        pose.stain.width = stainWidth(person); // its place comes below
        see(world.pedestrianCount() + i, pose);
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

    poses.reserve(poses.size() + seen.size());
    for (const Seen& s : seen) {
        poses.push_back(settled(s.pose, solids));
    }
    return poses;
}

} // namespace haganav::core
