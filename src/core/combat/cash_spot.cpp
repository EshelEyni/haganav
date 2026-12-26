#include "core/combat/cash_spot.hpp"

#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/player.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <optional>

namespace haganav::core {

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// The ways to try, seen from the feet: 0 is straight away from the body. The
// last two, 105 degrees, are for a person who dies with their face to a wall.
// Right beside the feet, the wall is still too close there. Any more would
// bring the notes back to the body.
constexpr std::array<float, 7> kCashTurns{
    0.0F,        kPi / 4.0F,         -kPi / 4.0F,        kPi / 2.0F,
    -kPi / 2.0F, 7.0F * kPi / 12.0F, -7.0F * kPi / 12.0F};

} // namespace

Vec2 cashSpot(const FallenPerson& person, const CollisionMap& solids, const UnderCar& underCar) {
    const Vec2 feet = person.position;
    // `down` is 1: the person may still stand now, but the cash must be clear
    // of them once they lie flat.
    const PedestrianPose lying =
        keepFallClear({.position = feet, .facing = person.facing, .down = 1.0F}, solids);
    std::optional<Vec2> firstFree;
    for (const float turn : kCashTurns) {
        // The body lies on its back, so it is behind the feet.
        const float way = lying.facing + turn;
        const Vec2 spot{feet.x + (kCashAside * std::cos(way)),
                        feet.y + (kCashAside * std::sin(way))};
        // Written as "not 0" on purpose: a NaN length is not free.
        if (solids.overlaps(spot, kPlayerRadius) || !(solids.lengthInside(feet, spot) <= 0.0F)) {
            continue;
        }
        if (!underCar(spot)) {
            return spot;
        }
        if (!firstFree) {
            firstFree = spot;
        }
    }
    return firstFree.value_or(feet);
}

} // namespace haganav::core
