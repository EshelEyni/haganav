#include "core/combat/weapon_spots.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/spawn.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <optional>
#include <span>

namespace haganav::core {

namespace {

// A city never has more squares than this along one side. Real cities have far
// fewer. It keeps a broken map with huge bounds from making billions of them.
constexpr float kMaxSquaresPerSide = 100.0F;

float distanceBetween(Vec2 a, Vec2 b) {
    return lengthOf(sub(b, a));
}

// One side of the city, cut into equal parts.
struct Side {
    float from = 0.0F;
    float partLength = 0.0F;
    int count = 1;
};

// Rounds to a whole number of parts. So there is no thin strip left over at the
// end, which would get a spot of its own.
Side cutSide(float from, float to) {
    const float count =
        std::clamp(std::round((to - from) / kWeaponSpotSquare), 1.0F, kMaxSquaresPerSide);
    return {.from = from, .partLength = (to - from) / count, .count = static_cast<int>(count)};
}

// The part that holds `x`. A value past an end counts for the last part there.
int partAt(const Side& side, float x) {
    if (!(side.partLength > 0.0F)) {
        return 0; // a city with no size
    }
    const float part = (x - side.from) / side.partLength;
    // Clamp before the cast. A float that is too big for an int is undefined behavior.
    return static_cast<int>(std::clamp(part, 0.0F, static_cast<float>(side.count - 1)));
}

// The spot for a new player, or std::nullopt if no free sidewalk is near.
std::optional<Vec2> spotNearStart(const CityMap& map, const CollisionMap& solids, Vec2 start) {
    std::vector<Vec2> all = sidewalkSpots(map, start, kStartSpotFarthest);
    std::erase_if(all,
                  [start](Vec2 spot) { return distanceBetween(start, spot) < kStartSpotNearest; });
    std::vector<Vec2> straight;
    std::ranges::copy_if(all, std::back_inserter(straight),
                         [&](Vec2 spot) { return solids.lengthInside(start, spot) <= 0.0F; });
    const std::optional<Vec2> spot = closestStandingSpot(map, solids, straight, start);
    return spot ? spot : closestStandingSpot(map, solids, all, start);
}

} // namespace

std::vector<Vec2> placeWeaponSpots(const CityMap& map, const CollisionMap& solids, Vec2 start,
                                   std::uint32_t seed) {
    const Vec2 min = map.city.boundsMin;
    const Vec2 max = map.city.boundsMax;
    const Side columns = cutSide(min.x, max.x);
    const Side rows = cutSide(min.y, max.y);
    const auto squareAt = [&](Vec2 p) {
        return (static_cast<std::size_t>(partAt(rows, p.y)) *
                static_cast<std::size_t>(columns.count)) +
               static_cast<std::size_t>(partAt(columns, p.x));
    };

    // Sort the whole city's sidewalk spots into their squares.
    std::vector<std::vector<Vec2>> squares(static_cast<std::size_t>(columns.count) *
                                           static_cast<std::size_t>(rows.count));
    const Vec2 middle{(min.x + max.x) / 2.0F, (min.y + max.y) / 2.0F};
    for (const Vec2 spot : sidewalkSpots(map, middle, distanceBetween(min, max))) {
        squares[squareAt(spot)].push_back(spot);
    }

    std::vector<Vec2> spots;
    if (const std::optional<Vec2> first = spotNearStart(map, solids, start)) {
        spots.push_back(*first);
        squares[squareAt(*first)].clear(); // this square has its spot
    }

    const float diagonal = lengthOf({columns.partLength, rows.partLength});
    Mulberry32 random(seed);
    for (int row = 0; row < rows.count; ++row) {
        for (int column = 0; column < columns.count; ++column) {
            // Aim at a random point in the middle half of the square, and take
            // the free sidewalk closest to it. So the spots do not look like a
            // grid, and still two of them seldom come close at a shared edge.
            // Draw for an empty square too. Then a change in one square never
            // moves the aim in the others.
            const float x = random.range(0.25F, 0.75F);
            const float y = random.range(0.25F, 0.75F);
            const Vec2 aim{columns.from + ((static_cast<float>(column) + x) * columns.partLength),
                           rows.from + ((static_cast<float>(row) + y) * rows.partLength)};
            std::vector<Vec2>& square = squares[squareAt(aim)];
            // Only a spot this close to the aim can be too close to a point of
            // the square. Most spots are far away, and comparing them all with
            // every point would take most of the time of this function.
            std::vector<Vec2> neighbors;
            std::ranges::copy_if(spots, std::back_inserter(neighbors), [&](Vec2 spot) {
                return distanceBetween(spot, aim) < kWeaponSpotGap + diagonal;
            });
            std::erase_if(square, [&neighbors](Vec2 candidate) {
                return std::ranges::any_of(neighbors, [candidate](Vec2 spot) {
                    return distanceBetween(spot, candidate) < kWeaponSpotGap;
                });
            });
            if (const std::optional<Vec2> spot = closestStandingSpot(map, solids, square, aim)) {
                spots.push_back(*spot);
            }
        }
    }
    return spots;
}

BuyAnswer buyGunOrAmmo(Wallet& wallet, Weapon& weapon) {
    if (weapon.hasGun && weapon.ammo > kMaxAmmo - kAmmoPack) {
        return BuyAnswer::AmmoFull;
    }
    if (!spend(wallet, weapon.hasGun ? kAmmoPrice : kGunPrice)) {
        return BuyAnswer::TooLittleCash;
    }
    giveWeapon(weapon, kAmmoPack);
    return BuyAnswer::Bought;
}

} // namespace haganav::core
