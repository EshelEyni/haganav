#include "core/collision_map.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/weapon.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/player.hpp"
#include "core/spawn.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <span>
#include <vector>

using namespace haganav::core;

namespace {

// The test and the code may round a distance in different ways.
constexpr float kRounding = 0.001F; // meters

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

bool samePoint(Vec2 a, Vec2 b) {
    return a.x == b.x && a.y == b.y; // the same bits, not just close
}

bool sameSpots(std::span<const Vec2> a, std::span<const Vec2> b) {
    return std::ranges::equal(a, b, samePoint);
}

Road street(Vec2 a, Vec2 b) {
    Road road;
    road.kind = "residential";
    road.width = 6.0F;
    road.drivable = true;
    road.points = {a, b};
    return road;
}

// A box footprint, counter-clockwise.
MapBuilding box(Vec2 min, Vec2 max) {
    MapBuilding b;
    b.height = 6.0F;
    b.footprint = {min, {max.x, min.y}, max, {min.x, max.y}};
    return b;
}

// A square city from (0, 0) to (size, size), with no roads yet.
CityMap emptyCity(float size) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {0.0F, 0.0F};
    map.city.boundsMax = {size, size};
    return map;
}

// Three by three squares of 400 m, with a street every 100 m both ways.
constexpr float kGridSize = 1200.0F;
// On the asphalt of a street in the middle square. The game starts the player
// on a sidewalk, but the spots do not need that.
constexpr Vec2 kGridStart{650.0F, 604.0F};

CityMap gridCity() {
    CityMap map = emptyCity(kGridSize);
    for (int i = 0; i < 12; ++i) {
        const float at = 50.0F + (100.0F * static_cast<float>(i));
        map.roads.push_back(street({at, 0.0F}, {at, kGridSize}));
        map.roads.push_back(street({0.0F, at}, {kGridSize, at}));
    }
    return map;
}

// The shortest distance from p to a road's center line.
float distanceToRoad(const Road& road, Vec2 p) {
    float best = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
        best = std::min(best, distanceBetweenSegments(p, p, road.points[i], road.points[i + 1]));
    }
    return best;
}

// True if p is on the paving of some road's sidewalk, past the curb.
bool onSidewalk(const CityMap& map, Vec2 p) {
    return std::ranges::any_of(map.roads, [p](const Road& road) {
        const float sidewalk = streetStyle(road).sidewalk;
        const float d = distanceToRoad(road, p);
        const float half = road.width / 2.0F;
        return sidewalk > 0.0F && d > half + kCurbWidth && d < half + sidewalk;
    });
}

// True if a player at p would stand on a road for cars.
bool onAsphalt(const CityMap& map, Vec2 p) {
    return std::ranges::any_of(map.roads, [p](const Road& road) {
        return road.drivable && distanceToRoad(road, p) < (road.width / 2.0F) + kPlayerRadius;
    });
}

// Checks what holds for the spots of every city.
void checkSpots(const CityMap& map, const CollisionMap& solids, std::span<const Vec2> spots) {
    for (std::size_t i = 0; i < spots.size(); ++i) {
        CAPTURE(spots[i].x);
        CAPTURE(spots[i].y);
        CHECK(onSidewalk(map, spots[i]));
        CHECK_FALSE(onAsphalt(map, spots[i]));
        CHECK_FALSE(solids.overlaps(spots[i], kPlayerRadius));
        for (std::size_t j = 0; j < i; ++j) {
            CHECK(distanceBetween(spots[i], spots[j]) >= kWeaponSpotGap - kRounding);
        }
    }
}

} // namespace

TEST_CASE("each 400 m square with sidewalks gets one weapon spot") {
    const CityMap map = gridCity();
    const CollisionMap solids = makeCollisionMap(map);
    const std::vector<Vec2> spots = placeWeaponSpots(map, solids, kGridStart, kWeaponSpotSeed);
    checkSpots(map, solids, spots);
    CHECK(spots.size() == 9);
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            CAPTURE(row);
            CAPTURE(column);
            CHECK(std::ranges::count_if(spots, [&](Vec2 spot) {
                      return static_cast<int>(spot.x / kWeaponSpotSquare) == column &&
                             static_cast<int>(spot.y / kWeaponSpotSquare) == row;
                  }) == 1);
        }
    }
}

TEST_CASE("the weapon spots depend only on the map, the start and the seed") {
    const CityMap map = gridCity();
    const CollisionMap solids = makeCollisionMap(map);
    const std::vector<Vec2> spots = placeWeaponSpots(map, solids, kGridStart, 6);
    CHECK(sameSpots(spots, placeWeaponSpots(map, solids, kGridStart, 6)));
    const std::vector<Vec2> others = placeWeaponSpots(map, solids, kGridStart, 7);
    CHECK_FALSE(sameSpots(spots, others));
    REQUIRE_FALSE(spots.empty());
    REQUIRE_FALSE(others.empty());
    CHECK(samePoint(spots[0], others[0])); // the one near the start is not random
}

TEST_CASE("the aim in a square is random both ways, in its middle half") {
    // One square with one street, from side to side. So the spot shows where
    // the aim was along the street. The start is far from every sidewalk.
    for (const bool eastWest : {true, false}) {
        CAPTURE(eastWest);
        CityMap map = emptyCity(kWeaponSpotSquare);
        map.roads.push_back(eastWest ? street({0.0F, 200.0F}, {400.0F, 200.0F})
                                     : street({200.0F, 0.0F}, {200.0F, 400.0F}));
        const CollisionMap solids = makeCollisionMap(map);
        float least = kWeaponSpotSquare;
        float most = 0.0F;
        for (std::uint32_t seed = 1; seed <= 30; ++seed) {
            const std::vector<Vec2> spots = placeWeaponSpots(map, solids, {100.0F, 100.0F}, seed);
            REQUIRE(spots.size() == 1);
            const float along = eastWest ? spots[0].x : spots[0].y;
            least = std::min(least, along);
            most = std::max(most, along);
        }
        CHECK(least < 150.0F);
        CHECK(least >= 100.0F - kSidewalkSpotSpacing);
        CHECK(most > 250.0F);
        CHECK(most <= 300.0F + kSidewalkSpotSpacing);
    }
}

TEST_CASE("two weapon spots are never closer than 200 m, even across the edge of a square") {
    // Two squares side by side. The start is right at their shared edge, so
    // the first spot is too, and the other square must look farther away.
    const Vec2 start{400.0F, 204.0F};
    CityMap map = emptyCity(800.0F);
    SUBCASE("a street that goes far enough") {
        map.roads.push_back(street({300.0F, 200.0F}, {800.0F, 200.0F}));
        const CollisionMap solids = makeCollisionMap(map);
        for (std::uint32_t seed = 1; seed <= 20; ++seed) {
            CAPTURE(seed);
            const std::vector<Vec2> spots = placeWeaponSpots(map, solids, start, seed);
            checkSpots(map, solids, spots);
            CHECK(distanceBetween(start, spots.at(0)) <= kStartSpotFarthest);
        }
    }
    SUBCASE("a street that stays within 200 m of the first spot") {
        // The first spot serves the other square too.
        map.roads.push_back(street({300.0F, 200.0F}, {500.0F, 200.0F}));
        const CollisionMap solids = makeCollisionMap(map);
        CHECK(placeWeaponSpots(map, solids, start, kWeaponSpotSeed).size() == 1);
    }
}

TEST_CASE("weapon spots keep clear of buildings") {
    CityMap map = gridCity();
    // Put a house on every spot, again and again. Each time, the spots must move.
    for (int round = 0; round < 5; ++round) {
        const CollisionMap solids = makeCollisionMap(map);
        const std::vector<Vec2> spots = placeWeaponSpots(map, solids, kGridStart, kWeaponSpotSeed);
        checkSpots(map, solids, spots);
        CHECK(spots.size() == 9);
        for (const Vec2 spot : spots) {
            map.buildings.push_back(
                box({spot.x - 0.5F, spot.y - 0.5F}, {spot.x + 0.5F, spot.y + 0.5F}));
        }
    }
}

TEST_CASE("the first weapon spot is a short walk from the start") {
    // One street from west to east. The start is on its north sidewalk, far
    // from the random aim in this square (x = 205). So only the search near
    // the start can find a spot this close to it.
    CityMap map = emptyCity(400.0F);
    map.roads.push_back(street({0.0F, 200.0F}, {400.0F, 200.0F}));
    const CollisionMap open = makeCollisionMap(map);
    const std::optional<Vec2> start = findSpawnPoint(map, open, {300.0F, 210.0F});
    REQUIRE(start);
    REQUIRE(start->y > 200.0F);
    const std::vector<Vec2> spots = placeWeaponSpots(map, open, *start, kWeaponSpotSeed);
    REQUIRE(spots.size() == 1);
    CHECK(distanceBetween(*start, spots[0]) >= kStartSpotNearest - kRounding);
    CHECK(distanceBetween(*start, spots[0]) <= kStartSpotNearest + kSidewalkSpotSpacing);

    // Walls in the west and the south leave only the way east.
    CityMap walled = map;
    walled.buildings.push_back(box({295.0F, 197.0F}, {296.0F, 215.0F}));
    walled.buildings.push_back(box({296.0F, 197.0F}, {360.0F, 198.0F}));
    const CollisionMap walledSolids = makeCollisionMap(walled);
    const std::vector<Vec2> east = placeWeaponSpots(walled, walledSolids, *start, kWeaponSpotSeed);
    REQUIRE(east.size() == 1);
    CHECK(east[0].x > start->x);
    CHECK(walledSolids.lengthInside(*start, east[0]) == 0.0F);

    // Walls all around: a spot behind a wall is better than none.
    CityMap closed = walled;
    closed.buildings.push_back(box({304.0F, 198.0F}, {305.0F, 215.0F}));
    const std::vector<Vec2> behind =
        placeWeaponSpots(closed, makeCollisionMap(closed), *start, kWeaponSpotSeed);
    REQUIRE(behind.size() == 1);
    CHECK(distanceBetween(*start, behind[0]) <= kStartSpotNearest + kSidewalkSpotSpacing);
}

TEST_CASE("a city without free sidewalks near the start still gets its other weapon spots") {
    CityMap map = emptyCity(800.0F);
    map.roads.push_back(street({450.0F, 600.0F}, {750.0F, 600.0F})); // in the north-east only
    const CollisionMap solids = makeCollisionMap(map);
    const std::vector<Vec2> spots =
        placeWeaponSpots(map, solids, {100.0F, 100.0F}, kWeaponSpotSeed);
    checkSpots(map, solids, spots);
    REQUIRE(spots.size() == 1);
    CHECK(spots[0].x > 400.0F);
}

TEST_CASE("a city without sidewalks has no weapon spots") {
    CHECK(placeWeaponSpots(emptyCity(800.0F), makeCollisionMap(emptyCity(800.0F)), {400.0F, 400.0F},
                           kWeaponSpotSeed)
              .empty());
    // A city with no size must not divide by zero.
    CHECK(placeWeaponSpots(emptyCity(0.0F), makeCollisionMap(emptyCity(0.0F)), {0.0F, 0.0F},
                           kWeaponSpotSeed)
              .empty());
    // The test scene has no map, so it has none either.
    CHECK(World().weaponSpots().empty());
}

TEST_CASE("a weapon spot sells the gun first, and then ammo") {
    Wallet wallet;
    Weapon weapon;
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::Bought);
    CHECK(weapon.hasGun);
    CHECK(weapon.ammo == 60);
    CHECK(wallet.cash == 100);
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::Bought);
    CHECK(weapon.ammo == 120);
    CHECK(wallet.cash == 60);
    CHECK(wallet.spent == 140);
    CHECK(addsUp(wallet));
}

TEST_CASE("without enough cash a weapon spot sells nothing") {
    Wallet wallet{.startCash = 99};
    Weapon weapon;
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::TooLittleCash);
    CHECK_FALSE(weapon.hasGun);
    CHECK(wallet.cash == 99);

    pickUp(wallet, 1); // now it is exactly the price of the gun
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::Bought);
    CHECK(wallet.cash == 0);

    pickUp(wallet, 39);
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::TooLittleCash);
    CHECK(weapon.ammo == 60);
    CHECK(wallet.cash == 39);
}

TEST_CASE("a weapon spot sells a pack only if all of it fits") {
    Wallet wallet{.startCash = 1000};
    Weapon weapon;
    giveWeapon(weapon, 241); // 60 more would be 301
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::AmmoFull);
    CHECK(weapon.ammo == 241);
    CHECK(wallet.cash == 1000);

    weapon.ammo = 240;
    CHECK(buyGunOrAmmo(wallet, weapon) == BuyAnswer::Bought);
    CHECK(weapon.ammo == 300);
    CHECK(wallet.cash == 960);

    // Full ammo comes before too little cash: more cash would not help.
    Wallet empty{.startCash = 0};
    CHECK(buyGunOrAmmo(empty, weapon) == BuyAnswer::AmmoFull);
}

// This one is skipped by default, because it reads a big file. CTest runs it on
// its own as "weapon_spots_in_the_city" (see tests/CMakeLists.txt). By hand:
//   haganav_tests --no-skip --test-case="weapon spots of the whole city"
TEST_CASE("weapon spots of the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CityProps props = placeCityProps(map);
    const CollisionMap solids = makeCollisionMap(map, props);
    const World world(map, props);
    const std::span<const Vec2> spots = world.weaponSpots();
    REQUIRE_FALSE(spots.empty());
    checkSpots(map, solids, spots);
    CHECK(distanceBetween(world.playerPosition(), spots[0]) <= 30.0F);
    CHECK(solids.lengthInside(world.playerPosition(), spots[0]) == 0.0F);

    const auto start = std::chrono::steady_clock::now();
    const std::vector<Vec2> again =
        placeWeaponSpots(map, solids, world.playerPosition(), kWeaponSpotSeed);
    const auto placed = std::chrono::steady_clock::now();
    CHECK(sameSpots(spots, again));
    MESSAGE(again.size() << " weapon spots placed in "
                         << std::chrono::duration<double, std::milli>(placed - start).count()
                         << " ms");
}
