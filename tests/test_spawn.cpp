#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/player.hpp"
#include "core/spawn.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <optional>
#include <utility>

using namespace haganav::core;

namespace {

const std::filesystem::path kDataDir = HAGANAV_TEST_DATA_DIR;

CityMap sampleMap() {
    MapLoadResult loaded = loadCityMap(kDataDir / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// The shortest distance from p to a road's center line.
float distanceToRoad(const Road& road, Vec2 p) {
    float best = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
        best = std::min(best, distanceBetweenSegments(p, p, road.points[i], road.points[i + 1]));
    }
    return best;
}

// True if p is on the paving of some road's sidewalk: past the curb, but
// not past the sidewalk's outer edge.
bool onSidewalk(const CityMap& map, Vec2 p) {
    for (const Road& road : map.roads) {
        const float sidewalk = streetStyle(road).sidewalk;
        const float d = distanceToRoad(road, p);
        const float half = road.width / 2.0F;
        if (sidewalk > 0.0F && d > half + kCurbWidth && d < half + sidewalk) {
            return true;
        }
    }
    return false;
}

// True if a player at p would stand on a road for cars.
bool onAsphalt(const CityMap& map, Vec2 p) {
    for (const Road& road : map.roads) {
        if (road.drivable && distanceToRoad(road, p) < (road.width / 2.0F) + kPlayerRadius) {
            return true;
        }
    }
    return false;
}

// A box footprint, counter-clockwise.
MapBuilding box(Vec2 min, Vec2 max) {
    MapBuilding b;
    b.height = 6.0F;
    b.footprint = {min, {max.x, min.y}, max, {min.x, max.y}};
    return b;
}

} // namespace

TEST_CASE("on the sample map, the spawn point is on a sidewalk and touches no solid") {
    const CityMap map = sampleMap();
    const CollisionMap solids = makeCollisionMap(map);
    const std::optional<Vec2> spot = findSpawnPoint(map, solids, {0.0F, 0.0F});
    REQUIRE(spot);
    CHECK(onSidewalk(map, *spot));
    CHECK_FALSE(onAsphalt(map, *spot));
    CHECK_FALSE(solids.overlaps(*spot, kSpawnClearance));

    // Worked out by hand: Herzl Street (primary, 12 m wide) runs along
    // y = 0 and has 3.2 m sidewalks. The middle of the paving past the curb
    // is 6 + (0.35 + 3.2) / 2 = 7.775 m from its center line. The north
    // side at x = 0 lies on the side street's asphalt, so the south side
    // wins. The side street's own sidewalk spots nearest the origin lie on
    // Herzl Street's asphalt, so they are skipped too.
    CHECK(spot->x == doctest::Approx(0.0F));
    CHECK(spot->y == doctest::Approx(-7.775F));

    // A city world starts the player there.
    const World world(map);
    CHECK(world.playerPosition().x == doctest::Approx(spot->x));
    CHECK(world.playerPosition().y == doctest::Approx(spot->y));
    CHECK(world.checkInvariants().empty());
}

TEST_CASE("the spawn point is the same every time") {
    const CityMap map = sampleMap();
    const CollisionMap solids = makeCollisionMap(map);
    const std::optional<Vec2> a = findSpawnPoint(map, solids, {30.0F, 20.0F});
    const std::optional<Vec2> b = findSpawnPoint(map, solids, {30.0F, 20.0F});
    REQUIRE(a);
    REQUIRE(b);
    // Exact equality on purpose: the same inputs must give the same bits.
    CHECK(a->x == b->x);
    CHECK(a->y == b->y);
}

TEST_CASE("a building on the closest sidewalk spot moves the spawn to the next free one") {
    CityMap map = sampleMap();
    // A kiosk that covers the spot found above, and the spots next to it.
    map.buildings.push_back(box({-5.0F, -12.0F}, {5.0F, -7.0F}));
    const CollisionMap solids = makeCollisionMap(map);
    const std::optional<Vec2> spot = findSpawnPoint(map, solids, {0.0F, 0.0F});
    REQUIRE(spot);
    CHECK(onSidewalk(map, *spot));
    CHECK_FALSE(onAsphalt(map, *spot));
    CHECK_FALSE(solids.overlaps(*spot, kSpawnClearance));
    CHECK_FALSE((spot->x == doctest::Approx(0.0F) && spot->y == doctest::Approx(-7.775F)));
}

TEST_CASE("walls, trunks and poles count as solid for the spawn") {
    const CityMap map = sampleMap();
    SUBCASE("a lamp pole on the closest sidewalk spot moves the spawn") {
        CityProps props;
        props.lamps.push_back(StreetLamp{{0.0F, -7.775F}, {0.0F, 1.0F}});
        const CollisionMap solids = makeCollisionMap(map, props);
        const std::optional<Vec2> spot = findSpawnPoint(map, solids, {0.0F, 0.0F});
        REQUIRE(spot);
        CHECK_FALSE(solids.overlaps(*spot, kSpawnClearance));
        CHECK_FALSE((spot->x == doctest::Approx(0.0F) && spot->y == doctest::Approx(-7.775F)));
    }
    SUBCASE("with the map's own props, the world starts the player clear of all of them") {
        const CityProps props = placeCityProps(map);
        const World world(map, props);
        REQUIRE(world.solids().has_value());
        CHECK_FALSE(world.solids()->overlaps(world.playerPosition(), kSpawnClearance));
        CHECK(onSidewalk(map, world.playerPosition()));
        CHECK(world.checkInvariants().empty());
    }
}

TEST_CASE("no sidewalk within the search radius gives no spawn point") {
    const CityMap map = sampleMap();
    const CollisionMap solids = makeCollisionMap(map);
    // Every sidewalk of the sample map is far more than 300 m from here.
    CHECK_FALSE(findSpawnPoint(map, solids, {5000.0F, 5000.0F}));

    // A map whose only road is a footway has no sidewalk spots at all.
    CityMap paths = map;
    paths.roads.erase(paths.roads.begin(), paths.roads.begin() + 2);
    REQUIRE(paths.roads.size() == 1);
    CHECK_FALSE(findSpawnPoint(paths, solids, {0.0F, 0.0F}));

    // A broken point finds nothing.
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    CHECK_FALSE(findSpawnPoint(map, solids, {kNaN, 0.0F}));
}

TEST_CASE("findFreeSpot keeps a free point and moves a blocked one just outside") {
    CollisionMap solids({-50.0F, -50.0F}, {50.0F, 50.0F});
    solids.addPolygon(box({0.0F, 0.0F}, {10.0F, 10.0F}).footprint);
    const SpotBlocked blocked = [&solids](Vec2 p) { return solids.overlaps(p, kSpawnClearance); };

    const std::optional<Vec2> free = findFreeSpot({-20.0F, 5.0F}, blocked);
    REQUIRE(free);
    CHECK(free->x == -20.0F);
    CHECK(free->y == 5.0F);

    // From a point 1 m inside the west wall, the closest free spot is just
    // west of that wall: about 1 m + the clearance away.
    const std::optional<Vec2> moved = findFreeSpot({1.0F, 5.0F}, blocked);
    REQUIRE(moved);
    CHECK_FALSE(blocked(*moved));
    const float distance = std::hypot(moved->x - 1.0F, moved->y - 5.0F);
    CHECK(distance > 1.0F + kSpawnClearance);
    // Touching counts as blocked, so the answer can be one step farther out.
    // The extra 1 mm allows for rounding in sin() and cos().
    CHECK(distance <= 1.0F + kSpawnClearance + kFreeSpotStep + 0.001F);
    CHECK(moved->x < 0.0F);
}

TEST_CASE("findFreeSpot gives up when nothing is free or the point is broken") {
    const SpotBlocked always = [](Vec2) { return true; };
    CHECK_FALSE(findFreeSpot({0.0F, 0.0F}, always));
    const SpotBlocked never = [](Vec2) { return false; };
    constexpr float kInf = std::numeric_limits<float>::infinity();
    CHECK_FALSE(findFreeSpot({kInf, 0.0F}, never));
}

TEST_CASE("placeStartPlayer moves the player out of a building") {
    SUBCASE("no --player-at keeps the normal start") {
        World world;
        CHECK_FALSE(placeStartPlayer(world, std::nullopt));
        CHECK(world.playerPosition().x == kTestPlayerStart.x);
        CHECK(world.playerPosition().y == kTestPlayerStart.y);
    }
    SUBCASE("a free point is used as given") {
        World world;
        CHECK_FALSE(placeStartPlayer(world, Vec2{5.0F, -3.0F}));
        CHECK(world.playerPosition().x == 5.0F);
        CHECK(world.playerPosition().y == -3.0F);
        // The camera follows the player, so it jumps along.
        CHECK(world.cameraFocus().x == 5.0F);
        CHECK(world.previousCameraFocus().x == 5.0F);
        CHECK(world.checkInvariants().empty());
    }
    SUBCASE("a point inside a test scene box moves to a free spot") {
        World world;
        const Vec2 inside = world.buildings()[0].center;
        REQUIRE(world.touchesSolid(inside, 0.0F));
        const std::optional<Vec2> moved = placeStartPlayer(world, inside);
        REQUIRE(moved);
        CHECK(world.playerPosition().x == moved->x);
        CHECK(world.playerPosition().y == moved->y);
        CHECK_FALSE(world.touchesSolid(*moved, kSpawnClearance));
        CHECK(world.checkInvariants().empty());
    }
    SUBCASE("a point inside a city building moves to a free spot") {
        World world(sampleMap());
        // The square house is x 10..20, y 5..15. Its center is 5 m from
        // every wall.
        const std::optional<Vec2> moved = placeStartPlayer(world, Vec2{15.0F, 10.0F});
        REQUIRE(moved);
        CHECK_FALSE(world.touchesSolid(*moved, kSpawnClearance));
        const float distance = std::hypot(moved->x - 15.0F, moved->y - 10.0F);
        CHECK(distance <= 5.0F + kSpawnClearance + kFreeSpotStep + 0.001F);
        CHECK(world.checkInvariants().empty());
    }
    SUBCASE("a point outside the area moves inside it") {
        World world(sampleMap());
        const std::optional<Vec2> moved = placeStartPlayer(world, Vec2{1000.0F, 0.0F});
        REQUIRE(moved);
        CHECK(moved->x < world.areaMax().x);
        CHECK(moved->x > world.areaMax().x - 1.0F);
        CHECK(world.checkInvariants().empty());
    }
    SUBCASE("a point on a parked car moves to a spot clear of it") {
        for (const bool city : {false, true}) {
            CAPTURE(city);
            // World cannot be copied or moved, so build it in place.
            std::optional<World> maybeWorld;
            if (city) {
                maybeWorld.emplace(sampleMap());
            } else {
                maybeWorld.emplace();
            }
            World& world = *maybeWorld;
            REQUIRE_FALSE(world.carIsTraffic(0)); // car 0 is a parked car
            // The middle of the car: free of walls, but not of the car.
            const Vec2 onCar = world.carPosition(0);
            REQUIRE_FALSE(world.touchesSolid(onCar, kSpawnClearance));
            const std::optional<Vec2> moved = placeStartPlayer(world, onCar);
            REQUIRE(moved);
            CHECK_FALSE(world.touchesCar(*moved, kSpawnClearance));
            CHECK_FALSE(world.touchesSolid(*moved, kSpawnClearance));
            // The closest free spot is just past the car's side.
            const float distance = std::hypot(moved->x - onCar.x, moved->y - onCar.y);
            CHECK(distance <= kCarHalfSize.y + kSpawnClearance + kFreeSpotStep + 0.001F);
            CHECK(world.checkInvariants().empty());
        }
    }
}
