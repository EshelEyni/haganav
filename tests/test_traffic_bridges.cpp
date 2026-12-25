// Where two streets cross on a bridge, their lanes share no node of the road
// graph. The game is flat, so the cars must take turns there (#318). See
// "Streets that cross on a bridge" in junctions.hpp.

#include "core/camera_rig.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/junctions.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kHalf = 100.0F;      // half the length of each of the two streets
constexpr float kCityHalf = 1000.0F; // the bounds reach far past the streets

enum Node : std::size_t { kWest, kEast, kNorth, kSouth };

// One long street in the shape of an 8. It runs east from kWest to kEast,
// round a big block to kNorth, south to kSouth, and round another big block
// back to kWest. So its first part and its third part cross at (0, 0), and
// they share no node there: one runs over the other on a bridge.
//
// `tilt` turns the third part, in degrees: 0 for a right angle.
CityMap bridgeCity(float tilt = 0.0F) {
    CityMap map;
    map.attribution = "Map data (c) OpenStreetMap contributors, ODbL";
    map.city.boundsMin = {-kCityHalf, -kCityHalf};
    map.city.boundsMax = {kCityHalf, kCityHalf};
    const float angle = (90.0F - tilt) * std::numbers::pi_v<float> / 180.0F;
    const Vec2 north{kHalf * std::cos(angle), kHalf * std::sin(angle)};
    map.graph.nodes = {{-kHalf, 0.0F}, {kHalf, 0.0F}, north, scaled(north, -1.0F)};
    const auto road = [&map](std::size_t from, std::size_t to, const std::vector<Vec2>& between) {
        Road street;
        street.kind = "residential";
        street.drivable = true;
        street.width = 6.0F; // too narrow to park, and wide enough to pass
        street.points.push_back(map.graph.nodes[from]);
        street.points.insert(street.points.end(), between.begin(), between.end());
        street.points.push_back(map.graph.nodes[to]);
        float length = 0.0F;
        for (std::size_t k = 1; k < street.points.size(); ++k) {
            length += lengthOf(sub(street.points[k], street.points[k - 1]));
        }
        const std::size_t index = map.roads.size();
        map.graph.edges.push_back({from, to, length, index});
        map.graph.edges.push_back({to, from, length, index});
        map.roads.push_back(std::move(street));
    };
    constexpr float kFar = 1.5F * kHalf;
    road(kWest, kEast, {});
    road(kEast, kNorth, {{kFar, 0.0F}, {kFar, kFar}, {north.x, kFar}});
    road(kNorth, kSouth, {});
    road(kSouth, kWest, {{-north.x, -kFar}, {-kFar, -kFar}, {-kFar, 0.0F}});
    return map;
}

// The edges of bridgeCity(), in the order that it adds them.
constexpr std::size_t kEastbound = 0;
constexpr std::size_t kWestbound = 1;
constexpr std::size_t kSouthbound = 4;
constexpr std::size_t kNorthbound = 5;
constexpr std::array kCrossingLanes{kEastbound, kWestbound, kSouthbound, kNorthbound};

Routes routesOf(const CityMap& map) {
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, makeCollisionMap(map, {}), kCarHalfSize, kParkedCarSeed);
    return {map, buildLanes(map, parked, kCarHalfSize)};
}

// Clears the streets of AI cars and people, and puts the player out of the
// way. The camera stays so high up that new ones appear only far outside the
// two streets.
void quiet(World& world) {
    world.setFreeCamera(true);
    world.placePlayer({-kHalf, kHalf});
    world.update(InputState{});
    world.placeCamera({kCityHalf, kCityHalf}, kCameraMaxDistance);
    world.update(InputState{});
    world.placeCamera({0.0F, 0.0F}, kCameraMaxDistance);
    world.update(InputState{});
    REQUIRE(world.activeTrafficCount() == 0);
}

TurnedBox carBox(const World& world, std::size_t car) {
    return {world.carPosition(car), kCarHalfSize, world.carHeading(car)};
}

// One step. Every broken rule fails the test.
void stepChecked(World& world) {
    world.update(InputState{});
    const std::vector<std::string> broken = world.checkInvariants();
    CAPTURE(broken);
    REQUIRE(broken.empty());
}

std::size_t startCar(World& world, std::size_t edge, float station) {
    const std::optional<std::size_t> car = world.startTrafficCar(edge, station, 1);
    REQUIRE(car);
    return *car;
}

} // namespace

TEST_CASE("each pair of lanes that cross with no shared node gets a tight zone") {
    const CityMap map = bridgeCity();
    const Routes routes = routesOf(map);
    const JunctionZones zones(map, routes);

    // Two lanes each way make four pairs. No other spot needs a zone.
    REQUIRE(zones.zones().size() == 4);
    for (const JunctionZone& zone : zones.zones()) {
        CHECK(zone.tight);
        CHECK(zone.noPassing());
        CHECK(lengthOf(zone.center) < 3.0F); // each lane lies 1.5 m from its street's middle
    }
    for (const std::size_t node : {kWest, kEast, kNorth, kSouth}) {
        CHECK_FALSE(zones.zoneOf(node));
    }
    // New AI cars keep this far from every zone (see Traffic::spawn()).
    CHECK(zones.contains({-12.0F, -1.5F}, kStopLineGap + kCarHalfSize.x));

    // Every lane of the two streets lists the zones, in its driving order.
    for (const std::size_t lane : kCrossingLanes) {
        CAPTURE(lane);
        REQUIRE(zones.bendsOf(lane).size() == 4);
        const std::vector<PathPoint> path = lanePath(routes, lane);
        float last = 0.0F;
        for (const std::size_t zone : zones.bendsOf(lane)) {
            const auto at = closestOnPath(path, zones.zones()[zone].center);
            REQUIRE(at);
            CHECK(at->distance >= last);
            last = at->distance;
        }
    }
    // The streets around the blocks cross nothing.
    CHECK(zones.bendsOf(2).empty());
    CHECK(zones.bendsOf(6).empty());
}

TEST_CASE("no arm is minor where two streets cross on a bridge") {
    CityMap map = bridgeCity();
    map.roads[2].kind = "primary"; // the street from north to south
    const JunctionZones zones(map, routesOf(map));
    REQUIRE(zones.rankOf(kSouthbound) > zones.rankOf(kEastbound));
    REQUIRE_FALSE(zones.zones().empty());
    for (const JunctionZone& zone : zones.zones()) {
        CHECK(zone.topRank == zones.rankOf(kEastbound));
    }
}

TEST_CASE("lanes that meet at a shared node get no bridge zone") {
    // The same two streets, but with a node where they cross: a junction.
    CityMap map = bridgeCity();
    const std::size_t center = map.graph.nodes.size();
    map.graph.nodes.push_back({0.0F, 0.0F});
    for (const std::size_t road : {std::size_t{0}, std::size_t{2}}) {
        std::vector<Vec2>& points = map.roads[road].points;
        points.insert(points.begin() + 1, {0.0F, 0.0F});
        // Each edge now ends at the node, and a new one goes on from there.
        for (const std::size_t e : {2 * road, (2 * road) + 1}) {
            RoadEdge& edge = map.graph.edges[e];
            edge.length = kHalf;
            const std::size_t end = std::exchange(edge.to, center);
            map.graph.edges.push_back({center, end, kHalf, road});
        }
    }
    const JunctionZones zones(map, routesOf(map));
    CHECK(zones.zones().size() == 1);
    CHECK(zones.zoneOf(center));
    for (std::size_t e = 0; e < map.graph.edges.size(); ++e) {
        CAPTURE(e);
        CHECK(zones.bendsOf(e).empty());
    }
}

TEST_CASE("two cars that meet where streets cross on a bridge take turns, and never touch") {
    // Without a zone there, neither car sees the other one in time: it comes
    // from the side. The second car starts a little farther back each time,
    // so the two cars come close in every way they can.
    for (const float tilt : {0.0F, 25.0F, 50.0F}) {
        const CityMap map = bridgeCity(tilt);
        for (const std::size_t other : {kSouthbound, kNorthbound}) {
            for (const float later : {0.0F, 2.0F, 4.0F, 6.0F, 10.0F}) {
                CAPTURE(tilt);
                CAPTURE(other);
                CAPTURE(later);
                World world(map);
                quiet(world);
                constexpr float kStart = 40.0F;
                const std::array cars{startCar(world, kEastbound, kStart),
                                      startCar(world, other, kStart - later)};
                std::array<bool, 2> through{};
                for (int step = 0; step < 30 * kSimHz && !(through[0] && through[1]); ++step) {
                    CAPTURE(step);
                    stepChecked(world);
                    REQUIRE_FALSE(boxTouchesBox(carBox(world, cars[0]), carBox(world, cars[1])));
                    const Vec2 a = world.carPosition(cars[0]);
                    const Vec2 b = world.carPosition(cars[1]);
                    through[0] = through[0] || a.x > 25.0F;
                    through[1] = through[1] || (other == kSouthbound ? b.y < -15.0F : b.y > 15.0F);
                }
                CHECK(through[0]);
                CHECK(through[1]);
                CHECK(world.trafficContactSteps() == 0);
            }
        }
    }
}

TEST_CASE("cars from all four sides of a bridge crossing get through") {
    // Four queues of three cars. They must not block each other in a circle.
    const CityMap map = bridgeCity();
    World world(map);
    quiet(world);
    std::vector<std::size_t> cars;
    for (const std::size_t lane : kCrossingLanes) {
        for (const float station : {60.0F, 50.0F, 40.0F}) {
            cars.push_back(startCar(world, lane, station));
        }
    }
    std::vector<bool> through(cars.size(), false);
    for (int step = 0; step < 90 * kSimHz && std::ranges::count(through, false) > 0; ++step) {
        CAPTURE(step);
        stepChecked(world);
        for (std::size_t k = 0; k < cars.size(); ++k) {
            const Vec2 at = world.carPosition(cars[k]);
            const float heading = world.carHeading(cars[k]);
            // Past the crossing, and still on the way out.
            through[k] = through[k] || dot(at, {std::cos(heading), std::sin(heading)}) > 20.0F;
        }
    }
    CHECK(std::ranges::count(through, true) == 12);
    CHECK(world.trafficContactSteps() == 0);
}

TEST_CASE("a car drives around a still car right before a bridge crossing") {
    // The way around the still car swings out toward the oncoming lane. The
    // zones on that lane reach over there. The car may only go there because
    // its own lane lists those zones, too.
    const CityMap map = bridgeCity();
    World world(map);
    quiet(world);
    // An AI car that a crash turned around: it is stranded for good.
    const std::size_t still = startCar(world, kEastbound, 60.0F);
    world.placeCar(still, {-12.0F, -1.5F}, std::numbers::pi_v<float>);
    const std::size_t car = startCar(world, kEastbound, 40.0F);
    bool past = false;
    for (int step = 0; step < 60 * kSimHz && !past; ++step) {
        CAPTURE(step);
        stepChecked(world);
        past = world.carPosition(car).x > 20.0F;
    }
    CHECK(past);
    CHECK(world.trafficContactSteps() == 0);
}

// Every pair of the city's lanes that cross with no shared node, and whether
// both lanes list a zone there. It is skipped by default, because it reads a
// big file. Run it with:
//   haganav_tests --no-skip --test-case="*lanes that cross on a bridge*"
TEST_CASE("list the city's lanes that cross on a bridge" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const std::vector<ParkedCar> parked =
        placeParkedCars(map, solids, kCarHalfSize, kParkedCarSeed);
    const Routes routes(map, buildLanes(map, parked, kCarHalfSize),
                        [&solids](const TurnedBox& box) {
                            return solids.overlapsBox(box, SolidFilter::CarBlockers);
                        });
    const JunctionZones zones(map, routes);
    struct LaneLine {
        std::size_t edge = 0;
        std::vector<Vec2> points;
        GrowingBox box;
    };
    std::vector<LaneLine> lanes;
    for (std::size_t e = 0; e < routes.edges().size(); ++e) {
        if (routes.usable(e)) {
            LaneLine lane{.edge = e};
            for (const PathPoint& p : lanePath(routes, e)) {
                lane.points.push_back(p.point);
                lane.box.add(p.point);
            }
            lanes.push_back(std::move(lane));
        }
    }
    std::size_t crossing = 0;
    std::size_t bare = 0; // no zone that both lanes list
    for (std::size_t a = 0; a < lanes.size(); ++a) {
        for (std::size_t b = a + 1; b < lanes.size(); ++b) {
            const RoadEdge& one = routes.edges()[lanes[a].edge];
            const RoadEdge& two = routes.edges()[lanes[b].edge];
            if (one.from == two.from || one.from == two.to || one.to == two.from ||
                one.to == two.to || !lanes[a].box.overlaps(lanes[b].box) ||
                trackGap(lanes[a].points, lanes[b].points) > 0.0F) {
                continue;
            }
            ++crossing;
            // The first point of the one lane right at the other lane.
            const Vec2 at = *std::ranges::min_element(lanes[a].points, {}, [&](Vec2 p) {
                return trackGap(std::vector<Vec2>{p}, lanes[b].points);
            });
            const std::vector<std::size_t> here = zones.zonesAt(at);
            const bool covered = std::ranges::any_of(here, [&](std::size_t z) {
                return std::ranges::count(zones.bendsOf(lanes[a].edge), z) > 0 &&
                       std::ranges::count(zones.bendsOf(lanes[b].edge), z) > 0;
            });
            bare += covered ? 0 : 1;
            MESSAGE("lanes " << lanes[a].edge << " and " << lanes[b].edge << " cross at (" << at.x
                             << ", " << at.y << ")" << (covered ? "" : ", with no zone"));
        }
    }
    MESSAGE(crossing << " pairs of lanes cross on a bridge, " << bare << " of them with no zone");
    CHECK(crossing > 0);
    CHECK(bare == 0);
}
