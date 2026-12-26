#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_props.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/math.hpp"
#include "core/spawn.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr Vec2 kHalfSize{2.2F, 0.9F}; // a life-size car: 4.4 m long, 1.8 m wide
constexpr float kPi = std::numbers::pi_v<float>;

// Every slot gets a car. Then a test sees each rule at work, not the dice.
constexpr ParkingRules kEverySlot{1.0F, kMaxParkedCars};

Road makeRoad(std::string kind, std::vector<Vec2> points, float width, bool oneway = false) {
    Road road;
    road.kind = std::move(kind);
    road.drivable = road.kind != "footway";
    road.width = width;
    road.oneway = oneway;
    road.points = std::move(points);
    return road;
}

// One edge from node `from` to node `to`, along road `road`.
void addEdge(CityMap& map, std::size_t from, std::size_t to, std::size_t road) {
    const Vec2 a = map.graph.nodes[from];
    const Vec2 b = map.graph.nodes[to];
    map.graph.edges.push_back({from, to, std::hypot(b.x - a.x, b.y - a.y), road});
}

void addTwoWay(CityMap& map, std::size_t a, std::size_t b, std::size_t road) {
    addEdge(map, a, b, road);
    addEdge(map, b, a, road);
}

// One straight road, 200 m long, along y = 0. It runs east, or west if
// `eastward` is false. It meets no other road, so its whole curb is legal.
CityMap straightRoad(const std::string& kind, float width, bool oneway = false,
                     bool eastward = true) {
    std::vector<Vec2> points{{-100.0F, 0.0F}, {100.0F, 0.0F}};
    if (!eastward) {
        std::ranges::reverse(points);
    }
    CityMap map;
    map.roads.push_back(makeRoad(kind, points, width, oneway));
    map.graph.nodes = points;
    if (oneway) {
        addEdge(map, 0, 1, 0);
    } else {
        addTwoWay(map, 0, 1, 0);
    }
    return map;
}

// A T junction at (0, 0). An 8 m tertiary road runs east-west through it
// (road 0). A 6.5 m residential road leaves it to the north (road 1). The
// side road is split into two ways 10 m north of the junction, as OSM often
// does. The split has only 2 arms, so it is not a junction.
CityMap tJunction() {
    CityMap map;
    map.roads.push_back(
        makeRoad("tertiary", {{-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}}, 8.0F));
    map.roads.push_back(makeRoad("residential", {{0.0F, 0.0F}, {0.0F, 10.0F}}, 6.5F));
    map.roads.push_back(makeRoad("residential", {{0.0F, 10.0F}, {0.0F, 100.0F}}, 6.5F));
    map.graph.nodes = {
        {-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F, 0.0F}, {0.0F, 10.0F}, {0.0F, 100.0F}};
    addTwoWay(map, 0, 1, 0);
    addTwoWay(map, 1, 2, 0);
    addTwoWay(map, 1, 3, 1);
    addTwoWay(map, 3, 4, 2);
    return map;
}

// Ten parallel streets, 200 m long and 50 m apart, from y = 0 to y = 450.
CityMap tenStreets() {
    CityMap map;
    for (int i = 0; i < 10; ++i) {
        const float y = 50.0F * static_cast<float>(i);
        const std::size_t node = map.graph.nodes.size();
        map.roads.push_back(makeRoad("residential", {{-100.0F, y}, {100.0F, y}}, 9.9F));
        map.graph.nodes.push_back({-100.0F, y});
        map.graph.nodes.push_back({100.0F, y});
        addTwoWay(map, node, node + 1, map.roads.size() - 1);
    }
    return map;
}

CollisionMap noSolids() {
    return CollisionMap({-500.0F, -500.0F}, {500.0F, 500.0F});
}

std::vector<ParkedCar> park(const CityMap& map, const CollisionMap& solids,
                            const ParkingRules& rules = kEverySlot,
                            std::uint32_t seed = kParkedCarSeed) {
    return placeParkedCars(map, solids, kHalfSize, seed, rules);
}

bool sameCar(const ParkedCar& a, const ParkedCar& b) {
    return a.center.x == b.center.x && a.center.y == b.center.y && a.heading == b.heading &&
           a.look == b.look;
}

bool contains(std::span<const ParkedCar> cars, const ParkedCar& car) {
    return std::ranges::any_of(cars, [&](const ParkedCar& c) { return sameCar(c, car); });
}

// How many of `cars` are not in `others`.
std::ptrdiff_t countMissing(std::span<const ParkedCar> cars, std::span<const ParkedCar> others) {
    return std::ranges::count_if(cars, [&](const ParkedCar& c) { return !contains(others, c); });
}

const ParkedCar& closestCar(std::span<const ParkedCar> cars, Vec2 p) {
    return *std::ranges::min_element(
        cars, {}, [p](const ParkedCar& c) { return lengthOf(sub(c.center, p)); });
}

// How far apart two headings are, from 0 to pi.
float angleGap(float a, float b) {
    return std::abs(std::remainder(a - b, 2.0F * kPi));
}

float distanceToLine(std::span<const Vec2> line, Vec2 p) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
        best = std::min(best, distanceBetweenSegments(p, p, line[i], line[i + 1]));
    }
    return best;
}

// True when two boxes overlap or touch: a corner of one lies in the other, or
// two edges meet. This is a different test from the one the placer uses.
bool boxesTouch(const TurnedBox& a, const TurnedBox& b) {
    const std::array<Vec2, 4> ca = boxCorners(a);
    const std::array<Vec2, 4> cb = boxCorners(b);
    for (std::size_t i = 0; i < 4; ++i) {
        if (distanceToBox(ca[i], b) == 0.0F || distanceToBox(cb[i], a) == 0.0F) {
            return true;
        }
        for (std::size_t j = 0; j < 4; ++j) {
            if (distanceBetweenSegments(ca[i], ca[(i + 1) % 4], cb[j], cb[(j + 1) % 4]) == 0.0F) {
                return true;
            }
        }
    }
    return false;
}

// True if every corner of the box lies on the asphalt of one street that
// allows parking. So the car is not on a sidewalk.
bool onParkingStreet(const CityMap& map, const TurnedBox& box) {
    const std::array<Vec2, 4> corners = boxCorners(box);
    return std::ranges::any_of(map.roads, [&](const Road& road) {
        return allowsParking(road) && std::ranges::all_of(corners, [&](Vec2 p) {
                   return distanceToLine(road.points, p) <= road.width / 2.0F;
               });
    });
}

// The checks every placed car must pass: on a street, clear of the solids,
// and clear of every other car.
void checkCars(std::span<const ParkedCar> cars, const CityMap& map, const CollisionMap& solids) {
    // Two cars farther apart than this cannot touch.
    const float reach = 2.0F * std::hypot(kHalfSize.x, kHalfSize.y);
    for (std::size_t i = 0; i < cars.size(); ++i) {
        const TurnedBox box = parkedCarBox(cars[i], kHalfSize);
        CHECK(isFinite(box.center));
        CHECK_FALSE(solids.overlapsBox(box));
        CHECK(onParkingStreet(map, box));
        for (std::size_t j = i + 1; j < cars.size(); ++j) {
            if (lengthOf(sub(cars[j].center, cars[i].center)) < reach) {
                CHECK_FALSE(boxesTouch(box, parkedCarBox(cars[j], kHalfSize)));
            }
        }
    }
}

} // namespace

TEST_CASE("parking sides follow the road's width and kind") {
    const float width = 2.0F * kHalfSize.y;
    CHECK(parkingSides(makeRoad("residential", {}, 6.6F), width) == 1); // 4.6 m stays open
    CHECK(parkingSides(makeRoad("residential", {}, 9.9F), width) == 2); // 5.9 m stays open
    CHECK(parkingSides(makeRoad("residential", {}, 3.3F), width) == 0);
    CHECK(parkingSides(makeRoad("residential", {}, 3.3F, true), width) == 0);
    CHECK(parkingSides(makeRoad("residential", {}, 5.5F, true), width) == 1);
    CHECK(parkingSides(makeRoad("residential", {}, 7.5F, true), width) == 2);
    for (const char* kind : {"primary", "secondary", "tertiary", "unclassified", "road"}) {
        CHECK(parkingSides(makeRoad(kind, {}, 12.0F), width) == 2);
    }
    for (const char* kind : {"service", "primary_link", "tertiary_link", "living_street",
                             "motorway", "trunk", "footway", "pedestrian"}) {
        CAPTURE(kind);
        CHECK_FALSE(allowsParking(makeRoad(kind, {}, 12.0F)));
        CHECK(parkingSides(makeRoad(kind, {}, 12.0F), width) == 0);
    }
}

TEST_CASE("a 6.6 m two-way road gets cars on one side only, facing the way traffic goes") {
    const CityMap map = straightRoad("residential", 6.6F);
    const CollisionMap solids = noSolids();
    const std::vector<ParkedCar> cars = park(map, solids);
    CHECK(cars.size() == 33); // 200 m of curb in 6 m slots
    REQUIRE_FALSE(cars.empty());
    const bool north = cars.front().center.y > 0.0F;
    for (const ParkedCar& car : cars) {
        CHECK((car.center.y > 0.0F) == north);
        // The car stands 0.2 m from the road's edge: 3.3 - 0.2 - 0.9 = 2.2 m off center.
        CHECK(std::abs(car.center.y) == doctest::Approx(2.2F).epsilon(0.001));
        // Israel drives on the right. On the north side of an east-west road,
        // traffic goes west (pi). On the south side, it goes east (0).
        CHECK(angleGap(car.heading, north ? kPi : 0.0F) < 0.001F);
    }
    checkCars(cars, map, solids);
}

TEST_CASE("a 9.9 m two-way road gets cars on both sides, facing opposite ways") {
    const CityMap map = straightRoad("secondary", 9.9F);
    const CollisionMap solids = noSolids();
    const std::vector<ParkedCar> cars = park(map, solids);
    CHECK(cars.size() == 66);
    int north = 0;
    for (const ParkedCar& car : cars) {
        if (car.center.y > 0.0F) {
            ++north;
            CHECK(angleGap(car.heading, kPi) < 0.001F);
        } else {
            CHECK(angleGap(car.heading, 0.0F) < 0.001F);
        }
    }
    CHECK(north == 33);
    checkCars(cars, map, solids);
}

TEST_CASE("every car on a one-way road faces the way of travel") {
    const CollisionMap solids = noSolids();
    for (const bool eastward : {true, false}) {
        CAPTURE(eastward);
        const CityMap map = straightRoad("residential", 8.0F, true, eastward);
        const std::vector<ParkedCar> cars = park(map, solids);
        CHECK(cars.size() == 66); // 8 m one-way: 4 m stays open with both sides parked
        for (const ParkedCar& car : cars) {
            CHECK(angleGap(car.heading, eastward ? 0.0F : kPi) < 0.001F);
        }
        checkCars(cars, map, solids);
    }
}

TEST_CASE("narrow roads, service roads, links, shared streets and paths get no cars") {
    const CollisionMap solids = noSolids();
    CHECK(park(straightRoad("residential", 3.3F), solids).empty());
    CHECK(park(straightRoad("residential", 3.3F, true), solids).empty());
    for (const char* kind :
         {"service", "footway", "primary_link", "living_street", "trunk", "motorway"}) {
        CAPTURE(kind);
        CHECK(park(straightRoad(kind, 12.0F), solids).empty());
    }
}

TEST_CASE("no car stands within kRedCurbReach of a junction, even past a split way") {
    const CityMap map = tJunction();
    REQUIRE(findJunctions(map.graph, map.roads).size() == 1);
    const CollisionMap solids = noSolids();
    const std::vector<ParkedCar> cars = park(map, solids);
    int alongMain = 0;
    int pastSplit = 0;
    for (const ParkedCar& car : cars) {
        // No part of the car is that close to the junction.
        CHECK(distanceToBox({0.0F, 0.0F}, parkedCarBox(car, kHalfSize)) >= kRedCurbReach - 0.001F);
        if (car.center.y > 10.0F) {
            ++pastSplit; // on the second way, which does not touch the junction
        } else {
            ++alongMain;
        }
    }
    CHECK(alongMain > 0);
    CHECK(pastSplit > 0);
    checkCars(cars, map, solids);
}

TEST_CASE("a building that reaches over the curb blocks the slots it touches") {
    const CityMap map = straightRoad("residential", 9.9F);
    const std::vector<ParkedCar> before = park(map, noSolids());
    // The road's edge is at y = 4.95. The building reaches 0.95 m past it.
    CollisionMap solids = noSolids();
    const std::vector<Vec2> building{{20.0F, 4.0F}, {30.0F, 4.0F}, {30.0F, 15.0F}, {20.0F, 15.0F}};
    solids.addPolygon(building);
    const std::vector<ParkedCar> after = park(map, solids);
    CHECK(after.size() < before.size());
    for (const ParkedCar& car : after) {
        const bool besideBuilding = car.center.y > 0.0F && car.center.x + kHalfSize.x > 20.0F &&
                                    car.center.x - kHalfSize.x < 30.0F;
        CHECK_FALSE(besideBuilding);
    }
    // Every car away from the building keeps its slot.
    for (const ParkedCar& car : before) {
        const bool farAway = car.center.y < 0.0F || std::abs(car.center.x - 25.0F) > 10.0F;
        if (farAway) {
            CHECK(std::ranges::any_of(after, [&](const ParkedCar& kept) {
                return kept.center.x == car.center.x && kept.center.y == car.center.y;
            }));
        }
    }
    checkCars(after, map, solids);
}

TEST_CASE("no car parks across from a building that narrows the street") {
    // Cars park on one side of this street. That leaves 4.6 m open.
    const float width = 6.6F;
    bool oneway = false;
    float poke = 0.0F; // how far the building reaches into the road
    bool blocks = false;
    SUBCASE("the building takes 1 m of the road") {
        poke = 1.0F;
        blocks = true; // 3.6 m is left
    }
    SUBCASE("the building only touches the curb") {
        blocks = false;
    }
    SUBCASE("on a one-way road, 3 m is enough") {
        oneway = true;
        poke = 1.0F;
        blocks = false; // 3.6 m is left
    }
    SUBCASE("a one-way road can be too narrow as well") {
        oneway = true;
        poke = 1.8F;
        blocks = true; // 2.8 m is left
    }
    const CityMap map = straightRoad("residential", width, oneway);
    const std::vector<ParkedCar> before = park(map, noSolids());
    REQUIRE(before.size() == 33);
    // The building stands on the other side of the road than the cars, from
    // x = 0 to x = 8.
    const float other = -before.front().side;
    const float face = other * ((width / 2.0F) - poke);
    const float back = other * 15.0F;
    CollisionMap solids = noSolids();
    const std::vector<Vec2> building{{0.0F, face}, {8.0F, face}, {8.0F, back}, {0.0F, back}};
    solids.addPolygon(building);
    const std::vector<ParkedCar> after = park(map, solids);
    checkCars(after, map, solids);
    // The curb without cars reaches kNarrowReach past both ends of the
    // building. Every other car keeps its slot.
    std::vector<float> expected;
    for (const ParkedCar& car : before) {
        const float x = car.center.x;
        const bool near =
            x + kHalfSize.x + kNarrowReach > 0.0F && x - kHalfSize.x - kNarrowReach < 8.0F;
        if (!blocks || !near) {
            expected.push_back(x);
        }
    }
    REQUIRE(expected.size() >= 25);
    REQUIRE(after.size() == expected.size());
    for (std::size_t i = 0; i < after.size(); ++i) {
        CHECK(after[i].center.x == expected[i]);
    }
}

TEST_CASE("no car parks at a bend, but a road may turn a little") {
    // The road runs east to (0, 0), and turns left there.
    const auto carsAt = [](float degrees) {
        const float angle = degrees * kPi / 180.0F;
        CityMap map = straightRoad("residential", 9.9F);
        map.roads[0].points = {
            {-100.0F, 0.0F}, {0.0F, 0.0F}, {100.0F * std::cos(angle), 100.0F * std::sin(angle)}};
        map.graph.nodes = {map.roads[0].points.front(), map.roads[0].points.back()};
        const std::vector<ParkedCar> cars = park(map, noSolids());
        checkCars(cars, map, noSolids());
        return cars;
    };
    CHECK(carsAt(0.0F).size() == 66);
    CHECK(carsAt(4.0F).size() == 66);
    for (const float degrees : {12.0F, 45.0F, 90.0F}) {
        CAPTURE(degrees);
        const std::vector<ParkedCar> cars = carsAt(degrees);
        // Two or three slots on each side of the road are lost, and no more.
        CHECK(cars.size() >= 60);
        CHECK(cars.size() <= 62);
        const Vec2 onward{std::cos(degrees * kPi / 180.0F), std::sin(degrees * kPi / 180.0F)};
        for (const ParkedCar& car : cars) {
            // How far from the bend the car stands, along its leg of the
            // road. It is behind the bend on the other leg.
            const float along = std::max(-car.center.x, dot(car.center, onward));
            CHECK(along - kHalfSize.x >= kBendReach - 0.01F);
        }
    }
}

TEST_CASE("a lamp pole at the curb blocks the slot beside it") {
    const CityMap map = straightRoad("residential", 9.9F);
    CollisionMap solids = noSolids();
    solids.addCircle({0.0F, 4.95F}, 0.1F); // on the curb line, at the road's edge
    const std::vector<ParkedCar> cars = park(map, solids);
    CHECK(cars.size() == 65); // one slot on the north side is lost
    checkCars(cars, map, solids);
}

TEST_CASE("no car stands across a driveway or on another road") {
    CityMap map = straightRoad("residential", 9.9F);
    // A 5 m driveway leaves the street to the north at x = 0. It is a
    // service road, so the node there is not a junction.
    map.roads.push_back(makeRoad("service", {{0.0F, 0.0F}, {0.0F, 40.0F}}, 5.0F));
    const CollisionMap solids = noSolids();
    const std::vector<ParkedCar> cars = park(map, solids);
    int north = 0;
    for (const ParkedCar& car : cars) {
        if (car.center.y > 0.0F) {
            ++north;
            CHECK(std::abs(car.center.x) - kHalfSize.x > 2.5F); // clear of the driveway
        }
    }
    CHECK(north == 32); // the one slot in the driveway's mouth is lost
    CHECK(cars.size() == 65);
    checkCars(cars, map, solids);
}

TEST_CASE("where two cars would meet, the one placed first keeps its spot") {
    // A hairpin: one 9.9 m road runs east along y = 0, turns, and comes back
    // west along y = 8. The cars on the two inner sides would overlap.
    CityMap map;
    map.roads.push_back(makeRoad(
        "residential", {{-100.0F, 0.0F}, {100.0F, 0.0F}, {100.0F, 8.0F}, {-100.0F, 8.0F}}, 9.9F));
    map.graph.nodes = {{-100.0F, 0.0F}, {-100.0F, 8.0F}};
    addTwoWay(map, 0, 1, 0);
    const CollisionMap solids = noSolids();
    const std::vector<ParkedCar> cars = park(map, solids);
    int innerSouth = 0; // the left side of the first leg: placed first
    int innerNorth = 0; // the left side of the second leg
    for (const ParkedCar& car : cars) {
        if (std::abs(car.center.y - 3.85F) < 0.01F) {
            ++innerSouth;
        } else if (std::abs(car.center.y - 4.15F) < 0.01F) {
            ++innerNorth;
        }
    }
    CHECK(innerSouth > 20);
    CHECK(innerNorth == 0);
    checkCars(cars, map, solids);
}

TEST_CASE("the cap holds, and the kept cars spread over the whole map") {
    const CityMap map = tenStreets();
    const CollisionMap solids = noSolids();
    const std::vector<ParkedCar> all = park(map, solids);
    REQUIRE(all.size() == 660);
    const std::vector<ParkedCar> capped = park(map, solids, ParkingRules{1.0F, 60});
    CHECK(capped.size() == 60);
    // The kept cars come from the full list, in the same order.
    std::size_t next = 0;
    for (const ParkedCar& car : capped) {
        while (next < all.size() &&
               (all[next].center.x != car.center.x || all[next].center.y != car.center.y)) {
            ++next;
        }
        CHECK(next < all.size());
        ++next;
    }
    // They spread over the map, not just the first streets in the file.
    std::array<int, 10> perStreet{};
    for (const ParkedCar& car : capped) {
        const auto street = static_cast<std::size_t>(std::lround((car.center.y) / 50.0F));
        ++perStreet.at(street);
    }
    CHECK(std::ranges::count(perStreet, 0) <= 1);
    CHECK(perStreet.back() + perStreet[8] > 0);
    CHECK(perStreet.front() + perStreet[1] > 0);
    checkCars(capped, map, solids);
}

TEST_CASE("under the cap, one lost place changes at most one other parked car") {
    const CityMap map = tenStreets();
    const std::vector<ParkedCar> all = park(map, noSolids());
    REQUIRE(all.size() == 660);
    constexpr Vec2 kStart{0.0F, 100.0F};
    for (const std::optional<Vec2> start : {std::optional<Vec2>{}, std::optional<Vec2>{kStart}}) {
        const std::vector<ParkedCar> kept = keepUnderCap(all, 60, start);
        REQUIRE(kept.size() == 60);
        // Take each kept car out of the list, one at a time. The next in line
        // takes its place, and nobody else moves.
        for (const ParkedCar& lost : kept) {
            std::vector<ParkedCar> fewer = all;
            std::erase_if(fewer, [&](const ParkedCar& c) { return sameCar(c, lost); });
            REQUIRE(fewer.size() == all.size() - 1);
            const std::vector<ParkedCar> now = keepUnderCap(fewer, 60, start);
            CHECK(now.size() == 60);
            CHECK(countMissing(kept, now) == 1); // only the lost car itself
            CHECK(countMissing(now, kept) == 1); // only the car that came in for it
        }
        // Without a car that the cap left out anyway, nothing changes.
        std::vector<ParkedCar> fewer = all;
        const auto unused =
            std::ranges::find_if(fewer, [&](const ParkedCar& c) { return !contains(kept, c); });
        REQUIRE(unused != fewer.end());
        fewer.erase(unused);
        CHECK(std::ranges::equal(keepUnderCap(fewer, 60, start), kept, sameCar));
    }

    // The same through the whole placement: a pole at the curb takes a place.
    const ParkingRules rules{.slotChance = 1.0F, .maxCars = 60, .start = kStart};
    const std::vector<ParkedCar> before = park(map, noSolids(), rules);
    CollisionMap onePole = noSolids();
    onePole.addCircle(before[30].center, 0.1F);
    const std::vector<ParkedCar> after = park(map, onePole, rules);
    CHECK(after.size() == 60);
    CHECK_FALSE(contains(after, before[30]));
    CHECK(countMissing(before, after) == 1);
    CHECK(countMissing(after, before) == 1);
}

TEST_CASE("the cap keeps the car closest to the start") {
    const std::vector<ParkedCar> all = park(tenStreets(), noSolids());
    int wouldBeLost = 0;
    for (int i = 0; i < 20; ++i) {
        const Vec2 start{-95.0F + (10.0F * static_cast<float>(i)), 20.0F * static_cast<float>(i)};
        CAPTURE(i);
        const ParkedCar& closest = closestCar(all, start);
        CHECK(contains(keepUnderCap(all, 60, start), closest));
        if (!contains(keepUnderCap(all, 60, std::nullopt), closest)) {
            ++wouldBeLost;
        }
        // Even a cap of one car keeps it.
        const std::vector<ParkedCar> one = keepUnderCap(all, 1, start);
        REQUIRE(one.size() == 1);
        CHECK(sameCar(one.front(), closest));
    }
    CHECK(wouldBeLost > 10); // so the start really makes a difference here

    // A start that is not a number counts as no start. Every distance to it is
    // NaN, and then a search for the closest car gives the first one in the
    // list. So put a car first that the cap leaves out.
    std::vector<ParkedCar> lostFirst = all;
    const std::vector<ParkedCar> kept = keepUnderCap(all, 60, std::nullopt);
    const auto lost =
        std::ranges::find_if(lostFirst, [&](const ParkedCar& c) { return !contains(kept, c); });
    REQUIRE(lost != lostFirst.end());
    std::iter_swap(lostFirst.begin(), lost);
    const std::vector<ParkedCar> plain = keepUnderCap(lostFirst, 60, std::nullopt);
    REQUIRE_FALSE(contains(plain, lostFirst.front()));
    CHECK(
        std::ranges::equal(keepUnderCap(lostFirst, 60, Vec2{std::nanf(""), 0.0F}), plain, sameCar));
    // With room for all cars, every car stays.
    CHECK(keepUnderCap(all, all.size(), std::nullopt).size() == all.size());
    CHECK(keepUnderCap({}, 60, Vec2{}).empty());
}

TEST_CASE("the same map and seed give the same cars, in the same order") {
    const CityMap map = tJunction();
    const CollisionMap solids = noSolids();
    const ParkingRules rules; // the game's defaults
    const std::vector<ParkedCar> a = park(map, solids, rules, 7);
    const std::vector<ParkedCar> b = park(map, solids, rules, 7);
    REQUIRE(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        CHECK(a[i].center.x == b[i].center.x);
        CHECK(a[i].center.y == b[i].center.y);
        CHECK(a[i].heading == b[i].heading);
        CHECK(a[i].look == b[i].look);
    }
    // Another seed picks other slots or other looks.
    const std::vector<ParkedCar> c = park(map, solids, kEverySlot, 8);
    const std::vector<ParkedCar> d = park(map, solids, kEverySlot, 7);
    REQUIRE(c.size() == d.size()); // every slot is taken either way
    CHECK_FALSE(std::ranges::equal(
        c, d, [](const ParkedCar& x, const ParkedCar& y) { return x.look == y.look; }));
}

TEST_CASE("each parked car names its road and the side of the road it stands on") {
    SUBCASE("a road wide enough for both sides") {
        // The points run east, so the left of the point order is north.
        const std::vector<ParkedCar> cars = park(straightRoad("residential", 9.9F), noSolids());
        REQUIRE_FALSE(cars.empty());
        for (const ParkedCar& car : cars) {
            CHECK(car.road == 0);
            CHECK(car.side == (car.center.y > 0.0F ? 1.0F : -1.0F));
        }
        CHECK(std::ranges::any_of(cars, [](const ParkedCar& car) { return car.side > 0.0F; }));
        CHECK(std::ranges::any_of(cars, [](const ParkedCar& car) { return car.side < 0.0F; }));
    }
    SUBCASE("the T junction: road 0 runs east, roads 1 and 2 run north") {
        const std::vector<ParkedCar> cars = park(tJunction(), noSolids());
        REQUIRE_FALSE(cars.empty());
        for (const ParkedCar& car : cars) {
            if (std::abs(car.center.y) < 4.0F) {
                CHECK(car.road == 0);
                CHECK(car.side == (car.center.y > 0.0F ? 1.0F : -1.0F));
            } else {
                // Road 1 ends 10 m north of the junction, where road 2 starts.
                CHECK(car.road == (car.center.y < 10.0F ? 1U : 2U));
                // The left of a road that runs north is west.
                CHECK(car.side == (car.center.x < 0.0F ? 1.0F : -1.0F));
            }
        }
    }
}

TEST_CASE("a broken car size or an empty map gives no cars") {
    const CityMap map = straightRoad("residential", 9.9F);
    const CollisionMap solids = noSolids();
    CHECK(placeParkedCars(map, solids, {0.0F, 0.9F}, 1, kEverySlot).empty());
    CHECK(placeParkedCars(map, solids, {2.2F, std::nanf("")}, 1, kEverySlot).empty());
    CHECK(placeParkedCars(map, solids, kHalfSize, 1, ParkingRules{0.0F, 100}).empty());
    CHECK(placeParkedCars(map, solids, kHalfSize, 1, ParkingRules{1.0F, 0}).empty());
    CHECK(placeParkedCars(CityMap{}, solids, kHalfSize, 1, kEverySlot).empty());
}

TEST_CASE("the sample map gets parked cars, and every one passes the checks") {
    const MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    for (const ParkingRules& rules : {ParkingRules{}, kEverySlot}) {
        const std::vector<ParkedCar> cars = park(map, solids, rules);
        CHECK_FALSE(cars.empty());
        for (const ParkedCar& car : cars) {
            // The sample map's one junction is at (0, 0).
            CHECK(distanceToBox({0.0F, 0.0F}, parkedCarBox(car, kHalfSize)) >=
                  kRedCurbReach - 0.001F);
        }
        checkCars(cars, map, solids);
    }
}

// A timing check for the real city. It is skipped by default, because it
// reads a big file and its time depends on the machine. Run it with:
//   haganav_tests --no-skip --test-case="*whole city*"
TEST_CASE("time parked car placement for the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const auto start = std::chrono::steady_clock::now();
    const std::vector<ParkedCar> cars = placeParkedCars(map, solids, kHalfSize, kParkedCarSeed);
    const auto placed = std::chrono::steady_clock::now();
    const std::vector<ParkedCar> uncapped = placeParkedCars(
        map, solids, kHalfSize, kParkedCarSeed, ParkingRules{ParkingRules{}.slotChance, 1000000});
    const double ms = std::chrono::duration<double, std::milli>(placed - start).count();
    MESSAGE(cars.size() << " parked cars (" << uncapped.size() << " before the cap) placed in "
                        << ms << " ms");
    CHECK(cars.size() <= kMaxParkedCars);
    checkCars(cars, map, solids);

    // A new player finds a car close to the default start (#327).
    const std::optional<Vec2> spot = findSpawnPoint(map, solids, {0.0F, 0.0F});
    REQUIRE(spot);
    const std::vector<ParkedCar> inGame =
        placeParkedCars(map, solids, kHalfSize, kParkedCarSeed, ParkingRules{.start = spot});
    const float distance = lengthOf(sub(closestCar(inGame, *spot).center, *spot));
    MESSAGE("the closest parked car is " << distance << " m from the start");
    CHECK(distance <= 30.0F);
}

// How many of the paths of AI cars in the city run through a parked car. It
// is skipped by default, because it reads a big file. Run it with:
//   haganav_tests --no-skip --test-case="*through a parked car*"
TEST_CASE("count the city's paths that run through a parked car" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const CityMap& map = *loaded.map;
    const CollisionMap solids = makeCollisionMap(map, placeCityProps(map));
    const ParkingRules rules{.start = findSpawnPoint(map, solids, {0.0F, 0.0F})};
    // Each seed parks the cars in other slots. Seed 1 is the game's.
    for (const std::uint32_t seed : {kParkedCarSeed, 2U, 3U}) {
        const std::vector<ParkedCar> cars = placeParkedCars(map, solids, kCarHalfSize, seed, rules);
        const Routes routes(map, buildLanes(map, cars, kCarHalfSize),
                            [&solids](const TurnedBox& box) {
                                return solids.overlapsBox(box, SolidFilter::CarBlockers);
                            });
        const float reach = 2.0F * std::hypot(kCarHalfSize.x, kCarHalfSize.y);
        std::size_t paths = 0;
        std::size_t through = 0;
        const auto count = [&](std::span<const PathPoint> path) {
            ++paths;
            for (std::size_t i = 0; i < path.size(); ++i) {
                const Vec2 along = sub(path[std::min(i + 1, path.size() - 1)].point,
                                       path[i == 0 ? 0 : i - 1].point);
                const TurnedBox box{path[i].point, kCarHalfSize, std::atan2(along.y, along.x)};
                const bool hit = std::ranges::any_of(cars, [&](const ParkedCar& car) {
                    return lengthOf(sub(car.center, box.center)) < reach &&
                           boxesTouch(box, parkedCarBox(car, kCarHalfSize));
                });
                if (hit) {
                    ++through;
                    return;
                }
            }
        };
        for (std::size_t e = 0; e < routes.edges().size(); ++e) {
            if (!routes.usable(e)) {
                continue;
            }
            count(lanePath(routes, e));
            for (const WayOn& way : routes.waysOn(e)) {
                if (routes.usable(way.to)) {
                    count(turnPath(routes, e, way.to, way.through));
                }
            }
        }
        MESSAGE("seed " << seed << ": of " << paths << " paths, " << through
                        << " run through one of " << cars.size() << " parked cars");
        CHECK(through <= 1);
    }
}
