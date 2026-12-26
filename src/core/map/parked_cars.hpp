#pragma once

// Parked cars: where they stand along a city's curbs, from the map alone.
// The rules come from the Cars section of docs/art-direction.md:
//
// - Cars park in the road, along the curb of a city street.
// - Israel drives on the right. So a car's nose points the way traffic moves
//   on its side of the road. On a one-way road, every car points the way of
//   travel.
// - Never at a red-white curb (near a junction), never on a sidewalk, and
//   never so many that the road is blocked.
//
// The rules name no city, so every city gets its cars the same way. A fixed
// seed and no clock make the result the same on every run.
//
// This is pure logic with no raylib. It only picks the spots. Putting the
// cars into the world is a separate step.

#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace haganav::core {

// The parked cars come from this seed, so they stand in the same spots every run.
inline constexpr std::uint32_t kParkedCarSeed = 1;

// The most parked cars in one city. More cars cost frame time, and a city
// full of cars does not look better.
inline constexpr std::size_t kMaxParkedCars = 3000;

// Sizes, in meters.
inline constexpr float kParkingSlotLength = 6.0F; // one parking spot along the curb
inline constexpr float kCurbPerParkedCar = 40.0F; // about one car per this much legal curb
inline constexpr float kParkedCarCurbGap = 0.2F;  // between a car's side and the road's edge

// The road width that must stay open beside the parked cars, in meters.
// A two-way road needs room for two cars to pass slowly. A one-way road
// needs one lane.
inline constexpr float kMinOpenWidthTwoWay = 4.5F;
inline constexpr float kMinOpenWidthOneWay = 3.0F;

// --- Where a car would block the street (#322) ------------------------------------
// The width alone does not tell how much room is left. Two things take more.
//
// 1. A building. In the map data, some buildings and garden walls reach into
// the road. The traffic swings around them, toward the other side. A car
// parked on that other side then stands in the way. So no such wall may
// stand in the open width beside a parked car, nor in the open width of the
// road up to kNarrowReach before and after the car. The traffic needs that
// far to swing back.
//
// 2. A bend. On a 6.5 m street with one parked side, a car in its lane has
// 0.2 m of room on each side. In a bend, that is not enough: a car is long
// and straight, so it cuts the bend, and so does the line it drives. So the
// road must run nearly straight beside a parked car, and for kBendReach
// before and after it. It may turn by kParkingBendDegrees there, and no more.
//
// In Rosh HaAyin, 23 paths of AI cars ran through a parked car before these
// rules: one beside a building, 21 at bends, and one turn at a junction. Now
// none does. But the rules only look at the car's own road. So a car can
// still stand in the way of a turn onto its road. There is one such car, at
// (1864.7,2134.8). The turn would run through it by 0.1 m. The city's cap leaves
// that car out: kCapSalt in the .cpp file is picked for that.
inline constexpr float kNarrowReach = 10.0F;       // meters, from the car's two ends
inline constexpr float kBendReach = 4.0F;          // meters, from the car's two ends
inline constexpr float kParkingBendDegrees = 8.0F; // degrees

// One parked car.
struct ParkedCar {
    Vec2 center;
    float heading = 0.0F;   // radians, like TurnedBox: 0 points east, counter-clockwise
    std::uint32_t look = 0; // a random number; it picks the body color
    std::size_t road = 0;   // index into CityMap::roads: the road the car parks on
    // Which side of the road: +1 is left of the road's point order, -1 is
    // right of it. 0 means no road placed the car (the test scene's cars).
    float side = 0.0F;
};

// The numbers that tests may change. The game uses the defaults.
struct ParkingRules {
    // The chance that a parking slot gets a car. With 6 m slots, a chance of
    // 6/40 gives about one car per 40 m of legal curb.
    float slotChance = kParkingSlotLength / kCurbPerParkedCar;
    std::size_t maxCars = kMaxParkedCars;
    // Where the player starts on foot. The cap never leaves out the car
    // closest to it. Without a start, the cap treats every car the same.
    std::optional<Vec2> start = std::nullopt;
};

// True for the city streets that get curbs: primary, secondary, tertiary,
// residential, unclassified and road. Links, service roads, shared streets,
// highways and paths get no parked cars.
[[nodiscard]] bool allowsParking(const Road& road);

// How many sides of a road get parked cars: 0, 1 or 2. Each parked side
// takes a car's width plus the gap to the curb. What is left must stay open:
// kMinOpenWidthTwoWay on a two-way road, kMinOpenWidthOneWay on a one-way road.
// A road that does not allow parking gets 0.
[[nodiscard]] int parkingSides(const Road& road, float carWidth);

// The box a parked car fills. Its half size is the one placeParkedCars used.
[[nodiscard]] TurnedBox parkedCarBox(const ParkedCar& car, Vec2 carHalfSize);

// Places parked cars along the curbs of the city's streets.
//
// - Each street side that may park (parkingSides) is cut into slots about
//   kParkingSlotLength apart. Slots only use curb that is not red-white.
// - A seeded chance decides if a slot gets a car. So cars do not stand in a
//   fixed rhythm.
// - A car stands kParkedCarCurbGap from the road's edge.
// - A slot is skipped if its car, with a small margin, would touch a solid in
//   `solids`, stand on another road, stick out past its own curb on a bend,
//   or touch a car placed before it.
// - A slot is skipped too where its car would block the street, beside a
//   building in the road or at a bend (see kNarrowReach and kBendReach).
// - If more than rules.maxCars cars win, keepUnderCap() picks which ones stay.
//
// `carHalfSize` is half the car's length (x) and half its width (y).
// The same map, solids and seed always give the same cars, in the same order.
[[nodiscard]] std::vector<ParkedCar> placeParkedCars(const CityMap& map, const CollisionMap& solids,
                                                     Vec2 carHalfSize, std::uint32_t seed,
                                                     const ParkingRules& rules = {});

// Keeps `maxCars` of the cars, in their old order. If there are no more than
// that, it keeps them all.
//
// - Each car has a lottery number, made from its `look`. The cars with the
//   lowest numbers stay. So the kept cars spread over the whole city.
// - The car closest to `start` always stays. So a new player finds a car as
//   close as the parking rules allow (#327).
//
// A car's number does not depend on the other cars. So if one car goes from
// the list, at most one other car changes: the next in line takes its place.
// A sample drawn from the whole list would change about everywhere.
[[nodiscard]] std::vector<ParkedCar> keepUnderCap(const std::vector<ParkedCar>& cars,
                                                  std::size_t maxCars, std::optional<Vec2> start);

} // namespace haganav::core
