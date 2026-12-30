#pragma once

// How a pedestrian sees the cars and the player (#198). The brain
// (walker.hpp) reads three things about its surroundings, and these pure
// rules work them out:
// - Is the crossing clear? A person who waits at a crossing goes only when
//   no car stands on it and no car will reach it soon.
// - What threatens the person? A fast car, or the running player, that is
//   close. The brain steps out of its path.
// - Did a car hit the person? A fast hit knocks them over. They lie still for
//   a moment, then get up unhurt. A very fast hit kills them (#347).
//
// The world gathers the cars, and Pedestrians applies the rules to each
// person. This is pure logic with no raylib and no Box2D.

#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// Who or what hurt a person. The crime rules of milestone 7 ask this, so the
// player is never blamed for what others did.
enum class HarmedBy : std::uint8_t {
    Nobody,    // nothing yet
    Player,    // the player's bullet, or the car the player drives
    AiCar,     // an AI car, also one that somebody shoved
    PoliceCar, // a police car. The game has none yet (#409).
    LooseCar,  // a car that nobody drives, such as a parked car that was shoved
};
// How many values HarmedBy has. LooseCar must stay the last one.
inline constexpr std::size_t kHarmedByCount = static_cast<std::size_t>(HarmedBy::LooseCar) + 1;

// A car as the people see it: its box, and how it moves.
struct CarView {
    TurnedBox box;
    Vec2 velocity;         // meters per second
    float turnRate = 0.0F; // radians per second, counter-clockwise
    // Who drives it. The people treat every car the same, but a hit remembers it.
    HarmedBy driver = HarmedBy::LooseCar;
};

// --- Crossing clear -----------------------------------------------------------

// A crossing's strip is this wide, along the road. It is as wide as the
// painted zebra.
inline constexpr float kCrossingStripWidth = 3.0F; // meters

// A car slower than this is not coming. It has stopped, or it creeps.
inline constexpr float kComingCarSpeed = 1.0F; // meters per second

// A person at a crossing looks this far ahead in time for a car.
inline constexpr float kCrossingLookAhead = 4.0F; // seconds

// The strip of a crossing link: a box from the link's first point to its
// last, kCrossingStripWidth wide. A link with fewer than two points has no
// strip (nullopt).
[[nodiscard]] std::optional<TurnedBox> crossingStrip(const WalkLink& link);

// True if box `moving` touches box `still` at some moment from now until
// `seconds` from now, while it moves on at `velocity` and does not turn.
// Touching now counts, and so does just touching. A negative `seconds`
// counts as 0: then only touching now counts. A value that is not finite
// counts as touching, so a broken car never looks safe.
[[nodiscard]] bool boxReachesBox(const TurnedBox& moving, Vec2 velocity, const TurnedBox& still,
                                 float seconds);

// True if a car faster than kComingCarSpeed reaches `strip` within
// kCrossingLookAhead seconds, going on at its speed and heading.
// The crossing is clear when this is false, and no car at all (moving or
// not) touches the strip now. The world answers that second part, because
// it knows every car.
[[nodiscard]] bool carComing(std::span<const CarView> cars, const TurnedBox& strip);

// --- Threats ------------------------------------------------------------------

// A car is a threat when it is faster than this and its center is within
// kCarThreatRange of the person.
inline constexpr float kCarThreatSpeed = 2.0F;  // meters per second
inline constexpr float kCarThreatRange = 20.0F; // meters

// The player on foot is a threat when faster than this and within
// kPlayerThreatRange. A walk is 7 m/s, so any player on the move counts.
inline constexpr float kPlayerThreatSpeed = 3.0F;  // meters per second
inline constexpr float kPlayerThreatRange = 10.0F; // meters

// How far a car's box reaches to each side of the path of its center,
// while it moves on at its velocity: the half width of the band it sweeps.
// It is 0.9 m for a car that drives straight, and 2.2 m for one that
// slides sideways. The brain only knows circles, so this is the radius of
// the car as a threat. The brain then steps aside when that band comes
// within kPedestrianRadius + kDodgeMargin of the person.
// The circle around the whole car (2.38 m, center to corner) would be too
// big here: on a 6 m street, everyone on the sidewalk would jump aside
// from every car that drives past in its lane.
[[nodiscard]] float sweptHalfWidth(const CarView& car);

// Something that may threaten a person, and how near it must be to count.
struct ThreatSource {
    Threat threat;
    float range = 0.0F; // meters, from the threat's center to the person's
};

// Every car in `cars` faster than kCarThreatSpeed, with sweptHalfWidth()
// as its radius, and `player` if it is faster than kPlayerThreatSpeed. The caller gives
// the player's radius. Pass nullopt while the player drives: the car is
// in `cars` then.
[[nodiscard]] std::vector<ThreatSource> threatSources(std::span<const CarView> cars,
                                                      std::optional<Threat> player);

// Fills `out` with the threats a person at `position` sees: every source
// within its range. It clears `out` first. The caller can keep one vector
// for all the people, so the memory is reused.
void threatsNear(std::span<const ThreatSource> sources, Vec2 position, std::vector<Threat>& out);

// --- Hit by a car -------------------------------------------------------------

// A car that hits a person faster than this knocks them down. A slower
// touch only pushes them.
inline constexpr float kKnockSpeed = 3.0F; // meters per second

// A car that hits a person faster than this kills them, whoever drives it.
// It is 36 km/h. Only main and tertiary streets and ramps let AI cars go that
// fast.
inline constexpr float kCarKillSpeed = 10.0F; // meters per second

// A person touches a car when a circle this much bigger than their own
// touches the car's box. Box2D keeps bodies a hair apart, so a touch needs
// a little room.
inline constexpr float kKnockTouchMargin = 0.05F; // meters

// How fast `car` hits a person at `person` who moves at `personVelocity`,
// in meters per second. nullopt if the car does not touch the person (see
// kKnockTouchMargin).
// The speed is along the line from the car's nearest point to the person.
// It is the speed of that point of the car, so a spinning car's swinging
// end counts too. A person who moves away from the car makes the hit
// softer by their speed. A person who walks or runs into a car never makes
// it harder: only the car can knock someone down or kill them.
// `radius` is the size of the person's circle. The player on foot is bigger
// than a pedestrian.
[[nodiscard]] std::optional<float> hitSpeed(const CarView& car, Vec2 person, Vec2 personVelocity,
                                            float radius = kPedestrianRadius);

// A hit fast enough to knock a person down.
struct CarHit {
    float speed = 0.0F;             // meters per second, see hitSpeed()
    HarmedBy by = HarmedBy::Nobody; // who drives the car that hit
};

// The fastest hit on the person by any car in `cars`, or nullopt if none is
// faster than kKnockSpeed. Two cars can hit one person in the same step. Then
// the faster hit is the one that counts.
[[nodiscard]] std::optional<CarHit> hardestHit(std::span<const CarView> cars, Vec2 person,
                                               Vec2 personVelocity,
                                               float radius = kPedestrianRadius);

} // namespace haganav::core
