#pragma once

// The brain of one police officer on foot. It decides what they do next: run
// after the player, stand and aim, search, or go back to their car.
//
// Like the pedestrian's brain (walker.hpp), it only returns a velocity. The
// world turns that into a Box2D body. The gun itself is not in here: the brain
// only says when an officer stands still to aim.
//
// This is pure logic with no raylib, no Box2D and no random numbers.

#include "core/collision_map.hpp"
#include "core/fixed_timestep.hpp"
#include "core/math.hpp"
#include "core/police/around_cars.hpp"
#include "core/police/orders.hpp"
#include "core/police/trail.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- Running after the player ---------------------------------------------------

// Faster than the player's walk (7 m/s), and slower than their run (14 m/s). So
// a walking player is caught, and a running one gets away.
inline constexpr float kOfficerRunSpeed = 8.5F; // meters per second

// An officer looks for the way once in this many steps, because a look tests
// strips against the walls. Each officer starts in another step, so the looks
// of a whole crowd do not fall into the same one.
inline constexpr int kOfficerLookSteps = 10;

// They stop this close to the player, center to center.
inline constexpr float kOfficerStopDistance = 1.0F; // meters

// --- Aiming ---------------------------------------------------------------------

// They aim at a player closer than kOfficerShootReach. But they only start to
// aim within kOfficerAimStart. Without that gap, an officer 22 m behind a
// walking player would stop and start in every other step, and fall behind.
inline constexpr float kOfficerShootReach = 22.0F; // meters
inline constexpr float kOfficerAimStart = 18.0F;   // meters
// This close, they go for the arrest instead.
inline constexpr float kOfficerNoAimDistance = 5.0F; // meters

// --- Searching ------------------------------------------------------------------

// At the last seen place, they look around for this long. That is one full turn.
inline constexpr int kOfficerSearchSteps = 5 * kSimHz;

// --- Giving up, and going back --------------------------------------------------

// They let a player go who is farther away than this.
inline constexpr float kOfficerGiveUpDistance = 40.0F; // meters
// The same for one who drives faster than kOfficerGiveUpSpeed for this long.
inline constexpr float kOfficerGiveUpSpeed = 5.0F; // meters per second
inline constexpr int kOfficerGiveUpSteps = kSimHz;
// On the way back, they turn round again only for a driver slower than this.
// It is the speed at which a crew gets out of the car, too (kMaxExitSpeed).
// A test checks that the two stay equal.
inline constexpr float kOfficerRejoinSpeed = 2.0F; // meters per second

// An officer this close to the door gets in.
inline constexpr float kOfficerDoorReach = 1.2F; // meters

// An officer who wants to run, but stays within kOfficerHeadway of one spot for
// kOfficerStuckSteps, is stuck.
inline constexpr float kOfficerHeadway = 1.0F; // meters
inline constexpr int kOfficerStuckSteps = 3 * kSimHz;
// Before that, they try to get past whatever blocks them. Once in this many
// steps, they run sideways for kOfficerSidestepSteps. That is 0.85 m: enough to
// get past another officer, and too short to count as headway. Headway is then
// measured from where the first step aside starts. So the step to the right and
// the one to the left do not add up, and somebody who is really stuck still
// gives up.
inline constexpr int kOfficerSidestepEvery = kSimHz;
inline constexpr int kOfficerSidestepSteps = 6;
static_assert(kOfficerRunSpeed * static_cast<float>(kSimStepSeconds) *
                  static_cast<float>(kOfficerSidestepSteps) <
              kOfficerHeadway);

// They remember this many crumbs of their way back: about one for each meter,
// and a few more around corners.
inline constexpr std::size_t kMaxWayBack = 256;
// On the way back, an officer this close to a crumb is right on it. One step is
// 14 cm long. So a smaller value than half of that could be stepped over.
inline constexpr float kOnCrumb = 0.1F; // meters
static_assert(kOnCrumb > kOfficerRunSpeed * static_cast<float>(kSimStepSeconds) / 2.0F);

// --- The officer ----------------------------------------------------------------

enum class OfficerState : std::uint8_t {
    InCar,  // no body on the street
    Chase,  // runs after the player, or stands right next to them
    Aim,    // stands still and faces the player, with the gun up
    Search, // runs to the last seen place, and looks around there
    Return, // runs back to the car, or stands still if there is no way back
    Down,   // knocked down by a car, or getting up again
};

// One officer's state. The place is not here: the world owns it, as for a
// Walker. Only `state`, `facing` and `gaveUp` matter to others.
struct Officer {
    OfficerState state = OfficerState::InCar;
    float facing = 0.0F; // radians: 0 points east, pi/2 points north
    // They were stuck on the way to the player, and then on the way back too.
    // Now they stand still in Return, until they see the player anew.
    bool gaveUp = false;

    // The way to the player: the crumb they run to (see nextOnTrail()), whether
    // the last look found a way, and the steps until the next look.
    std::optional<std::uint64_t> crumb;
    bool knowsWay = false;
    int lookIn = 0;

    // The corner of a standing car that they run around now (see around_cars.hpp).
    std::optional<Vec2> carTurn;

    // Their own crumbs, from the car to here. Not a Trail: an officer picks the
    // newest crumb up again on the way back, and a Trail cannot do that.
    std::vector<Vec2> wayBack;

    // The spot from which headway is measured, and the steps they have wanted to
    // run since they last made some. The spot moves once more when they first
    // step aside.
    Vec2 headwayAt;
    int stuckSteps = 0;
    // True after they got stuck. The player they saw then is still behind the
    // same obstacle. So they chase again only once they lost sight of them.
    bool mustLoseSight = false;

    int fastSteps = 0;         // how long the player has been driving fast
    Vec2 searchPlace;          // the place they search
    int searchSteps = 0;       // how long they have looked around there
    int downSteps = 0;         // since the knock
    bool wasReturning = false; // before the knock
};

// What the officer knows in this step.
struct OfficerView {
    Vec2 position;
    // The place of their door. std::nullopt if the car is gone.
    std::optional<Vec2> door;
    // To let only some officers shoot, hand the others a copy without `mayShoot`.
    PoliceOrders orders;
    // They have a free line to the player. It counts only in ChasePhase::Chase.
    bool seesPlayer = false;
    bool knocked = false; // a car knocks them down in this step
};

// An officer who just got out at `door`. `number` tells the officers apart: it
// picks the step in which each one looks for the way.
[[nodiscard]] Officer officerAtDoor(Vec2 door, float facing, std::size_t number);

// One simulation step. It updates `officer`, and returns the velocity they
// want: zero, or kOfficerRunSpeed. `trail` is the player's way as the police
// saw it. It must not grow in a search. `standingCars` are the boxes of all
// cars close by that stand still, also the officer's own car and the one the
// player sits in. "Close by" is kCarsInWayReach. They run around those cars in
// every state.
//
// - Chase: in phase Chase, run along nextOnTrail(). Stop kOfficerStopDistance
//   from the player, but never with a wall in between.
// - Aim: `orders.mayShoot`, and the player is in view, more than
//   kOfficerNoAimDistance away and within reach. Face `orders.aim`.
// - Search: in phase Search, run to `orders.place`, look around there, and then
//   Return. They use nothing but the orders and the trail.
// - Return: the chase is over, or the player is too far away or drives off.
//   Run back over their own crumbs, then to the door. Within kOfficerDoorReach
//   of it, with no wall in between, they are InCar. With no door, stand still.
//   They Chase again if they see the player themselves. A search does not call
//   them back.
// - Stuck in Chase or Search: Return. No known way counts as stuck too. Stuck
//   in Return: stand still (`gaveUp`).
//   Before that, they step aside once a second (kOfficerSidestepEvery).
// - Down: they lie and get up in the same time as a pedestrian. Then they go on.
//
// InCar stays InCar: the world decides who gets out. An officer in a car, or a
// place or orders that are not finite, gives a zero velocity and changes nothing.
[[nodiscard]] Vec2 stepOfficer(Officer& officer, const OfficerView& view, const Trail& trail,
                               const CollisionMap& solids, std::span<const TurnedBox> standingCars);

// True if a car can knock this officer down now. Somebody who lies on the ground
// cannot fall again, but somebody who gets up can.
[[nodiscard]] bool canBeKnockedDown(const Officer& officer);

// How far the officer has fallen, for the figure: 0 standing, 1 lying.
[[nodiscard]] float downAmount(const Officer& officer);

} // namespace haganav::core
