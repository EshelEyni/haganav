#pragma once

// The driver of a police car in a chase (#411): the pedals and the wheel, from
// what is around the car.
//
// chase_way.hpp says how fast the way may be driven, and where to steer. That
// is not enough on its own. A car that only follows it cuts corners. Some ways
// run into a wall. And other cars and people are not on the way at all.
//
// So the driver tries out some short drives in its head. It drives each one
// with the real car model (stepCarMotion()), gives it points, and takes the
// best one. A car that gets stuck anyway backs up.
//
// This is pure logic with no raylib and no Box2D. It uses no random numbers.

#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/input.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/police/chase_way.hpp"
#include "core/traffic/driver.hpp"

#include <optional>
#include <span>

namespace haganav::core {

// A new decision every so many steps. In between, the pedals and the wheel stay
// as they are. So a car decides 10 times a second.
inline constexpr int kPilotThinkSteps = 6;

// --- The short drives ---------------------------------------------------------
// Seven wheels, each with two kinds of pedals: follow the speed cap, or brake.

inline constexpr int kTryMoments = 15;      // each short drive has so many moments,
inline constexpr float kTrySeconds = 0.1F;  // this far apart. So it looks 1.5 s ahead.
inline constexpr int kTryLookEvery = 3;     // after so many, it looks along the way anew
inline constexpr int kTryFullTurnUntil = 6; // from this moment on, the car comes back:
inline constexpr float kTryTurnLeft = 0.3F; // only this share of the wheel offset stays

// A slow car also tries to creep: roll a little, and stop again. The other
// drives cannot do that. With the gas on, they reach a wall 2 m away before
// they end. So without this, a car in a tight spot stands still for good.
inline constexpr float kCreepBelow = 3.0F; // m/s
inline constexpr float kCreepSpeed = 2.0F; // m/s
inline constexpr int kCreepMoments = 3;    // then it brakes

// How close the car may come, in meters. The room for a person is a circle
// around their center.
inline constexpr float kWallRoom = 0.12F;
inline constexpr float kCarRoom = 0.15F;
inline constexpr float kPersonRoom = 0.6F;
// A car that is closer than that already may touch, but not go in this deep.
// Without this, every drive out of a tight spot looks like a hit. It must be
// more than the 1 cm that a car may rest inside a wall (kCarMaxSink).
inline constexpr float kTouchSlack = 0.02F;

// The points. Each meter along the way gives 1. All this costs some:
inline constexpr float kFreeSideways = 0.8F;     // so many meters off the way are free,
inline constexpr float kSidewaysCost = 1.0F;     // and each meter more costs this
inline constexpr float kTurnedAwayCost = 2.0F;   // each radian between the nose and the way
inline constexpr float kWheelOffsetCost = 0.3F;  // the wheel at full lock, away from the way
inline constexpr float kStandingCost = 4.0F;     // getting nowhere. So a car whose way
inline constexpr float kStandingMeters = 0.3F;   // lies behind it still starts to turn.
inline constexpr float kWallCost = 15.0F;        // a hit with a wall,
inline constexpr float kWallSpeedCost = 1.5F;    // and this for each m/s
inline constexpr float kCarCost = 8.0F;          // a hit with a car,
inline constexpr float kCarSpeedCost = 1.0F;     // and this for each m/s between the two
inline constexpr float kPersonCost = 40.0F;      // a hit with a person, and this for each
inline constexpr float kPersonSpeedCost = 2.0F;  // m/s. So the car brakes, even if too late.
inline constexpr float kFirstMomentShare = 1.2F; // a hit costs this share at once, less later

// --- Stuck --------------------------------------------------------------------

// A car that is slower than this for so many steps backs up.
inline constexpr float kStuckSpeed = 1.0F; // m/s
inline constexpr int kStuckSteps = 40;
// So does a car that must turn farther than this, once it is slow enough.
inline constexpr float kFacingAway = 2.0F;      // radians
inline constexpr float kFacingAwaySpeed = 6.0F; // m/s

// It backs up for at most this long, and it stops this far from what is behind it.
inline constexpr int kBackUpSteps = 85;
inline constexpr float kBackUpRoom = 0.6F; // meters
// Then it drives forward for at least this long. Without the pause, test cars
// rocked back and forth in place for good.
inline constexpr int kForwardSteps = 90;

// From this many tries at one spot on, the car may push other cars out of its way.
inline constexpr int kTriesBeforePush = 2;
inline constexpr float kPushCostShare = 0.15F; // a hit with a car costs only this share
inline constexpr float kPushSpeed = 4.0F;      // m/s
// It is a new spot once the car is this far away from its last try.
inline constexpr float kNewSpotDistance = 10.0F; // meters

// A car this close to the place where it shall stop waits behind another police
// car that is at most kQueueGap ahead. Without this, the second police car at the
// player thought that it was stuck, and it pushed the first one.
// Only police cars count (CarView::driver). A parked car never drives on, so a car
// that waited behind one stood there for good.
inline constexpr float kQueueReach = 20.0F; // meters
inline constexpr float kQueueGap = 2.0F;    // meters

// --- The driver ---------------------------------------------------------------

// A car that shall stop somewhere (PilotView::stopShortOf) also stops this far
// before the end of its way, in meters.
inline constexpr float kWayEndRoom = 4.0F;

// What a driver remembers from step to step.
struct ChasePilot {
    // Steps until the next decision. Give the cars different numbers, from 0 to
    // kPilotThinkSteps - 1. Then they do not all decide in the same step.
    int thinkIn = 0;
    DriveInput held = kHoldStop; // the last decision

    int slowSteps = 0;    // how long the car has been slow, although it may drive
    int backUpSteps = 0;  // it backs up for so many more steps
    int forwardSteps = 0; // it may not back up again for so many steps
    float backUpSteer = 0.0F;
    int tries = 0; // how often it backed up at this spot
    Vec2 lastTry;  // where it last began to back up
};

struct PilotPerson {
    Vec2 position;
    Vec2 velocity; // meters per second
};

// What the driver sees in this step. The pointers and the spans only look at
// the caller's data. The driver keeps none of them.
struct PilotView {
    CarMotion motion;
    Vec2 position; // the car's center

    // The way to follow. Without one (nullptr, or fewer than two points), and past
    // its end, the car brakes and stands. It is not stuck then.
    const ChaseWay* way = nullptr;
    // A limit from outside, such as a gentle speed close to the player's car.
    float speedLimit = kCarTopSpeed;
    // The car stops kStopShort meters before this place: a player on foot, or the
    // last seen place. It also stops at the end of its way then, so it stands on the
    // street next to a player in a yard. It is not stuck then either.
    // So the way must end close to this place. On a way that goes on past it, the
    // car may drive around the place and leave it behind.
    std::optional<Vec2> stopShortOf;

    const CollisionMap* solids = nullptr; // nullptr: no walls at all
    std::span<const CarView> cars;        // near by, without the car itself. Set `driver`.
    std::span<const PilotPerson> people;  // near by, with the player on foot
};

// One simulation step of the driver. It returns the pedals and the wheel, and it
// never pulls the handbrake. The same pilot and view always give the same answer.
// It stops the car if any number of the view is not finite.
[[nodiscard]] DriveInput stepPilot(ChasePilot& pilot, const PilotView& view);

} // namespace haganav::core
