#include "core/police/chase_driver.hpp"

#include "core/map/mesh_helpers.hpp"
#include "core/people/pedestrian_size.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace haganav::core {

namespace {

// The wheels to try, seen from the wheel that follows the way. The first best
// drive wins a tie. So the wheel that follows the way comes first.
constexpr std::array<float, 7> kWheelOffsets{0.0F, 0.2F, -0.2F, 0.5F, -0.5F, 1.0F, -1.0F};

enum class Pedals : std::uint8_t { Follow, Brake, Creep };

// A thing whose center is farther away than this cannot touch the car. The sum of
// the two half sizes is always more than half the diagonal.
constexpr float kCarReach = kCarHalfSize.x + kCarHalfSize.y;
constexpr float kNearCar = 2.0F * (kCarReach + kCarRoom);
constexpr float kNearPerson = kCarReach + kPersonRoom;

bool allFinite(const PilotView& view) {
    const CarMotion& motion = view.motion;
    return isFinite(view.position) && isFinite(motion.velocity) && std::isfinite(motion.heading) &&
           std::isfinite(motion.turnRate) &&
           std::ranges::all_of(view.cars,
                               [](const CarView& car) {
                                   return isFinite(car.box.center) && isFinite(car.box.halfSize) &&
                                          std::isfinite(car.box.heading) && isFinite(car.velocity);
                               }) &&
           std::ranges::all_of(view.people, [](const PilotPerson& person) {
               return isFinite(person.position) && isFinite(person.velocity);
           });
}

// How to follow the way from one place. With no way, the car brakes.
struct Course {
    float cap = 0.0F;   // m/s
    float steer = 0.0F; // the wheel that follows the way
};

// What all the short drives of one decision have in common.
struct Plan {
    Course course; // from where the car is now
    float topSpeed = kCarTopSpeed;
    float wallRoom = kWallRoom;
    float carRoom = kCarRoom;
    float carShare = 1.0F; // of the cost of a hit with a car
};

Vec2 noseOf(float heading) {
    return {std::cos(heading), std::sin(heading)};
}

// How far the car must turn to face `direction`, from -pi to pi. Positive to the left.
float turnTo(float heading, Vec2 direction) {
    const Vec2 nose = noseOf(heading);
    return std::atan2(dot(leftOf(nose), direction), dot(nose, direction));
}

TurnedBox carBox(Vec2 center, float heading, float room = 0.0F) {
    return {.center = center,
            .halfSize = {kCarHalfSize.x + room, kCarHalfSize.y + room},
            .heading = heading};
}

bool touchesWall(const PilotView& view, const TurnedBox& box) {
    return view.solids != nullptr && view.solids->overlapsBox(box, SolidFilter::CarBlockers);
}

bool touchesCar(const PilotView& view, const TurnedBox& box) {
    return std::ranges::any_of(view.cars,
                               [&box](const CarView& car) { return boxTouchesBox(box, car.box); });
}

// Both pedals: the brake wins, and the car never reverses (see stepCarMotion()).
DriveInput braking(float brake, float steer) {
    return {.throttle = 1.0F, .brake = brake, .steer = steer};
}

// The pedals that bring a car to the speed `cap`.
DriveInput following(float speed, float cap, float steer) {
    if (cap < kHoldTargetSpeed) {
        return braking(1.0F, steer);
    }
    const float brake = std::clamp(kBrakeGain * (speed - cap - kBrakeSlack), 0.0F, 1.0F);
    if (brake > 0.0F) {
        return braking(brake, steer);
    }
    return {.throttle = std::clamp(kThrottleGain * (cap - speed), 0.0F, 1.0F), .steer = steer};
}

// The speed that the world outside allows at `position`. 0 for NaN.
float outsideCap(const PilotView& view, Vec2 position) {
    const float limit = view.speedLimit > 0.0F ? view.speedLimit : 0.0F;
    if (!view.stopShortOf) {
        return limit;
    }
    return std::min(limit, stopShortCap(lengthOf(sub(*view.stopShortOf, position))));
}

// What a short drive costs that hits something at this moment. 0: no hit.
float hitCost(const PilotView& view, const Plan& plan, const CarMotion& motion, Vec2 center,
              float seconds) {
    if (touchesWall(view, carBox(center, motion.heading, plan.wallRoom))) {
        return kWallCost + (kWallSpeedCost * lengthOf(motion.velocity));
    }
    const TurnedBox withRoom = carBox(center, motion.heading, plan.carRoom);
    for (const CarView& car : view.cars) {
        // The driver expects the other car to drive on straight.
        TurnedBox other = car.box;
        other.center = add(other.center, scaled(car.velocity, seconds));
        if (lengthOf(sub(other.center, center)) > kNearCar) {
            continue; // the quick test first: most cars are far away
        }
        if (boxTouchesBox(withRoom, other)) {
            const float between = lengthOf(sub(motion.velocity, car.velocity));
            return plan.carShare * (kCarCost + (kCarSpeedCost * between));
        }
    }
    for (const PilotPerson& person : view.people) {
        const Vec2 at = add(person.position, scaled(person.velocity, seconds));
        if (lengthOf(sub(at, center)) > kNearPerson) {
            continue;
        }
        const float gap = distanceToBox(at, carBox(center, motion.heading));
        // A person beside the car may be this close already. Then only a drive that
        // comes even closer is a hit. Otherwise the car could not drive away.
        const float gapNow =
            distanceToBox(person.position, carBox(view.position, view.motion.heading));
        if (gap < std::min(kPersonRoom, gapNow - kTouchSlack)) {
            const float between = lengthOf(sub(motion.velocity, person.velocity));
            return kPersonCost + (kPersonSpeedCost * between);
        }
    }
    return 0.0F;
}

// Where the car is on its way. std::nullopt with no way.
std::optional<WayPlace> placeOnWay(const PilotView& view, Vec2 center) {
    if (view.way == nullptr || view.way->points().size() < 2) {
        return std::nullopt;
    }
    return view.way->project(center);
}

Course courseAt(const PilotView& view, Vec2 center, const CarMotion& motion) {
    const std::optional<WayPlace> place = placeOnWay(view, center);
    if (!place) {
        return {};
    }
    const float left = view.way->length() - place->station;
    Course course{.steer = steerAlong(*view.way, place->station, center, motion)};
    if (left > 0.0F) {
        course.cap = std::min(speedCap(*view.way, place->station), outsideCap(view, center));
    }
    // The place may lie off the street, such as a player in a yard. Then the car
    // stops at the end of its way. Without this, it drove past the end and turned
    // around there, again and again.
    if (view.stopShortOf) {
        course.cap = std::min(course.cap, stopShortCap(left - kWayEndRoom + kStopShort));
    }
    return course;
}

// One of the short drives.
struct ShortDrive {
    float offset = 0.0F; // of the wheel
    Pedals pedals = Pedals::Follow;
};

// The pedals and the wheel at one moment of a short drive.
DriveInput inputAt(const ShortDrive& drive, int moment, const Course& course, float speed) {
    const float share = moment < kTryFullTurnUntil ? 1.0F : kTryTurnLeft;
    const float steer = std::clamp(course.steer + (drive.offset * share), -1.0F, 1.0F);
    switch (drive.pedals) {
    case Pedals::Follow:
        return following(speed, course.cap, steer);
    case Pedals::Creep:
        if (moment < kCreepMoments) {
            return following(speed, std::min(course.cap, kCreepSpeed), steer);
        }
        break;
    case Pedals::Brake:
        break;
    }
    return braking(1.0F, steer);
}

// Drives one short drive with the real car model, and gives it points.
float pointsFor(const PilotView& view, const Plan& plan, const ShortDrive& drive) {
    CarMotion motion = view.motion;
    Vec2 center = view.position;
    Course course = plan.course;
    float driven = 0.0F;
    float points = -kWheelOffsetCost * std::abs(drive.offset);
    for (int moment = 0; moment < kTryMoments; ++moment) {
        // A driver looks along the way all the time, so a short drive does that
        // too. With one wheel for the whole 1.5 s, every drive seemed to miss the
        // next corner, and the car crept up to it.
        if (moment > 0 && moment % kTryLookEvery == 0) {
            course = courseAt(view, center, motion);
            course.cap = std::min(course.cap, plan.topSpeed);
        }
        const float speed = forwardSpeed(motion.velocity, motion.heading);
        motion = stepCarMotion(motion, inputAt(drive, moment, course, speed), true, kTrySeconds);
        motion.heading += motion.turnRate * kTrySeconds;
        center = add(center, scaled(motion.velocity, kTrySeconds));
        driven += lengthOf(motion.velocity) * kTrySeconds;

        const auto momentsPassed = static_cast<float>(moment);
        const float hit = hitCost(view, plan, motion, center, (momentsPassed + 1.0F) * kTrySeconds);
        if (hit > 0.0F) {
            points -= hit * (kFirstMomentShare - (momentsPassed / kTryMoments));
            break;
        }
    }
    if (plan.course.cap >= kHoldTargetSpeed && driven < kStandingMeters) {
        points -= kStandingCost;
    }
    // Without a way, the car only tries not to hit anything while it brakes.
    const std::optional<WayPlace> start = placeOnWay(view, view.position);
    const std::optional<WayPlace> end = placeOnWay(view, center);
    if (start && end) {
        const Vec2 along = sub(view.way->at(end->station + kTurnReach), view.way->at(end->station));
        points += end->station - start->station;
        points -= kSidewaysCost * std::max(end->distance - kFreeSideways, 0.0F);
        points -= kTurnedAwayCost * std::abs(turnTo(motion.heading, along));
    }
    return points;
}

DriveInput bestDrive(const PilotView& view, const Plan& plan) {
    const float speed = forwardSpeed(view.motion.velocity, view.motion.heading);
    DriveInput best = kHoldStop;
    float mostPoints = -std::numeric_limits<float>::infinity();
    for (const float offset : kWheelOffsets) {
        for (const Pedals pedals : {Pedals::Follow, Pedals::Brake, Pedals::Creep}) {
            if (pedals == Pedals::Creep && speed > kCreepBelow) {
                continue;
            }
            const ShortDrive drive{.offset = offset, .pedals = pedals};
            const float points = pointsFor(view, plan, drive);
            if (points > mostPoints) {
                mostPoints = points;
                best = inputAt(drive, 0, plan.course, speed);
            }
        }
    }
    return best;
}

// True if something is right behind the car, or closer than it needs to brake.
bool blockedBehind(const PilotView& view) {
    const float speed = forwardSpeed(view.motion.velocity, view.motion.heading);
    const float room = kBackUpRoom + (speed * speed / (2.0F * kCarBrakeDeceleration));
    // From the car's center to the end of that room. It is a little narrower than
    // the car, so a wall that the car scrapes with its side does not count.
    const float length = kCarHalfSize.x + room;
    const TurnedBox behind{
        .center = sub(view.position, scaled(noseOf(view.motion.heading), length / 2.0F)),
        .halfSize = {length / 2.0F, kCarHalfSize.y - kTouchSlack},
        .heading = view.motion.heading,
    };
    return touchesWall(view, behind) || touchesCar(view, behind) ||
           std::ranges::any_of(view.people, [&behind](const PilotPerson& person) {
               return circleTouchesBox(person.position, kPedestrianRadius, behind);
           });
}

// True if the car waits right behind another police car, close to the place where
// both shall stop. Any other car, such as a parked one, is only in the way. The
// driver must find a way around that one, or back up.
bool inQueue(const PilotView& view) {
    if (!view.stopShortOf || lengthOf(sub(*view.stopShortOf, view.position)) > kQueueReach) {
        return false;
    }
    TurnedBox ahead = carBox(view.position, view.motion.heading);
    ahead.center = add(ahead.center, scaled(noseOf(view.motion.heading), kQueueGap));
    return std::ranges::any_of(view.cars, [&ahead](const CarView& car) {
        return car.driver == HarmedBy::PoliceCar && boxTouchesBox(ahead, car.box);
    });
}

// True if the car gets no farther like this. `turn` is how far it must turn to
// face its way.
bool shouldBackUp(const ChasePilot& pilot, float speed, float turn) {
    if (pilot.forwardSteps > 0) {
        return false; // it only just backed up
    }
    const bool facesAway = std::abs(turn) > kFacingAway && std::abs(speed) < kFacingAwaySpeed;
    return pilot.slowSteps >= kStuckSteps || facesAway;
}

void startBackingUp(ChasePilot& pilot, Vec2 position, float turn) {
    ++pilot.tries;
    pilot.lastTry = position;
    pilot.backUpSteps = kBackUpSteps;
    // The wheel goes the other way. In reverse, the nose then keeps turning the
    // way it turned before. A driver who turns around in a narrow street does
    // the same.
    const bool wasTurning = std::abs(pilot.held.steer) > 0.5F;
    const bool wasRight = wasTurning ? pilot.held.steer > 0.0F : turn <= 0.0F;
    pilot.backUpSteer = wasRight ? -1.0F : 1.0F;
}

// A new decision. It sets pilot.held, or it starts to back up.
void decide(ChasePilot& pilot, const PilotView& view) {
    const float speed = forwardSpeed(view.motion.velocity, view.motion.heading);
    Plan plan;
    plan.course = courseAt(view, view.position, view.motion);
    float turn = 0.0F; // how far the car must turn to face its way
    if (const std::optional<WayPlace> place = placeOnWay(view, view.position)) {
        turn = turnTo(view.motion.heading,
                      sub(steeringPoint(*view.way, place->station, speed), view.position));
    }
    if (lengthOf(sub(view.position, pilot.lastTry)) > kNewSpotDistance) {
        pilot.tries = 0;
    }

    if (inQueue(view)) {
        pilot.slowSteps = 0; // it is not stuck: it would only push the police car ahead
    }
    if (plan.course.cap < kHoldTargetSpeed) {
        pilot.slowSteps = 0; // it must stand, so it is not stuck
        if (std::abs(speed) <= kCarStopSpeed) {
            pilot.held = kHoldStop;
            return;
        }
    } else if (shouldBackUp(pilot, speed, turn)) {
        startBackingUp(pilot, view.position, turn);
        return;
    }

    if (pilot.tries >= kTriesBeforePush) {
        plan.topSpeed = kPushSpeed;
        plan.course.cap = std::min(plan.course.cap, kPushSpeed);
        plan.carShare = kPushCostShare;
    }
    const Vec2 center = view.position;
    const float heading = view.motion.heading;
    if (touchesWall(view, carBox(center, heading, kWallRoom))) {
        plan.wallRoom = -kTouchSlack;
    }
    if (touchesCar(view, carBox(center, heading, kCarRoom))) {
        plan.carRoom = -kTouchSlack;
    }
    pilot.held = bestDrive(view, plan);
}

} // namespace

DriveInput stepPilot(ChasePilot& pilot, const PilotView& view) {
    if (!allFinite(view)) {
        pilot.thinkIn = 0; // decide at once when the numbers are fine again
        return kHoldStop;
    }
    pilot.forwardSteps = std::max(pilot.forwardSteps - 1, 0);
    pilot.slowSteps = lengthOf(view.motion.velocity) < kStuckSpeed ? pilot.slowSteps + 1 : 0;

    if (pilot.backUpSteps == 0) {
        if (pilot.thinkIn > 0) {
            --pilot.thinkIn;
            return pilot.held;
        }
        pilot.thinkIn = kPilotThinkSteps - 1;
        decide(pilot, view);
        if (pilot.backUpSteps == 0) {
            return pilot.held;
        }
    }
    // Backing up. The car looks behind it in every step, not only in every sixth.
    --pilot.backUpSteps;
    if (pilot.backUpSteps == 0 || blockedBehind(view) ||
        outsideCap(view, view.position) < kHoldTargetSpeed) {
        pilot.backUpSteps = 0;
        pilot.forwardSteps = kForwardSteps;
        pilot.slowSteps = 0;
        pilot.thinkIn = 0;
        pilot.held = kHoldStop; // for this one step. The next one decides.
        return pilot.held;
    }
    return {.brake = 1.0F, .steer = pilot.backUpSteer};
}

} // namespace haganav::core
