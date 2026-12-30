#include "core/police/officer.hpp"

#include "core/map/mesh_helpers.hpp" // sub, scaled, lengthOf
#include "core/people/walker.hpp"    // how long a knocked person lies and gets up
#include "core/player.hpp"           // turnToward()
#include "core/police/sight.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace haganav::core {

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

// One full turn while they look around.
constexpr float kLookAroundTurn =
    2.0F * std::numbers::pi_v<float> / static_cast<float>(kOfficerSearchSteps);

constexpr int kLieSteps = static_cast<int>(kDownSeconds * kSimHz);
constexpr int kStandAgainSteps = kLieSteps + static_cast<int>(kGetUpSeconds * kSimHz);
// The cast to int cuts off. If 0.6F * 60 were 35.999, a step would be missing.
static_assert(kStandAgainSteps == 216, "3 s on the ground and 0.6 s to get up");

bool isBroken(const OfficerView& view) {
    return !isFinite(view.position) || !isFinite(view.orders.place) ||
           !isFinite(view.orders.velocity) || !isFinite(view.orders.aim) ||
           (view.door && !isFinite(*view.door));
}

bool isRunning(OfficerState state) {
    return state == OfficerState::Chase || state == OfficerState::Search ||
           state == OfficerState::Return;
}

void enter(Officer& officer, OfficerState state) {
    if (officer.state != state) {
        officer.state = state;
        officer.stuckSteps = 0;
    }
}

// Drops a crumb for the way back: about one for each meter, and one as soon as
// a corner hides the last one. A garden wall is only 0.3 m thick. With the
// meters alone, two crumbs in a row could lie on its two sides, and nobody can
// run straight from one to the other.
void rememberWay(Officer& officer, Vec2 position, const CollisionMap& solids) {
    std::vector<Vec2>& way = officer.wayBack;
    if (!way.empty() && lengthOf(sub(position, way.back())) < kCrumbStep &&
        stripIsFree(solids, position, way.back())) {
        return;
    }
    // They have been here before: cut the loop out. Without this, somebody who
    // ran around a house three times would run around it three times again.
    // Bodies this close overlap, so both spots are on the same side of a wall.
    const auto before = std::ranges::find_if(
        way, [position](Vec2 crumb) { return lengthOf(sub(position, crumb)) <= kCrumbReach; });
    if (before != way.end()) {
        way.erase(before + 1, way.end());
        return;
    }
    way.push_back(position);
    if (way.size() > kMaxWayBack) {
        way.erase(way.begin());
    }
}

// Counts how long the player has been driving fast.
void watchDriver(Officer& officer, const PoliceOrders& orders) {
    const bool fast = orders.car && lengthOf(orders.velocity) > kOfficerGiveUpSpeed;
    officer.fastSteps = fast ? std::min(officer.fastSteps + 1, kOfficerGiveUpSteps) : 0;
}

// True if there is no point in going on.
bool shouldReturn(const Officer& officer, const OfficerView& view) {
    return view.orders.phase == ChasePhase::None || officer.fastSteps >= kOfficerGiveUpSteps ||
           lengthOf(sub(view.orders.place, view.position)) > kOfficerGiveUpDistance;
}

// True if an officer on the way back turns round to chase again.
bool seesPlayerAgain(const Officer& officer, const OfficerView& view) {
    const PoliceOrders& orders = view.orders;
    return orders.phase == ChasePhase::Chase && view.seesPlayer && !officer.mustLoseSight &&
           !shouldReturn(officer, view) &&
           (!orders.car || lengthOf(orders.velocity) < kOfficerRejoinSpeed);
}

bool shouldAim(const Officer& officer, const OfficerView& view) {
    const float distance = lengthOf(sub(view.orders.place, view.position));
    const float reach = officer.state == OfficerState::Aim ? kOfficerShootReach : kOfficerAimStart;
    return view.orders.mayShoot && view.seesPlayer && distance > kOfficerNoAimDistance &&
           distance <= reach;
}

// Picks the state for this step.
void decide(Officer& officer, const OfficerView& view) {
    if (view.orders.phase != ChasePhase::Chase || !view.seesPlayer) {
        officer.mustLoseSight = false;
    }
    if (view.orders.phase == ChasePhase::Chase) {
        officer.searchSteps = 0; // the next search is a new one, also at the same place
    }
    if (officer.state == OfficerState::Return) {
        if (!seesPlayerAgain(officer, view)) {
            return;
        }
        officer.gaveUp = false;
        officer.crumb.reset(); // after the way back, an old crumb is of no use
    }
    if (shouldReturn(officer, view)) {
        enter(officer, OfficerState::Return);
    } else if (view.orders.phase == ChasePhase::Search) {
        enter(officer, OfficerState::Search);
    } else {
        enter(officer, shouldAim(officer, view) ? OfficerState::Aim : OfficerState::Chase);
    }
}

// Stands still and turns toward `direction`. Standing on purpose is not being
// stuck, so that count starts again.
Vec2 standAndFace(Officer& officer, Vec2 direction) {
    officer.stuckSteps = 0;
    officer.facing = turnToward(officer.facing, direction, kStep);
    return {};
}

// Where to run now to get to `goal`: straight there, or first to the corner of a
// standing car that is in the way.
Vec2 aroundCars(Officer& officer, Vec2 position, Vec2 goal, const CollisionMap& solids,
                std::span<const TurnedBox> cars) {
    if (!carInWay(cars, position, goal)) {
        officer.carTurn.reset();
        return goal;
    }
    if (officer.carTurn && lengthOf(sub(*officer.carTurn, position)) <= kOnCrumb) {
        // They reached the corner, and have to know at once where to go from
        // there. Look from the corner itself. From a few centimeters beside it,
        // the way on may just not be free, and they would turn back to it.
        officer.carTurn = nextTurnAroundCars(solids, cars, *officer.carTurn, goal, std::nullopt);
    } else if (officer.lookIn <= 0) {
        // This search takes time. So it waits for the officer's own step, as the
        // look along the trail does.
        officer.carTurn = nextTurnAroundCars(solids, cars, position, goal, officer.carTurn);
    }
    // With no way around, they run at the car. If that does not help, they are
    // stuck, and go back.
    return officer.carTurn.value_or(goal);
}

Vec2 runTo(Officer& officer, Vec2 position, Vec2 goal, const CollisionMap& solids,
           std::span<const TurnedBox> cars) {
    Vec2 way = sub(aroundCars(officer, position, goal, solids, cars), position);
    // Two officers who run straight at each other push with the same force, and
    // neither gets anywhere. So both step to their right, like people who meet on
    // a sidewalk. If that does not help, they step to their left a second later.
    const int tries = officer.stuckSteps / kOfficerSidestepEvery;
    if (tries > 0 && officer.stuckSteps % kOfficerSidestepEvery < kOfficerSidestepSteps) {
        way = scaled(leftOf(way), tries % 2 == 1 ? -1.0F : 1.0F);
    }
    const float distance = lengthOf(way);
    if (!(distance > 0.0F)) {
        return {}; // already there, and dividing by 0 gives no direction
    }
    officer.facing = turnToward(officer.facing, way, kStep);
    return scaled(way, kOfficerRunSpeed / distance);
}

// Runs toward `target` over the player's trail.
Vec2 followTrail(Officer& officer, Vec2 position, Vec2 target, const Trail& trail,
                 const CollisionMap& solids, std::span<const TurnedBox> cars) {
    std::optional<Vec2> place = officer.crumb ? trail.at(*officer.crumb) : std::nullopt;
    const bool reached = place && lengthOf(sub(*place, position)) <= kCrumbReach;
    // At 8.5 m/s, a crumb is only 7 steps away. So an officer who reached one
    // looks at once. Else they would run back and forth at the crumb until then.
    if (officer.lookIn <= 0 || reached) {
        officer.knowsWay = nextOnTrail(trail, solids, position, target, officer.crumb).has_value();
        place = officer.crumb ? trail.at(*officer.crumb) : std::nullopt;
    }
    if (!officer.knowsWay) {
        return {};
    }
    while (place && carCovers(cars, *place)) {
        place = trail.at(++*officer.crumb); // a car stopped on it: on to the next one
    }
    // No crumb means straight to the target. Between two looks it moves, so
    // the officer runs to where it is now.
    return runTo(officer, position, place.value_or(target), solids, cars);
}

Vec2 chase(Officer& officer, const OfficerView& view, const Trail& trail,
           const CollisionMap& solids, std::span<const TurnedBox> cars) {
    const Vec2 player = view.orders.place;
    // The free line matters: a garden wall is thin enough to stand 1 m from
    // the player on its other side.
    if (canSee(solids, view.position, player, kOfficerStopDistance)) {
        return standAndFace(officer, sub(player, view.position));
    }
    return followTrail(officer, view.position, player, trail, solids, cars);
}

Vec2 search(Officer& officer, const OfficerView& view, const Trail& trail,
            const CollisionMap& solids, std::span<const TurnedBox> cars) {
    const Vec2 place = view.orders.place;
    if (lengthOf(sub(place, officer.searchPlace)) > 0.0F) {
        officer.searchPlace = place; // a new place: look around there for the full time
        officer.searchSteps = 0;
    }
    if (!canSee(solids, view.position, place, kOfficerStopDistance)) {
        return followTrail(officer, view.position, place, trail, solids, cars);
    }
    if (++officer.searchSteps >= kOfficerSearchSteps) {
        enter(officer, OfficerState::Return);
    }
    const float angle = officer.facing + kLookAroundTurn;
    return standAndFace(officer, {std::cos(angle), std::sin(angle)});
}

// Takes the crumbs off that the officer has reached. Being close is not enough:
// at the end of a garden wall, the next crumb may still be behind the wall. So
// they run on until the way to the next one is free, or until they are right on
// this one. A crumb under a car goes too, because nobody can reach it.
void takeReachedCrumbs(std::vector<Vec2>& way, Vec2 position, Vec2 door, const CollisionMap& solids,
                       std::span<const TurnedBox> cars) {
    while (!way.empty()) {
        if (carCovers(cars, way.back())) {
            way.pop_back();
            continue;
        }
        const float distance = lengthOf(sub(way.back(), position));
        const Vec2 next = way.size() > 1 ? way[way.size() - 2] : door;
        if (distance > kCrumbReach ||
            (distance > kOnCrumb && !stripIsFree(solids, position, next))) {
            return;
        }
        way.pop_back();
    }
}

Vec2 goBack(Officer& officer, const OfficerView& view, const CollisionMap& solids,
            std::span<const TurnedBox> cars) {
    if (!view.door) {
        officer.stuckSteps = 0;
        return {}; // the car is gone
    }
    // The free line keeps them from getting in through a garden wall.
    if (canSee(solids, view.position, *view.door, kOfficerDoorReach)) {
        enter(officer, OfficerState::InCar);
        return {};
    }
    if (officer.gaveUp) {
        return {};
    }
    std::vector<Vec2>& way = officer.wayBack;
    takeReachedCrumbs(way, view.position, *view.door, solids, cars);
    return runTo(officer, view.position, way.empty() ? *view.door : way.back(), solids, cars);
}

// Counts the steps without headway, and gives up when there are too many.
// Returns true if the officer must stand still now.
bool giveUpIfStuck(Officer& officer, Vec2 position) {
    if (!isRunning(officer.state) || officer.stuckSteps == 0 ||
        lengthOf(sub(position, officer.headwayAt)) > kOfficerHeadway) {
        officer.headwayAt = position;
        officer.stuckSteps = 0;
    }
    if (++officer.stuckSteps <= kOfficerStuckSteps) {
        // The first step aside starts now (see runTo()). From here on, headway
        // is measured from here. They may have slid along the obstacle before.
        // Without this, that slide and a step aside could add up to headway,
        // and somebody with no way around would try for good.
        if (officer.stuckSteps == kOfficerSidestepEvery) {
            officer.headwayAt = position;
        }
        return false;
    }
    if (officer.state == OfficerState::Return) {
        officer.gaveUp = true;
    } else {
        enter(officer, OfficerState::Return);
        officer.mustLoseSight = true;
    }
    officer.stuckSteps = 0;
    return true;
}

// Lies on the ground, and gets up. Returns true while that lasts.
bool lieDown(Officer& officer, bool knocked) {
    if (knocked && canBeKnockedDown(officer)) {
        // From getting up, the fall starts at the height they have reached.
        officer.downSteps = static_cast<int>(downAmount(officer) * kFallSeconds * kSimHz);
        if (officer.state != OfficerState::Down) {
            officer.wasReturning = officer.state == OfficerState::Return;
        }
        enter(officer, OfficerState::Down);
    }
    if (officer.state != OfficerState::Down) {
        return false;
    }
    if (++officer.downSteps <= kStandAgainSteps) {
        return true;
    }
    // Up again. decide() finds the right state. The car may have thrown them
    // far, so an old crumb is of no use, and a new try is worth it.
    enter(officer, officer.wasReturning ? OfficerState::Return : OfficerState::Chase);
    officer.crumb.reset();
    officer.gaveUp = false;
    officer.downSteps = 0;
    return false;
}

} // namespace

Officer officerAtDoor(Vec2 door, float facing, std::size_t number) {
    Officer officer;
    officer.state = OfficerState::Chase;
    officer.facing = facing;
    officer.lookIn = static_cast<int>(number % kOfficerLookSteps);
    officer.wayBack.push_back(door);
    return officer;
}

Vec2 stepOfficer(Officer& officer, const OfficerView& view, const Trail& trail,
                 const CollisionMap& solids, std::span<const TurnedBox> standingCars) {
    if (officer.state == OfficerState::InCar || isBroken(view)) {
        return {};
    }
    // The clock for the looks runs in every state. So two officers who start
    // in different steps never end up in the same one.
    officer.lookIn = officer.lookIn > 0 ? officer.lookIn - 1 : kOfficerLookSteps - 1;
    watchDriver(officer, view.orders);
    if (officer.state != OfficerState::Return) {
        rememberWay(officer, view.position, solids);
    }
    if (lieDown(officer, view.knocked)) {
        return {};
    }
    decide(officer, view);
    if (giveUpIfStuck(officer, view.position)) {
        return {};
    }
    switch (officer.state) {
    case OfficerState::Chase:
        return chase(officer, view, trail, solids, standingCars);
    case OfficerState::Aim:
        return standAndFace(officer, sub(view.orders.aim, view.position));
    case OfficerState::Search:
        return search(officer, view, trail, solids, standingCars);
    case OfficerState::Return:
        return goBack(officer, view, solids, standingCars);
    default:
        return {};
    }
}

bool canBeKnockedDown(const Officer& officer) {
    return officer.state != OfficerState::Down || officer.downSteps >= kLieSteps;
}

float downAmount(const Officer& officer) {
    if (officer.state != OfficerState::Down) {
        return 0.0F;
    }
    const float seconds = static_cast<float>(officer.downSteps) * kStep;
    return officer.downSteps <= kLieSteps
               ? std::min(seconds / kFallSeconds, 1.0F)
               : std::max(1.0F - ((seconds - kDownSeconds) / kGetUpSeconds), 0.0F);
}

} // namespace haganav::core
