#include "core/police/officers.hpp"

#include "core/collision_map.hpp"
#include "core/combat/health.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/police/officer.hpp"
#include "core/police/orders.hpp"
#include "core/police/sight.hpp"
#include "core/police/trail.hpp"
#include "core/walk_cycle.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

Officers::Officers(PhysicsWorld& physics, Vec2 restSpot) {
    slots_.resize(kMaxOfficers);
    for (Slot& slot : slots_) {
        // The same body as a pedestrian's, with the same sweep: an officer
        // stops at a wall, and does not sink into it.
        slot.body = physics.addDynamicCircle(restSpot, kPedestrianRadius, kPedestrianDensity,
                                             BodyStart::Off);
        physics.setSafetyFactor(slot.body, kPlayerSafetyFactor);
        slot.position = physics.position(slot.body);
        slot.previousPosition = slot.position;
    }
}

std::size_t Officers::activeCount() const {
    return static_cast<std::size_t>(std::ranges::count_if(slots_, isOut));
}

std::optional<std::size_t> Officers::indexOf(b2BodyId body) const {
    const auto found = std::ranges::find_if(
        slots_, [body](const Slot& slot) { return B2_ID_EQUALS(slot.body, body); });
    if (found == slots_.end()) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(found - slots_.begin());
}

void Officers::place(PhysicsWorld& physics, std::size_t i, Vec2 at) {
    Slot& slot = slots_.at(i);
    // Move the body first, then turn it on, as World::standPlayer() does.
    physics.teleport(slot.body, at);
    physics.setEnabled(slot.body, true);
    const Vec2 position = physics.position(slot.body);
    // Everything that is not listed starts anew: no control, no excuse, full
    // health and the neutral pose.
    slot = Slot{.body = slot.body,
                .officer = officerAtDoor(position, slot.officer.facing, i),
                .position = position,
                .previousPosition = position,
                .previousFacing = slot.officer.facing};
}

void Officers::remove(PhysicsWorld& physics, std::size_t i) {
    Slot& slot = slots_.at(i);
    // Turning the body off stops it too. Box2D keeps no speed for a body that
    // is off.
    physics.setEnabled(slot.body, false);
    slot.officer = Officer{.facing = slot.officer.facing};
}

void Officers::removeAll(PhysicsWorld& physics) {
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        if (active(i)) {
            remove(physics, i);
        }
    }
}

void Officers::beforeStep(PhysicsWorld& physics, const PoliceOrders& orders, const Trail& trail,
                          const CollisionMap& solids, const StandingCars& standingCars) {
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        Slot& slot = slots_[i];
        if (!isOut(slot)) {
            continue;
        }
        slot.previousPosition = slot.position;
        slot.previousFacing = slot.officer.facing;
        slot.previousWalk = slot.walk;
        const OfficerView view{.position = slot.position,
                               .door = std::nullopt,
                               .orders = orders,
                               .seesPlayer =
                                   orders.phase == ChasePhase::Chase &&
                                   canSee(solids, slot.position, orders.place, kOfficerSight),
                               .knocked = slot.knocked};
        slot.knocked = false; // the brain hears of a knock once
        const Vec2 wanted =
            stepOfficer(slot.officer, view, trail, solids, standingCars(slot.position));
        if (isOut(slot)) {
            setControl(physics, i, wanted);
        } else {
            remove(physics, i); // they got into their car
        }
    }
}

void Officers::setControl(PhysicsWorld& physics, std::size_t i, Vec2 velocity) {
    Slot& slot = slots_.at(i);
    slot.control = velocity;
    physics.setVelocity(slot.body, velocity);
}

void Officers::afterStep(const PhysicsWorld& physics, std::span<const CarView> cars, float dt) {
    knockedByPlayer_ = 0;
    for (Slot& slot : slots_) {
        if (!isOut(slot)) {
            continue;
        }
        slot.position = physics.position(slot.body);
        // The legs move by how far the body really went. Against a wall they
        // stop too.
        const float moved = std::hypot(slot.position.x - slot.previousPosition.x,
                                       slot.position.y - slot.previousPosition.y);
        slot.walk = advanceWalk(slot.walk, moved, dt, kPedestrianGait);
        // The motion is still the one from the step before. See
        // Pedestrians::afterStep() for the reason.
        if (const std::optional<CarHit> hit = hardestHit(cars, slot.position, slot.motion)) {
            if (hit->speed > kCarKillSpeed) {
                harmOfficer(slot, kMaxHealth, hit->by);
            } else if (canBeKnockedDown(slot.officer)) {
                slot.knocked = true;
                ++knockdowns_;
                knockedByPlayer_ += hit->by == HarmedBy::Player ? 1 : 0;
            }
        }
        if (dt > 0.0F) {
            slot.motion = {(slot.position.x - slot.previousPosition.x) / dt,
                           (slot.position.y - slot.previousPosition.y) / dt};
        }
    }
}

void Officers::harm(std::size_t i, float damage, HarmedBy by) {
    harmOfficer(slots_.at(i), damage, by);
}

void Officers::harmOfficer(Slot& slot, float damage, HarmedBy by) {
    const bool lived = !core::isOut(slot.health);
    // core:: is needed here. Inside the class, the plain names mean the member
    // functions.
    core::harm(slot.health, damage);
    if (lived && core::isOut(slot.health)) {
        slot.killedBy = by; // the first cause of death stays
    }
}

void Officers::kill(PhysicsWorld& physics, std::size_t i) {
    if (!active(i)) {
        return;
    }
    ++killsBy_.at(static_cast<std::size_t>(killedBy(i)));
    ++kills_;
    remove(physics, i); // it keeps the health, so the slot still says "dead"
}

void Officers::notePlayerCar(const PhysicsWorld& physics,
                             const std::optional<Pedestrians::PlayerCar>& playerCar) {
    for (Slot& slot : slots_) {
        if (isOut(slot)) {
            slot.playerHitStepsLeft = Pedestrians::hitExcuseLeft(
                slot.playerHitStepsLeft, physics, slot.body, slot.position, playerCar);
        }
    }
}

std::vector<Vec2> Officers::bodyPlaces(const PhysicsWorld& physics) const {
    std::vector<Vec2> places;
    for (const Slot& slot : slots_) {
        if (isOut(slot)) {
            places.push_back(physics.position(slot.body));
        }
    }
    return places;
}

void Officers::addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const {
    for (const Slot& slot : slots_) {
        if (isOut(slot)) {
            const Vec2 v = physics.velocity(slot.body);
            bodies.push_back(MovingBody{slot.position, kPedestrianRadius, std::hypot(v.x, v.y)});
        }
    }
}

bool Officers::touches(Vec2 center, float radius) const {
    return std::ranges::any_of(slots_, [center, radius](const Slot& slot) {
        // Written as "not apart" on purpose: a NaN distance counts as touching.
        return isOut(slot) && !(std::hypot(center.x - slot.position.x, center.y - slot.position.y) >
                                radius + kPedestrianRadius);
    });
}

std::optional<std::string_view> Officers::bodyProblem(const PhysicsWorld& physics,
                                                      std::size_t i) const {
    const Slot& slot = slots_.at(i);
    const bool on = physics.enabled(slot.body);
    if (isOut(slot) && !on) {
        return "is on the street, but its body is turned off";
    }
    if (!isOut(slot) && on) {
        return "has a body in the car";
    }
    return std::nullopt;
}

void Officers::setBodyOn(PhysicsWorld& physics, std::size_t i, bool on) {
    physics.setEnabled(slots_.at(i).body, on);
}

} // namespace haganav::core
