#include "core/people/pedestrians.hpp"

#include "core/art/mulberry32.hpp"
#include "core/collision_map.hpp"
#include "core/combat/health.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walk_network.hpp"
#include "core/people/walker.hpp"
#include "core/physics_world.hpp"
#include "core/spawn_ring.hpp"
#include "core/walk_cycle.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

} // namespace

Pedestrians::SpawnLines Pedestrians::findSpawnLines(const WalkNetwork& network) {
    // A crossing lies in the road. Nobody should appear there.
    std::vector<std::size_t> links;
    std::vector<std::vector<Vec2>> lines;
    const std::span<const WalkLink> all = network.links();
    for (std::size_t i = 0; i < all.size(); ++i) {
        if (all[i].kind != WalkLinkKind::Crossing) {
            links.push_back(i);
            lines.push_back(all[i].points);
        }
    }
    // The sampler copies what it needs, so `lines` may go away after this.
    return {std::move(links), SpawnSampler(lines)};
}

Pedestrians::Pedestrians(PhysicsWorld& physics, WalkNetwork network, Vec2 restSpot)
    : network_(std::move(network)), spawnLines_(findSpawnLines(network_)) {
    slots_.resize(kMaxPedestrians);
    for (Slot& slot : slots_) {
        // Each body starts turned off, so all the slots can wait on the
        // same spot without touching each other or anything else.
        slot.body = physics.addDynamicCircle(restSpot, kPedestrianRadius, kPedestrianDensity,
                                             BodyStart::Off);
        // The player's sweep, so a walker stops at a wall instead of
        // sinking into it (see kPlayerSafetyFactor). Box2D keeps it while
        // the body is off.
        physics.setSafetyFactor(slot.body, kPlayerSafetyFactor);
        slot.position = physics.position(slot.body);
        slot.previousPosition = slot.position;
    }
}

std::size_t Pedestrians::activeCount() const {
    return static_cast<std::size_t>(
        std::ranges::count_if(slots_, [](const Slot& slot) { return slot.active; }));
}

std::optional<std::size_t> Pedestrians::indexOf(b2BodyId body) const {
    // The pool is small, and only a shot asks. So a plain search is fast
    // enough. Cars::indexOf() needs a map: there are thousands of cars.
    const auto found = std::ranges::find_if(
        slots_, [body](const Slot& slot) { return B2_ID_EQUALS(slot.body, body); });
    if (found == slots_.end()) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(found - slots_.begin());
}

float Pedestrians::controlSpeed(std::size_t i) const {
    const Vec2 control = slots_.at(i).control;
    return std::hypot(control.x, control.y);
}

void Pedestrians::beforeStep(PhysicsWorld& physics, SpawnView view, const Blocked& blocked,
                             const LimitMoves& limit, const Lookout& lookout, float dt) {
    for (Slot& slot : slots_) {
        slot.previousPosition = slot.position;
        slot.previousFacing = slot.facing;
        slot.previousWalk = slot.walk;
    }

    spawnCenter_ = view.center;
    ring_ = pedestrianRing(view.cameraDistance);
    despawn(physics, ring_, viewRadius(view.cameraDistance));
    if (filled_) {
        spawn(physics, ring_.inner, ring_.outer, blocked, kMaxSpawnsPerStep);
    } else {
        // The first step: fill the whole pool, from close by. Nothing has
        // been drawn yet, so nobody sees them appear. The step after refill()
        // does the same. A try can miss, for example on a spot too close to a
        // car, so allow a few extra tries.
        spawn(physics, kFirstFillInner, ring_.outer, blocked, kFirstFillTries);
        filled_ = true;
    }

    // The fast cars and the running player, found once for everyone. Each
    // person then keeps the ones near them. One vector holds each person's
    // threats in turn, so its memory is reused.
    const std::vector<ThreatSource> sources = threatSources(lookout.cars, lookout.player);
    std::vector<Threat> threats;
    std::vector<Vec2> places;
    std::vector<Vec2> controls;
    for (Slot& slot : slots_) {
        if (!slot.active) {
            continue;
        }
        threatsNear(sources, slot.position, threats);
        WalkerSurroundings around{
            .threats = threats, .knocked = slot.knocked, .danger = slot.danger};
        // Only a person who waits at a crossing asks if it is clear. The
        // test looks at every car, so the others skip it.
        if (slot.walker.state == WalkerState::WaitToCross) {
            around.crossingClear = crossingClear(slot.walker.link, lookout);
        }
        slot.knocked = false; // the brain hears of a knock once
        slot.danger.reset();  // and of a shot
        slot.control = stepWalker(slot.walker, network_, slot.position, around, slot.rng, dt);
        slot.facing = slot.walker.facing;
        places.push_back(slot.position);
        controls.push_back(slot.control);
    }
    // A person cannot push a car, just as the player cannot. Box2D alone
    // would let a person who walks into a car hold it back, because the
    // brain sets their speed again in every step. Then a moving car can
    // sink into them. Nor can people push each other into a car (#237).
    limit(places, controls);
    auto control = controls.begin();
    for (Slot& slot : slots_) {
        if (!slot.active) {
            continue;
        }
        // A car in the way counts as a push, as a wall does (see
        // kPushedSpeed). The person may slide along its side, off the
        // sidewalk.
        if (distanceBetween(slot.control, *control) > 0.0F) {
            slot.pushedStepsLeft = kPushedMemorySteps;
        }
        slot.control = *control++;
        physics.setVelocity(slot.body, slot.control);
    }
}

void Pedestrians::afterStep(const PhysicsWorld& physics, std::span<const CarView> cars, float dt) {
    knockedByPlayer_.clear();
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        Slot& slot = slots_[i];
        if (!slot.active) {
            continue;
        }
        slot.position = physics.position(slot.body);
        // The walk cycle moves by how far the body really went, as the
        // player's does. The brain keeps a cycle of its own, from the speed
        // it asked for. That one would walk on the spot against a wall.
        const float moved = distanceBetween(slot.previousPosition, slot.position);
        slot.walk = advanceWalk(slot.walk, moved, dt, kPedestrianGait);
        // Where the controls alone would have taken the person. Anything
        // that moved them more than kPushedSpeed away from it pushed them.
        const Vec2 aimed{slot.previousPosition.x + (slot.control.x * dt),
                         slot.previousPosition.y + (slot.control.y * dt)};
        // Written as "not within" on purpose: a NaN position counts as a
        // push. The area check reports the NaN itself.
        if (!(distanceBetween(aimed, slot.position) <= kPushedSpeed * dt)) {
            slot.pushedStepsLeft = kPushedMemorySteps;
        } else if (slot.pushedStepsLeft > 0) {
            --slot.pushedStepsLeft;
        }
        // A car that hit the person fast knocks them down, and one that hit
        // them very fast kills them. Their own speed is how fast they really
        // moved in the step before this one. Not this step: the hit itself
        // has already pushed them along. And not the speed their controls
        // asked for: a car that keeps pushing a person moves them at its own
        // speed, so it only pushes them.
        const std::optional<CarHit> hit = hardestHit(cars, slot.position, slot.motion);
        const bool killed = hit && hit->speed > kCarKillSpeed;
        if (killed) {
            // Take all their health, but leave them in the world. The traffic
            // has not looked at this step yet, and it must still see them. The
            // world calls kill() at the end of the step.
            harmPerson(slot, kMaxHealth, hit->by);
        }
        // A person who lies down already stays down: the brain ignores a
        // new knock then, so it does not count either. But a very fast hit
        // kills them there too.
        if (slot.knockStepsLeft > 0) {
            --slot.knockStepsLeft;
        } else if (hit && !killed && slot.walker.state != WalkerState::Down) {
            slot.knocked = true;
            slot.knockStepsLeft = kKnockCooldownSteps;
            ++knockdowns_;
            if (hit->by == HarmedBy::Player) {
                knockedByPlayer_.push_back(i);
            }
        }
        if (dt > 0.0F) {
            slot.motion = {(slot.position.x - slot.previousPosition.x) / dt,
                           (slot.position.y - slot.previousPosition.y) / dt};
        }
    }
}

void Pedestrians::notePlayerCar(const PhysicsWorld& physics,
                                const std::optional<PlayerCar>& playerCar) {
    for (Slot& slot : slots_) {
        if (slot.active) {
            slot.playerHitStepsLeft = hitExcuseLeft(slot.playerHitStepsLeft, physics, slot.body,
                                                    slot.position, playerCar);
        }
    }
}

int Pedestrians::hitExcuseLeft(int left, const PhysicsWorld& physics, b2BodyId body, Vec2 at,
                               const std::optional<PlayerCar>& playerCar) {
    // The same margin as for a knock. A car that just pushed a person
    // rests a few millimeters off them, so an exact touch could miss.
    if (playerCar && (circleTouchesBox(at, kPedestrianRadius + kKnockTouchMargin, playerCar->box) ||
                      physics.pushedInLastStep(body, playerCar->body))) {
        return kPlayerHitExcuseSteps;
    }
    return std::max(left - 1, 0);
}

bool Pedestrians::crossingClear(std::size_t link, const Lookout& lookout) const {
    const std::span<const WalkLink> links = network_.links();
    if (link >= links.size() || links[link].kind != WalkLinkKind::Crossing) {
        return true;
    }
    const std::optional<TurnedBox> strip = crossingStrip(links[link]);
    if (!strip) {
        return true; // a broken link: nothing to wait for
    }
    // The few moving cars first. The test of every car is slower, and it
    // only runs when no car is coming.
    return !carComing(lookout.cars, *strip) && !(lookout.carTouches && lookout.carTouches(*strip));
}

void Pedestrians::harm(std::size_t i, float damage, HarmedBy by) {
    harmPerson(slots_.at(i), damage, by);
}

void Pedestrians::harmPerson(Slot& slot, float damage, HarmedBy by) {
    const bool lived = !isOut(slot.health);
    // core:: is needed here. Inside the class, plain `harm` means the member
    // function above.
    core::harm(slot.health, damage);
    // A car and a bullet can both hit a person in one step. The one that took
    // the last health killed them. The other one only hit a dead person.
    if (lived && isOut(slot.health)) {
        slot.killedBy = by;
    }
}

void Pedestrians::hearShot(Vec2 shooter, std::optional<Vec2> hit) {
    for (Slot& slot : slots_) {
        if (!slot.active) {
            continue;
        }
        if (distanceBetween(slot.position, shooter) <= kShotHeardRange ||
            (hit && distanceBetween(slot.position, *hit) <= kHitHeardRange)) {
            slot.danger = shooter;
        }
    }
}

void Pedestrians::kill(PhysicsWorld& physics, std::size_t i) {
    Slot& slot = slots_.at(i);
    if (!slot.active) {
        return;
    }
    // Read the cause first: freeSlot() clears the slot.
    ++killsBy_.at(static_cast<std::size_t>(slot.killedBy));
    ++kills_;
    freeSlot(physics, slot);
}

void Pedestrians::forgetPerson(Slot& slot) {
    slot.id = 0;
    slot.control = {};
    slot.motion = {};
    slot.pushedStepsLeft = 0;
    slot.knocked = false;
    slot.knockStepsLeft = 0;
    slot.playerHitStepsLeft = 0;
    slot.health = {}; // full health
    slot.killedBy = HarmedBy::Nobody;
    slot.danger.reset();
    slot.walker.fleeTimer = 0.0F; // a free slot runs away from nothing
}

void Pedestrians::freeSlot(PhysicsWorld& physics, Slot& slot) {
    // Turning the body off stops it too. Box2D keeps no speed for a body
    // that is off.
    physics.setEnabled(slot.body, false);
    slot.active = false;
    forgetPerson(slot);
}

void Pedestrians::despawn(PhysicsWorld& physics, const SpawnRing& ring, float viewRadius) {
    for (Slot& slot : slots_) {
        if (!slot.active) {
            continue;
        }
        // The cheap distance tests come first. gaveUp() searches the network.
        const bool tooFar = shouldDespawn(slot.position, spawnCenter_, ring);
        const bool lostOutOfView =
            distanceBetween(slot.position, spawnCenter_) > viewRadius + kGaveUpViewMargin &&
            gaveUp(slot);
        if (tooFar || lostOutOfView) {
            freeSlot(physics, slot);
        }
    }
}

void Pedestrians::spawn(PhysicsWorld& physics, float inner, float outer, const Blocked& blocked,
                        std::size_t tries) {
    // A spot is free when a circle there is clear of everything, people too.
    const auto isBlocked = [this, &blocked](Vec2 p) {
        return blocked(p, kPedestrianSpawnClearance) || touches(p, kPedestrianSpawnClearance);
    };
    // A try counts even when it finds no spot. So a step with no free
    // sidewalk nearby never spends more than `tries` searches.
    for (std::size_t attempt = 0; attempt < tries; ++attempt) {
        const auto free = std::ranges::find_if(slots_, [](const Slot& s) { return !s.active; });
        if (free == slots_.end()) {
            return; // the pool is full
        }
        Slot& slot = *free;
        const std::optional<SpawnSpot> spot =
            spawnLines_.sampler.pick(spawnCenter_, inner, outer, rng_, isBlocked);
        if (!spot) {
            continue;
        }
        // Who the new person is. Each one gets their own seed, so their
        // walk does not depend on anyone else's.
        const std::uint32_t seed = rng_.nextU32();
        const std::uint32_t look = rng_.nextU32();
        const bool forward = rng_.below(2) == 0;
        const Walker walker =
            makeWalker(seed, network_, spawnLines_.links[spot->line], spot->station, forward);
        // The body starts on the person's place, kKeepRight off the line,
        // so the first step does not jerk them sideways. That spot must be
        // free too.
        const std::optional<Vec2> place = placeOf(walker, network_);
        if (!place || isBlocked(*place)) {
            continue;
        }
        // Move the body first, then turn it on, as World::standPlayer() does.
        physics.teleport(slot.body, *place);
        physics.setEnabled(slot.body, true);
        slot.active = true;
        slot.walker = walker;
        // walkSpeedOf() mixes kSpeedSeedMix into the seed, so the speed and
        // the brain's first choice still come from different numbers.
        slot.rng = Mulberry32(seed);
        slot.look = look;
        slot.position = physics.position(slot.body);
        slot.previousPosition = slot.position;
        slot.facing = walker.facing;
        slot.previousFacing = slot.facing;
        slot.walk = WalkState{};
        slot.previousWalk = slot.walk;
        forgetPerson(slot);
        slot.id = ++lastId_; // a plain counter, so it takes no random number
    }
}

bool Pedestrians::gaveUp(const Slot& slot) const {
    return slot.walker.state == WalkerState::Return &&
           !network_.nearest(slot.position, kReturnReach).has_value();
}

void Pedestrians::place(PhysicsWorld& physics, std::size_t i, Vec2 at) {
    Slot& slot = slots_.at(i);
    if (!slot.active) {
        return;
    }
    physics.teleport(slot.body, at);
    slot.position = physics.position(slot.body);
    slot.previousPosition = slot.position;
    slot.control = {};
    slot.motion = {};
}

std::vector<Vec2> Pedestrians::bodyPlaces(const PhysicsWorld& physics) const {
    std::vector<Vec2> places;
    places.reserve(slots_.size());
    for (const Slot& slot : slots_) {
        if (slot.active) {
            places.push_back(physics.position(slot.body));
        }
    }
    return places;
}

void Pedestrians::addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const {
    for (const Slot& slot : slots_) {
        if (!slot.active) {
            continue;
        }
        const Vec2 v = physics.velocity(slot.body);
        bodies.push_back(MovingBody{slot.position, kPedestrianRadius, std::hypot(v.x, v.y)});
    }
}

bool Pedestrians::touches(Vec2 center, float radius) const {
    return std::ranges::any_of(slots_, [center, radius](const Slot& slot) {
        // Written as "not apart" on purpose: a NaN distance counts as
        // touching, so a broken spot is never free.
        return slot.active &&
               !(distanceBetween(center, slot.position) > radius + kPedestrianRadius);
    });
}

std::optional<std::string_view> Pedestrians::bodyProblem(const PhysicsWorld& physics,
                                                         std::size_t i) const {
    const Slot& slot = slots_.at(i);
    const bool on = physics.enabled(slot.body);
    if (slot.active && !on) {
        return "is active, but its body is turned off";
    }
    if (!slot.active && on) {
        return "is inactive, but its body is turned on";
    }
    return std::nullopt;
}

bool Pedestrians::leftSidewalk(std::size_t i) const {
    const Slot& slot = slots_.at(i);
    const WalkerState state = slot.walker.state;
    const bool onLink = state == WalkerState::Walk || state == WalkerState::WaitToCross ||
                        state == WalkerState::Cross;
    if (!slot.active || !onLink || slot.pushedStepsLeft > 0) {
        return false;
    }
    return !network_.nearest(slot.position, kSidewalkReach).has_value();
}

bool Pedestrians::pastDespawn(std::size_t i) const {
    const Slot& slot = slots_.at(i);
    // Written as "not within" on purpose: a NaN distance is reported.
    return slot.active &&
           !(distanceBetween(slot.position, spawnCenter_) <= ring_.despawn + kDespawnSlack);
}

bool Pedestrians::hitByPlayer(std::size_t i) const {
    const Slot& slot = slots_.at(i);
    return slot.active && slot.playerHitStepsLeft > 0;
}

} // namespace haganav::core
