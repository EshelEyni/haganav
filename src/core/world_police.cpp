// The part of World that writes down the player's crimes (#410), what the law
// does about them (#416), and the officers on foot (#419). World's functions
// already fill world.cpp and world_combat.cpp, so these got a file of their own.

#include "core/combat/health.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians.hpp"
#include "core/police/around_cars.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/police/officer.hpp"
#include "core/police/officers.hpp"
#include "core/police/orders.hpp"
#include "core/police/police_cars.hpp"
#include "core/police/sight.hpp"
#include "core/police/wanted.hpp"
#include "core/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace haganav::core {

Officers& World::officersInCity() {
    if (!officers_) {
        throw std::out_of_range("the test scene has no officers");
    }
    return *officers_;
}

void World::placeOfficer(std::size_t slot, Vec2 at) {
    officersInCity().place(physics_, slot, at);
}

void World::setOfficerBodyOn(std::size_t slot, bool on) {
    officersInCity().setBodyOn(physics_, slot, on);
}

void World::setOfficerControl(std::size_t slot, Vec2 velocity) {
    officersInCity().setControl(physics_, slot, velocity);
}

void World::setOfficerHealth(std::size_t slot, const Health& health) {
    officersInCity().setHealth(slot, health);
}

void World::moveOfficers() {
    if (!officers_ || !solids_) {
        return; // the test scene has no officers, and no CollisionMap
    }
    officers_->beforeStep(physics_, orders_, trail_, *solids_, [this](Vec2 near) {
        return cars_.standingNear(physics_, near, kCarsInWayReach);
    });
}

void World::noteCrime(CrimeKind kind) {
    if (playerOut_) {
        return; // such as a car that still rolls into somebody
    }
    crimes_.push_back({.kind = kind, .at = playerPosition_, .car = playerCar_, .tick = tick_});
    crimeLog_.note(kind);
}

void World::noteStolenCar(std::size_t car) {
    if (std::ranges::find(takenCars_, car) != takenCars_.end()) {
        return; // it is the player's own by now
    }
    takenCars_.push_back(car);
    noteCrime(CrimeKind::StealCar);
}

void World::noteKnockdowns() {
    // The test scene has neither pedestrians nor officers.
    for (std::size_t n = pedestrians_ ? pedestrians_->knockedByPlayer().size() : 0; n > 0; --n) {
        noteCrime(CrimeKind::HurtPerson);
    }
    for (std::size_t n = officers_ ? officers_->knockedByPlayer() : 0; n > 0; --n) {
        noteCrime(CrimeKind::HurtOfficer);
    }
}

void World::noteCarBlow(Vec2 velocityBefore) {
    if (!playerCar_) {
        return;
    }
    const Vec2 after = cars_.velocity(physics_, *playerCar_);
    const Vec2 change{after.x - velocityBefore.x, after.y - velocityBefore.y};
    const float blow = std::hypot(change.x, change.y);
    // Both tests are written as "not at least", so a NaN speed is no crime.
    if (!(blow >= kCarBlowChange)) {
        return;
    }
    // The blow pushes the player's car away from what it hit. So this is how
    // fast the car itself drove into that thing.
    const float into = -((velocityBefore.x * change.x) + (velocityBefore.y * change.y)) / blow;
    if (!(into >= kCarBlowSpeed)) {
        return;
    }
    const b2BodyId own = cars_.body(*playerCar_);
    // Police who chase the player push and ram them. Without this rule, each
    // blow could raise the wanted level.
    const bool wanted = wanted_.phase != ChasePhase::None;
    const bool hitCar = std::ranges::any_of(cars_.awakeCars(), [this, own, wanted](std::size_t i) {
        const bool counts = !wanted || !cars_.isPolice(i);
        return counts && physics_.pushedInLastStep(own, cars_.body(i));
    });
    if (hitCar) {
        noteCrime(CrimeKind::HitCar);
    }
}

void World::startWanted(int level) {
    const int points = atLevel(kLevelPoints, level);
    if (points <= 0) {
        return;
    }
    wanted_ = Wanted{.points = points,
                     .phase = ChasePhase::Search,
                     .lastSeen = playerPosition_,
                     .lastSeenTick = tick_,
                     .car = playerCar_};
    searchSteps_ = 0;
    crimeLog_.startChase(points);
}

bool World::policeSee(Vec2 point, float cap) const {
    // The test scene has no police, and no CollisionMap.
    return police_ && solids_ && PoliceCars::see(cars_, *solids_, point, cap);
}

void World::enforceLaw() {
    if (playerOut_) {
        // Old orders would let the police go on. The calls stop too, and
        // wakeUp() will clear them.
        orders_ = {};
        // The player may have done something in the very step in which they
        // fell. Nobody reacts to it any more.
        for (const Crime& crime : crimes_) {
            crimeLog_.settle(crime.kind, CrimeFate::Unseen);
        }
        return;
    }
    const std::uint64_t lastNews = wanted_.lastSeenTick;
    for (const Crime& crime : calls_.step()) {
        learnOf(wanted_, crime);
        crimeLog_.callLanded(crime.kind);
    }
    for (const Crime& crime : crimes_) {
        // No sightCap() here. Whoever sees the crime knows who did it, also in
        // a car that nobody looks for.
        const bool policeSaw = policeSee(crime.at, std::numeric_limits<float>::infinity());
        const CrimeFate fate =
            judgeCrime(crime, policeSaw, witnessesOf(crime.at), calls_, repeats_);
        crimeLog_.settle(crime.kind, fate);
        if (fate == CrimeFate::Seen) {
            learnOf(wanted_, crime);
        }
    }
    stepChase(lastNews);
    growTrail();
    // The oldest place falls out here. So the array holds this step and the
    // kAimDelaySteps before it.
    recentPlaces_.at(tick_ % recentPlaces_.size()) = playerPosition_;
    orders_ = makeOrders();
}

std::vector<Witness> World::witnessesOf(Vec2 at) const {
    std::vector<Witness> witnesses;
    if (!pedestrians_ || !solids_) {
        return witnesses; // the test scene has no pedestrians, and no CollisionMap
    }
    for (std::size_t i = 0; i < pedestrians_->count(); ++i) {
        if (!pedestrians_->active(i)) {
            continue;
        }
        const Vec2 eye = pedestrians_->position(i);
        if (canSee(*solids_, eye, at, kWitnessSight)) {
            witnesses.push_back(
                {.id = pedestrians_->id(i), .distance = std::hypot(eye.x - at.x, eye.y - at.y)});
        }
    }
    return witnesses;
}

void World::stepChase(std::uint64_t lastNews) {
    if (wanted_.phase == ChasePhase::None) {
        return;
    }
    // No slot is blocked until #424 fills that in.
    const WantedInput input{.seen = policeSee(playerPosition_, sightCap(wanted_, playerCar_)),
                            .policeAtScene =
                                police_ && PoliceCars::atScene(cars_, wanted_.lastSeen),
                            .player = playerPosition_,
                            .carNow = playerCar_,
                            .tick = tick_};
    stepWanted(wanted_, input);
    if (wanted_.phase == ChasePhase::None) {
        ++chasesEscaped_;
        trail_.clear();
        crimeLog_.endChase();
    }
    if (wanted_.phase != ChasePhase::Search || wanted_.lastSeenTick != lastNews) {
        searchSteps_ = 0; // no search, or newer news started it again
    }
    if (wanted_.phase == ChasePhase::Search && !input.policeBlocked) {
        ++searchSteps_;
    }
}

void World::growTrail() {
    const bool grows = wanted_.phase == ChasePhase::Chase && !playerCar_;
    if (grows && !trailGrows_) {
        // The trail starts again after a pause: a search, or a drive. The old
        // crumbs may lie behind a wall from here, and Trail::add() would not
        // notice that within kTrailJump.
        trail_.clear();
    }
    if (grows) {
        trail_.add(playerPosition_);
    }
    trailGrows_ = grows;
}

PoliceOrders World::makeOrders() const {
    PoliceOrders orders;
    if (wanted_.phase == ChasePhase::None) {
        return orders;
    }
    orders.level = wanted_.level();
    orders.phase = wanted_.phase;
    orders.place = wanted_.lastSeen; // in a chase, that is where the player is now
    orders.car = wanted_.car;
    if (wanted_.phase == ChasePhase::Chase) {
        orders.velocity =
            playerCar_ ? cars_.velocity(physics_, *playerCar_) : physics_.velocity(player_);
        // One slot after the newest place comes the oldest one.
        orders.aim = recentPlaces_.at((tick_ + 1) % recentPlaces_.size());
        orders.mayShoot = atLevel(kMaxShooters, orders.level) > 0 && wanted_.unseenSteps == 0;
    }
    return orders;
}

void World::clearWanted() {
    wanted_ = {};
    calls_.clear(); // not `= {}`: the counts must stay
    repeats_ = {};
    trail_.clear();
    trailGrows_ = false;
    orders_ = {};
    searchSteps_ = 0;
    crimeLog_.endChase();
    if (officers_) {
        officers_->removeAll(physics_);
    }
}

std::vector<Caller> World::callers() const {
    std::vector<Caller> callers;
    for (std::size_t i = 0; i < pedestrianCount(); ++i) {
        const bool calls = pedestrianActive(i) &&
                           std::ranges::any_of(calls_.all(), [id = people().id(i)](const Call& c) {
                               return std::ranges::find(c.callers, id) != c.callers.end();
                           });
        if (calls) {
            callers.push_back({.position = pedestrianPosition(i),
                               .previousPosition = previousPedestrianPosition(i),
                               .facing = pedestrianFacing(i),
                               .previousFacing = previousPedestrianFacing(i),
                               .down = pedestrianDown(i)});
        }
    }
    return callers;
}

void World::checkOfficers(std::vector<std::string>& broken) const {
    if (!officers_) {
        return; // the test scene has no officers
    }
    const auto report = [&broken](std::size_t i, std::string_view rule) {
        broken.push_back("officer " + std::to_string(i) + " " + std::string(rule));
    };
    std::vector<PersonOnStreet> onStreet;
    for (std::size_t i = 0; i < officers_->count(); ++i) {
        if (const std::optional<std::string_view> problem = officers_->bodyProblem(physics_, i)) {
            report(i, *problem);
        }
        if (!officers_->active(i)) {
            continue;
        }
        const Vec2 at = officers_->position(i);
        if (!insideArea(at)) {
            report(i, "is outside the area or not finite");
            continue;
        }
        onStreet.push_back({.slot = i, .at = at, .hitByPlayer = officers_->hitByPlayer(i)});
        // The same rules as for a pedestrian (see checkPedestrians()).
        if (touchesSolid(at, kPedestrianRadius - kSolidOverlapTolerance)) {
            report(i, "is inside a solid");
        }
        const Vec2 control = officers_->control(i);
        // Written as "not within" on purpose: a NaN speed is reported.
        if (!(std::hypot(control.x, control.y) <= kOfficerRunSpeed + kPedestrianSpeedTolerance)) {
            report(i, "controls ask for more than a run");
        }
        // NaN fails both compares, so broken health is reported too.
        const float health = officers_->health(i).points;
        const bool alive = health > 0.0F && health <= kMaxHealth;
        if (!alive) {
            report(i, "is dead but still walks");
        }
    }
    checkCarsSinkInto("officer", onStreet, broken);
}

void World::checkCrimes(std::vector<std::string>& broken) const {
    // Pedestrians and Officers count the deaths, and turnAndFire() counts the
    // shots. The log can be lower: nothing is noted while the player is out.
    // Each pool on its own, so a mix-up of the two shows.
    const std::uint64_t people = pedestrians_ ? pedestrians_->killsByPlayer() : 0;
    const std::uint64_t police = officers_ ? officers_->killsBy(HarmedBy::Player) : 0;
    if (crimeLog_.count(CrimeKind::KillPerson) > people ||
        crimeLog_.count(CrimeKind::KillOfficer) > police) {
        broken.emplace_back("the player is blamed for a death they did not cause");
    }
    if (crimeLog_.count(CrimeKind::Shooting) > shotsFired_) {
        broken.emplace_back("more shootings than shots");
    }
    // Every crime has exactly one fate, and so does every call.
    const std::uint64_t called = crimeLog_.count(CrimeFate::Called);
    const std::uint64_t settled = crimeLog_.count(CrimeFate::Seen) + called +
                                  crimeLog_.count(CrimeFate::Unseen) +
                                  crimeLog_.count(CrimeFate::Repeated);
    const std::uint64_t lost = static_cast<std::uint64_t>(calls_.stopped()) +
                               static_cast<std::uint64_t>(calls_.refused()) +
                               static_cast<std::uint64_t>(calls_.removed());
    if (settled != crimeLog_.total() ||
        called != calls_.all().size() + crimeLog_.callsLanded() + lost) {
        broken.emplace_back("the crimes do not add up");
    }
}

void World::checkWanted(std::vector<std::string>& broken) const {
    // While the player is out, the calls stand still. So only the other
    // parts of the rule hold then.
    const auto callOk = [this](const Call& call) {
        const bool callersOk = !call.callers.empty() && call.callers.size() <= kMaxCallers &&
                               std::ranges::find(call.callers, 0U) == call.callers.end();
        // tick_ already counts the step that just ended. It was the first one
        // of a call that has all of its kReportSteps left.
        const std::uint64_t lands = call.crime.tick + 1 + static_cast<std::uint64_t>(kReportSteps);
        const bool timeOk =
            call.stepsLeft > 0 && call.stepsLeft <= kReportSteps &&
            (playerOut_ || tick_ + static_cast<std::uint64_t>(call.stepsLeft) == lands);
        return callersOk && timeOk && ruleOf(call.crime.kind).known == KnownBy::PoliceOrCaller;
    };
    if (calls_.all().size() > kMaxCalls || !std::ranges::all_of(calls_.all(), callOk)) {
        broken.emplace_back("a call is broken");
    }
    // Waking up ends the chase and the calls. A crime from the step of the move
    // itself, or later, is a new one. So look only for older news.
    if (lastWakeVisit_) {
        const std::uint64_t moved = lastWakeVisit_->tick;
        const bool oldChase = wanted_.phase != ChasePhase::None && wanted_.lastSeenTick < moved;
        const bool oldCall = std::ranges::any_of(
            calls_.all(), [moved](const Call& call) { return call.crime.tick < moved; });
        if (oldChase || oldCall) {
            broken.emplace_back("still wanted after waking up");
        }
    }

    // The log adds up the points on its own.
    const bool isWanted = wanted_.phase != ChasePhase::None;
    if (wanted_.level() != levelOf(crimeLog_.chasePoints()) || (wanted_.level() > 0) != isWanted) {
        broken.emplace_back("the wanted level does not match the crimes");
    }
    if (isWanted && crimeLog_.chasePoints() <= 0) {
        broken.emplace_back("a chase with no crime");
    }
    // The longest search: no police ever come, and the player stays on foot. A
    // level that rises during the search makes the limit higher.
    if (searchSteps_ > kArrivalSteps + atLevel(kHidingSteps, wanted_.level())) {
        broken.emplace_back("the search takes too long");
    }
}

} // namespace haganav::core
