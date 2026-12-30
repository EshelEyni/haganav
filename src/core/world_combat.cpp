// The part of World that deals with the gun, the people it hits, the cash
// they drop, the spots where the player spends it, the player's health and
// armor, and waking up at a clinic or a police station. A class may spread its
// functions over several .cpp files. The header still lists them all, and the
// linker puts them together. world.cpp was long enough already.

#include "core/collision_map.hpp"
#include "core/combat/armor.hpp"
#include "core/combat/cash.hpp"
#include "core/combat/cash_spot.hpp"
#include "core/combat/clinic.hpp"
#include "core/combat/fallen.hpp"
#include "core/combat/health.hpp"
#include "core/combat/weapon.hpp"
#include "core/combat/weapon_spots.hpp"
#include "core/fixed_timestep.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/physics_world.hpp"
#include "core/player.hpp"
#include "core/police/crime.hpp"
#include "core/police/police_cars.hpp"
#include "core/spawn.hpp"
#include "core/spawn_ring.hpp"
#include "core/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kStep = static_cast<float>(kSimStepSeconds);

// The way from the player to the aim point, or std::nullopt if there is no
// clear way: no aim point, a broken one, or one inside the player's own
// circle. There a tiny move of the mouse would turn the player right around.
std::optional<Vec2> aimFrom(Vec2 player, std::optional<Vec2> aimPoint) {
    if (!aimPoint) {
        return std::nullopt;
    }
    const Vec2 way{aimPoint->x - player.x, aimPoint->y - player.y};
    const float distance = std::hypot(way.x, way.y);
    // NaN fails both tests, so a broken point gives no aim.
    if (!std::isfinite(distance) || !(distance > kPlayerRadius)) {
        return std::nullopt;
    }
    return way;
}

// True if `facing` points along `aim`, to within kFireFacingSlack.
bool facesAim(float facing, Vec2 aim) {
    // std::remainder takes off the whole turns, so what is left is the short
    // way round, from -pi to pi.
    const float turn =
        std::remainder(std::atan2(aim.y, aim.x) - facing, 2.0F * std::numbers::pi_v<float>);
    return std::abs(turn) <= kFireFacingSlack;
}

// The test scene's boxes as a CollisionMap, so checkGun() can ask both scenes
// the same question.
CollisionMap testSceneSolids(std::span<const Building> buildings) {
    CollisionMap solids({-kTestAreaHalfSize, -kTestAreaHalfSize},
                        {kTestAreaHalfSize, kTestAreaHalfSize});
    for (const Building& b : buildings) {
        solids.addPolygon(boxCorners(TurnedBox{
            .center = b.center, .halfSize = {b.size.x / 2.0F, b.size.y / 2.0F}, .heading = 0.0F}));
    }
    return solids;
}

} // namespace

void World::turnAndFire(const InputState& input) {
    for (Shot& shot : shots_) {
        ++shot.age;
    }
    std::erase_if(shots_, [](const Shot& shot) { return shot.age >= kShotShownSteps; });

    const bool inControl = !playerCar_ && playerHasControl(); // on foot, and the keys work
    if (!inControl || !weapon_.hasGun) {
        aimHoldLeft_ = 0;
    }
    if (!inControl || !weapon_.hasGun || weapon_.ammo <= 0) {
        clickLeft_ = 0; // forget it now, or it would fire after the next ammo pack
    } else if (input.fire && !pressFired_) {
        clickPoint_ = input.aimPoint;
        clickLeft_ = kClickMemorySteps;
    }
    if (!input.fire) {
        pressFired_ = false; // the button is up, so the next press is a new one
    }
    // The button is up, but its click still waits for its one shot.
    const bool clickWaits = !input.fire && clickLeft_ > 0;
    const bool wantsToFire = inControl && weapon_.hasGun && (input.fire || clickWaits);

    // Where to look: at the aim point, or for a while at the last one, or
    // else the way the player walks.
    std::optional<Vec2> aim;
    if (wantsToFire) {
        // A click keeps its point, not its direction, because the player may
        // walk on while they turn.
        aim = aimFrom(playerPosition_, clickWaits ? clickPoint_ : input.aimPoint);
        if (clickWaits && !aim) {
            aim = lastAim_; // the player walked onto the point: keep the last way to it
        }
        lastAim_ = aim;
    } else if (aimHoldLeft_ > 0) {
        aim = lastAim_;
    }
    if (clickWaits) {
        --clickLeft_;
    }
    if (aimHoldLeft_ > 0) {
        --aimHoldLeft_;
    }
    if (inControl) {
        playerFacing_ = turnToward(playerFacing_, aim.value_or(input.move), kStep);
    }

    // With no aim point, the shot goes the way the player faces.
    const Vec2 fireWay = aim.value_or(Vec2{std::cos(playerFacing_), std::sin(playerFacing_)});
    const bool trigger = wantsToFire && facesAim(playerFacing_, fireWay);
    // The gun counts down the time to its next shot, so it needs every step,
    // also in a car.
    if (const std::optional<Vec2> direction =
            stepWeapon(weapon_, trigger, fireWay, weaponRandom_)) {
        fireShot(*direction);
        aimHoldLeft_ = kAimHoldSteps;
        clickLeft_ = 0; // one click, one shot
        pressFired_ = input.fire;
    }
}

void World::fireShot(Vec2 direction) {
    // The ray starts at the player's center, not at the end of the gun. The
    // gun can stick through a thin garden wall, and then the shot would start
    // on the far side. The ray never hits the player (see castRay()).
    const Vec2 from = playerPosition_;
    Shot shot{.from = from,
              .to = {from.x + (direction.x * kSmgRange), from.y + (direction.y * kSmgRange)}};
    // Set if it hit someone who had full health.
    std::optional<CrimeKind> firstBullet;
    if (const std::optional<RayHit> hit = physics_.castRay(shot.from, shot.to)) {
        shot.to = hit->point;
        // Hurts whoever of `pool` was hit: the pedestrians, or the officers.
        // Returns true if it was one of them.
        const auto hitsOneOf = [&](auto& pool, CrimeKind crime) {
            const std::optional<std::size_t> person =
                pool ? pool->indexOf(hit->body) : std::nullopt;
            if (!person) {
                return false;
            }
            if (pool->health(*person).points >= kMaxHealth) {
                firstBullet = crime;
            }
            pool->harm(*person, kBulletDamage, HarmedBy::Player);
            return true;
        };
        if (hitsOneOf(pedestrians_, CrimeKind::HurtPerson) ||
            hitsOneOf(officers_, CrimeKind::HurtOfficer)) {
            shot.target = ShotTarget::Person;
            ++peopleHit_;
        } else if (cars_.indexOf(hit->body)) {
            shot.target = ShotTarget::Car;
        } else {
            shot.target = ShotTarget::Solid;
        }
    }
    shots_.push_back(shot);
    if (pedestrians_) {
        // The person who was hit is right at the hit, so they hear it too.
        const bool hitSomething = shot.target != ShotTarget::Nothing;
        pedestrians_->hearShot(shot.from,
                               hitSomething ? std::optional<Vec2>(shot.to) : std::nullopt);
    }

    if (shotsFired_ > 0) {
        lastShotGap_ = tick_ - lastShotTick_;
    }
    lastShotTick_ = tick_;
    ++shotsFired_;
    noteCrime(CrimeKind::Shooting);
    // The next bullets in the same person are part of the same crime.
    if (firstBullet) {
        noteCrime(*firstBullet);
    }
}

void World::harmPlayer(float damage) {
    if (playerOut_) {
        return;
    }
    harmThroughArmor(armor_, playerHealth_, damage);
    if (isOut(playerHealth_)) {
        playerOut_ = PlayerOut{.goesTo = WakeKind::Clinic};
    }
}

void World::arrestPlayer() {
    if (playerOut_) {
        return; // a player who lies down goes to the clinic
    }
    playerOut_ = PlayerOut{.goesTo = WakeKind::Station};
    orders_ = {}; // the chase is over at once, not only after the next step
}

void World::hurtPlayer(std::span<const CarView> cars, Vec2 velocityBefore) {
    if (playerHitCooldown_ > 0) {
        --playerHitCooldown_;
    }
    if (playerOut_) {
        ++playerOut_->steps; // update() ends it: see wakeUp()
        return;              // nothing hurts the player now, and nothing heals them
    }
    // Heal first, so harm in this very step starts the wait at 0.
    heal(playerHealth_);
    float damage = 0.0F;
    if (playerCar_) {
        const Vec2 after = cars_.velocity(physics_, *playerCar_);
        damage = crashDamage(std::hypot(after.x - velocityBefore.x, after.y - velocityBefore.y));
    } else if (playerHitCooldown_ == 0) {
        if (const std::optional<CarHit> hit =
                hardestHit(cars, playerPosition_, velocityBefore, kPlayerRadius)) {
            damage = carHitDamage(hit->speed);
            playerHitCooldown_ = kPlayerHitCooldownSteps;
        }
    }
    harmPlayer(damage); // also with no damage: it notices when no health is left
}

Vec2 World::findWakeSpot(WakeKind kind) const {
    const Vec2 place =
        closestWakeSpot(kind == WakeKind::Clinic ? clinicSpots_ : stationSpots_, playerPosition_);
    // Something may stand on the spot, such as a car the player left there.
    // Look on this side of every wall first. A closed yard may lie behind a
    // wall, and the player could not get out of it.
    const auto takenOrBehindWall = [this, place](Vec2 p) {
        return (solids_ && solids_->lengthInside(place, p) > 0.0F) || spotTaken(p);
    };
    if (const std::optional<Vec2> spot = findFreeSpot(place, takenOrBehindWall)) {
        return *spot;
    }
    return findFreeSpot(place, [this](Vec2 p) { return spotTaken(p); }).value_or(place);
}

void World::wakeUp(WakeKind kind) {
    const bool atClinic = kind == WakeKind::Clinic;
    placePlayer(findWakeSpot(kind));
    lastWakeVisit_ =
        WakeVisit{.kind = kind,
                  .at = playerPosition_,
                  // The fine needs the wanted level, so this comes before clearWanted().
                  .fee = atClinic ? payClinic(wallet_) : payFine(wallet_, wanted_.level()),
                  .tick = tick_,
                  // Ask again, for the place where the player really is now. The player's
                  // own radius is enough here, without the extra room.
                  .clear = !touchesSolid(playerPosition_, kPlayerRadius) &&
                           !touchesCar(playerPosition_, kPlayerRadius) &&
                           !touchesPerson(playerPosition_, kPlayerRadius)};
    if (atClinic) {
        ++clinicVisits_;
        playerHealth_ = Health{};
    } else {
        ++arrests_; // no healing: else an arrest would be a cheap way to get it
    }
    takeWeapon(weapon_);
    armor_ = Armor{};
    playerOut_.reset();
    clearWanted();
    // Before refill(), so the new AI cars find the whole street free. The view is
    // dark in this step (see below), so nobody sees the police go.
    if (police_) {
        PoliceCars::removeAll(physics_, cars_);
    }
    if (freeCamera_) {
        return; // the camera stays where it is, and so do the people around it
    }
    // placePlayer() moved the camera along. This also ends any zoom from the
    // speed of the player's car.
    placeCamera(playerPosition_, cameraBaseDistance_);
    // The people and the AI cars live around the camera, so the streets here
    // are empty. Fill them at once. At a clinic, the view is dark in this step
    // (see clinicDarkness()), so nobody sees the people appear. #432 does the
    // same for a station.
    if (pedestrians_) {
        pedestrians_->refill();
    }
    if (traffic_) {
        traffic_->refill();
    }
}

// These four look into an optional pool that the test scene leaves empty. They
// are not in the header, because there MSVC put officersKilled() right into a
// test and read the count first, and only then asked if there is a pool. That
// is harmless, because it threw the number away. But AddressSanitizer stops
// at any read inside an empty optional.
std::uint64_t World::officersKilled() const {
    return officers_ ? officers_->kills() : 0;
}

std::uint64_t World::knockdowns() const {
    return (pedestrians_ ? pedestrians_->knockdowns() : 0) +
           (officers_ ? officers_->knockdowns() : 0);
}

std::uint64_t World::kills() const {
    return (pedestrians_ ? pedestrians_->kills() : 0) + officersKilled();
}

std::uint64_t World::killsBy(HarmedBy cause) const {
    return (pedestrians_ ? pedestrians_->killsBy(cause) : 0) +
           (officers_ ? officers_->killsBy(cause) : 0);
}

void World::removeDead() {
    // First the ones who lay there before, and the cash from before. So the
    // new ones do not lose the first step of their time.
    fallen_.step(cameraFocus_, viewRadius(cameraDistance_) + kFallenViewMargin);
    cashDrops_.step();
    if (!pedestrians_ || !solids_) {
        return; // the test scene has no pedestrians, and no CollisionMap
    }
    std::vector<CrimeKind> crimes;
    const auto underCar = [this](Vec2 spot) { return touchesCar(spot, kPlayerRadius); };
    const auto layDown = [this, &underCar](const FallenPerson& person) {
        fallen_.add(person);
        cashDrops_.add(cashSpot(person, *solids_, underCar), dropAmount(cashRandom_));
    };
    for (std::size_t i = 0; i < pedestrians_->count(); ++i) {
        if (!pedestrians_->active(i) || !isOut(pedestrians_->health(i))) {
            continue;
        }
        layDown({.position = pedestrians_->position(i),
                 .facing = pedestrians_->facing(i),
                 .look = pedestrians_->look(i),
                 .age = stepsFallen(pedestrians_->down(i))});
        // Ask before kill(), which forgets the cause.
        if (pedestrians_->killedBy(i) == HarmedBy::Player) {
            crimes.push_back(CrimeKind::KillPerson);
        }
        // Also before kill(): a free slot has no id. The dead call nobody.
        for (const Crime& lost : calls_.personDied(pedestrians_->id(i))) {
            repeats_.forget(lost);
        }
        pedestrians_->kill(physics_, i);
    }
    // The officers come second. So a dead pedestrian's cash does not depend on
    // an officer who dies in the same step.
    for (std::size_t i = 0; officers_ && i < officers_->count(); ++i) {
        if (!officers_->active(i) || !isOut(officers_->health(i))) {
            continue;
        }
        layDown({.position = officers_->position(i),
                 .facing = officers_->facing(i),
                 .look = officerLook(i),
                 .age = stepsFallen(officers_->down(i)),
                 .outfit = Outfit::Police});
        if (officers_->killedBy(i) == HarmedBy::Player) {
            crimes.push_back(CrimeKind::KillOfficer);
        }
        officers_->kill(physics_, i);
    }
    for (const CrimeKind crime : crimes) {
        noteCrime(crime);
    }
}

void World::pickUpCash() {
    // A player who is out takes nothing. So the clinic's fee, or the fine, is a
    // part of the cash they had when they fell or were arrested.
    // The free camera does not matter here. The player stands still then, but
    // cash can still land at their feet, and picking it up needs no key.
    if (!playerCar_ && !playerOut_) {
        pickUp(wallet_, cashDrops_.takeNear(playerPosition_, kCashReach));
    }
}

bool World::atWeaponSpot() const {
    return !playerCar_ && std::ranges::any_of(weaponSpots_, [this](Vec2 spot) {
        return std::hypot(spot.x - playerPosition_.x, spot.y - playerPosition_.y) <= kBuyReach;
    });
}

void World::buyAtSpot() {
    if (atWeaponSpot()) {
        lastBuy_ = BuyReport{.answer = buyGunOrAmmo(wallet_, weapon_), .tick = tick_};
    }
}

void World::buyArmorAtSpot() {
    if (atWeaponSpot()) {
        // Nothing needs the answer yet. buyArmor() is [[nodiscard]], so (void)
        // tells the compiler that we drop the answer on purpose.
        (void)buyArmor(wallet_, armor_);
    }
}

bool World::lineIsFree(Vec2 from, Vec2 to) const {
    if (!isFinite(from) || !isFinite(to)) {
        return false;
    }
    const std::optional<RayHit> hit = physics_.castRay(from, to);
    if (!hit) {
        return true;
    }
    // The ray stops at the edge of the first thing. That is fine only if it
    // is the person who stands at `to`, a pedestrian or an officer.
    const auto standsAtEnd = [to, body = hit->body](const auto& pool) {
        const std::optional<std::size_t> person = pool ? pool->indexOf(body) : std::nullopt;
        if (!person) {
            return false;
        }
        const Vec2 at = pool->position(*person);
        return std::hypot(to.x - at.x, to.y - at.y) <= kPedestrianRadius;
    };
    return standsAtEnd(pedestrians_) || standsAtEnd(officers_);
}

void World::checkGun(std::vector<std::string>& broken) const {
    const bool ammoOk = weapon_.ammo >= 0 && weapon_.ammo <= kMaxAmmo;
    if (!ammoOk || (!weapon_.hasGun && weapon_.ammo != 0)) {
        broken.emplace_back("ammo is out of range");
    }
    if (lastShotGap_ && *lastShotGap_ < static_cast<std::uint64_t>(kShotSteps)) {
        broken.emplace_back("the gun fires too fast");
    }
    if (shots_.empty()) {
        return;
    }
    // Box2D said where each shot stopped. Ask the CollisionMap if that can be
    // right: the two know the same solids, but they do not share any code.
    // Written as "not within" on purpose: a NaN length is reported.
    const auto throughSolid = [](const CollisionMap& solids, const Shot& shot) {
        return !(solids.lengthInside(shot.from, shot.to) <= kShotSolidTolerance);
    };
    const bool anyThrough = std::ranges::any_of(shots_, [&](const Shot& shot) {
        return solids_ ? throughSolid(*solids_, shot)
                       : throughSolid(testSceneSolids(buildings_), shot);
    });
    if (anyThrough) {
        broken.emplace_back("a shot goes through a solid");
    }
}

void World::checkPlayerHealth(std::vector<std::string>& broken) const {
    // NaN fails both compares, so broken health is reported too.
    const bool inRange = playerHealth_.points >= 0.0F && playerHealth_.points <= kMaxHealth;
    if (!inRange) {
        broken.emplace_back("player health is out of range");
    }
    const bool armorOk = armor_.points >= 0.0F && armor_.points <= kMaxArmor;
    if (!armorOk) {
        broken.emplace_back("armor is out of range");
    }
    if (playerOut_ && playerOut_->steps > maxStepsOut(playerOut_->goesTo)) {
        broken.emplace_back(playerDown() ? "the player lies down too long"
                                         : "under arrest too long");
    }
    // Only the step of the move counts. Later the player may walk anywhere.
    // The rule covers a car or a person on the spot too.
    if (lastWakeVisit_ && lastWakeVisit_->tick + 1 == tick_ && !lastWakeVisit_->clear) {
        broken.emplace_back("player woke up in a solid");
    }
}

void World::checkCash(std::vector<std::string>& broken) const {
    if (!addsUp(wallet_)) {
        broken.emplace_back("the cash does not add up");
    }
    // cashSpot() picks a free spot next to the feet, or else the feet. People
    // stand clear of walls, so both are free, and the player gets within
    // reach. The radius 0 asks only about the center.
    // Everything outside the area counts as solid, and so does a NaN point.
    const bool anyInSolid = std::ranges::any_of(
        cashDrops(), [this](const CashDrop& drop) { return touchesSolid(drop.position, 0.0F); });
    if (anyInSolid || cashDrops().size() > kMaxCashDrops) {
        broken.emplace_back("dropped cash is out of reach");
    }
}

} // namespace haganav::core
