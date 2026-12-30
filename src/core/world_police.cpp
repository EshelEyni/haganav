// The part of World that writes down the player's crimes (#410). Later issues
// of milestone 7 add here what the police do about them. World's functions
// already fill world.cpp and world_combat.cpp, so these got a file of their own.

#include "core/people/car_awareness.hpp"
#include "core/police/crime.hpp"
#include "core/police/crime_log.hpp"
#include "core/world.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace haganav::core {

void World::noteCrime(CrimeKind kind) {
    if (playerDown()) {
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
    if (!pedestrians_) {
        return; // the test scene has no pedestrians
    }
    for (std::size_t n = pedestrians_->knockedByPlayer().size(); n > 0; --n) {
        noteCrime(CrimeKind::HurtPerson);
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
    const bool hitCar = std::ranges::any_of(cars_.awakeCars(), [this, own](std::size_t i) {
        return physics_.pushedInLastStep(own, cars_.body(i));
    });
    if (hitCar) {
        noteCrime(CrimeKind::HitCar);
    }
}

void World::checkCrimes(std::vector<std::string>& broken) const {
    // Pedestrians counts the deaths and turnAndFire() counts the shots. The
    // log can be lower: nothing is noted while the player lies down.
    if (crimeLog_.count(CrimeKind::KillPerson) > killsByPlayer()) {
        broken.emplace_back("the player is blamed for a death they did not cause");
    }
    if (crimeLog_.count(CrimeKind::Shooting) > shotsFired_) {
        broken.emplace_back("more shootings than shots");
    }
}

} // namespace haganav::core
