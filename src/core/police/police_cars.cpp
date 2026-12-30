#include "core/police/police_cars.hpp"

#include "core/police/sight.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace haganav::core {

void PoliceCars::keepPatrols(PhysicsWorld& physics, Cars& cars, Traffic& traffic, SpawnView view,
                             const TrafficSurroundings& around,
                             const Traffic::SolidTest& touchesSolid) {
    const auto patrols = std::ranges::count_if(cars.policeCars(), [&](std::size_t car) {
        return cars.active(car) && traffic.drives(car);
    });
    // count_if() gives a signed number. This compares it safely with the other kind.
    if (std::cmp_greater_equal(patrols, kPolicePatrols)) {
        return;
    }
    const auto free = std::ranges::find_if(cars.policeCars(),
                                           [&cars](std::size_t car) { return !cars.active(car); });
    if (free != cars.policeCars().end()) {
        // It may find no good place. Then the next step tries again.
        traffic.addPatrol(physics, cars, *free, view, around, touchesSolid, random_);
    }
}

void PoliceCars::removeAll(PhysicsWorld& physics, Cars& cars) {
    // The traffic drops the agents of these cars in its next step.
    for (const std::size_t car : cars.policeCars()) {
        cars.deactivate(physics, car);
    }
}

bool PoliceCars::see(const Cars& cars, const CollisionMap& solids, Vec2 point, float cap) {
    const float range = std::min(kPoliceCarSight, cap);
    return std::ranges::any_of(cars.policeCars(), [&](std::size_t car) {
        return cars.active(car) && canSee(solids, cars.position(car), point, range);
    });
}

bool PoliceCars::atScene(const Cars& cars, Vec2 place) {
    return std::ranges::any_of(cars.policeCars(), [&](std::size_t car) {
        const Vec2 at = cars.position(car);
        return cars.active(car) && std::hypot(at.x - place.x, at.y - place.y) <= kSceneReach;
    });
}

} // namespace haganav::core
