#pragma once

// The police cars in the streets (#423). For now they are all patrols: normal
// AI cars that the traffic drives (see Traffic::addPatrol()). They follow every
// traffic rule, and they do not react to a crime yet. But they see it.
//
// Cars owns the cars, and Traffic owns the AI drivers. This class only decides
// when a new patrol comes, and answers what the police see. So it gets the
// others as parameters.
//
// This is pure logic with no raylib.

#include "core/art/mulberry32.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/traffic.hpp"

#include <cstddef>
#include <cstdint>

namespace haganav::core {

// Seeds the random numbers that pick where patrols appear, and their agents'
// seeds. The traffic has its own, so a patrol takes no number from it.
inline constexpr std::uint32_t kPoliceCarSeed = 8;

// How many patrols drive near the player while nobody looks for them.
inline constexpr std::size_t kPolicePatrols = 2;

// The crew of a police car sees this far, in meters. It is farther than an
// officer on foot sees (kOfficerSight).
inline constexpr float kPoliceCarSight = 60.0F;

// Police this close to the last seen place have arrived there, in meters (see
// WantedInput::policeAtScene).
inline constexpr float kSceneReach = 40.0F;

class PoliceCars {
public:
    // Call it in each step in which nobody looks for the player, just before
    // Traffic::beforeStep(). A patrol leaves as AI cars do, and the traffic sees
    // to that. So this only looks how many are left. If one is missing, it tries
    // once to put a new one on a free lane, out of view.
    // It comes before the traffic's step, so the cars behind a new patrol see
    // it, and brake for it, in the same step.
    void keepPatrols(PhysicsWorld& physics, Cars& cars, Traffic& traffic, SpawnView view,
                     const TrafficSurroundings& around, const Traffic::SolidTest& touchesSolid);

    // Takes every police car out of the world, wherever it is. Call it only
    // while the player cannot see the streets.
    static void removeAll(PhysicsWorld& physics, Cars& cars);

    // True if the crew of some police car sees `point`: from at most
    // kPoliceCarSight meters and at most `cap` meters away, and with no solid in
    // between (see canSee()). Every police car has a living crew for now.
    [[nodiscard]] static bool see(const Cars& cars, const CollisionMap& solids, Vec2 point,
                                  float cap);

    // True if some police car is at most kSceneReach from `place`. A wall in
    // between does not matter.
    [[nodiscard]] static bool atScene(const Cars& cars, Vec2 place);

private:
    Mulberry32 random_{kPoliceCarSeed};
};

} // namespace haganav::core
