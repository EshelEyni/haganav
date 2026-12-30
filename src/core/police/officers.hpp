#pragma once

// The police officers on foot (#419): a fixed pool of kMaxOfficers people. Each
// one is a Box2D circle with a brain (officer.hpp).
//
// An officer belongs to one seat of one police car. Their slot is
// kOfficersPerCar * (the car's place in the police pool) + (the seat). So a car
// and its crew always find each other, and nobody has to remember who belongs
// to whom. Most officers sit in their car. Then they have no body on the street.
//
// The body is the same as a pedestrian's. So officers bump into walls, cars,
// the player and everyone else, and they cannot push a car. Bullets and cars
// hurt them as they hurt a pedestrian (#425).
//
// The PhysicsWorld owns the bodies. Like Pedestrians, this class keeps only
// their ids, so it gets the PhysicsWorld as a parameter whenever it needs one.
//
// This is pure logic with no raylib.

#include "core/cars.hpp" // kMaxPoliceCars
#include "core/collision_map.hpp"
#include "core/combat/health.hpp"
#include "core/math.hpp"
#include "core/people/car_awareness.hpp"
#include "core/people/pedestrians.hpp" // PlayerCar
#include "core/physics_world.hpp"
#include "core/player.hpp" // MovingBody
#include "core/police/officer.hpp"
#include "core/police/orders.hpp"
#include "core/police/trail.hpp"
#include "core/walk_cycle.hpp"

#include <box2d/box2d.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

inline constexpr std::size_t kOfficersPerCar = 2;
inline constexpr std::size_t kMaxOfficers = kOfficersPerCar * kMaxPoliceCars;

// The look number of the officer in slot `slot`, for officerColors(). It is not
// random: the same slot always gets the same one. So an officer keeps the same
// skin from the car to the ground. Only the drawing uses it.
[[nodiscard]] constexpr std::uint32_t officerLook(std::size_t slot) {
    return static_cast<std::uint32_t>(slot);
}

// An officer on foot sees the player from this far away, with a free line.
inline constexpr float kOfficerSight = 40.0F; // meters

class Officers {
public:
    // The boxes of the cars that stand still near a place (see stepOfficer()).
    using StandingCars = std::function<std::vector<TurnedBox>(Vec2 near)>;

    // Adds one body for each slot to `physics`. Everyone starts in their car:
    // the body is turned off, and waits at `restSpot`. World makes this pool
    // after every other body. So the older bodies keep their numbers, and old
    // runs stay the same.
    Officers(PhysicsWorld& physics, Vec2 restSpot);

    // The size of the pool, on the street or not.
    [[nodiscard]] std::size_t count() const { return slots_.size(); }
    // How many officers are on the street now.
    [[nodiscard]] std::size_t activeCount() const;

    // Officer `i`, now and one step ago, so the renderer can interpolate. `i`
    // must be below count(). A bigger index throws std::out_of_range. A slot
    // whose officer sits in the car keeps the values of its last step.
    // An officer is active while they are on the street.
    [[nodiscard]] bool active(std::size_t i) const { return isOut(slots_.at(i)); }
    [[nodiscard]] Vec2 position(std::size_t i) const { return slots_.at(i).position; }
    [[nodiscard]] Vec2 previousPosition(std::size_t i) const {
        return slots_.at(i).previousPosition;
    }
    // Radians: 0 points east, pi/2 points north.
    [[nodiscard]] float facing(std::size_t i) const { return slots_.at(i).officer.facing; }
    [[nodiscard]] float previousFacing(std::size_t i) const { return slots_.at(i).previousFacing; }
    [[nodiscard]] WalkState walk(std::size_t i) const { return slots_.at(i).walk; }
    [[nodiscard]] WalkState previousWalk(std::size_t i) const { return slots_.at(i).previousWalk; }
    // How far the officer has fallen: 0 standing, 1 lying.
    [[nodiscard]] float down(std::size_t i) const { return downAmount(slots_.at(i).officer); }
    // What the brain is doing.
    [[nodiscard]] OfficerState state(std::size_t i) const { return slots_.at(i).officer.state; }
    // Full when they get out of the car. A wounded officer does not heal. A dead
    // one keeps 0, until place() puts a new officer into the slot.
    [[nodiscard]] const Health& health(std::size_t i) const { return slots_.at(i).health; }
    // The id of officer `i`'s body. Tests use it to check that these are the
    // last bodies.
    [[nodiscard]] b2BodyId body(std::size_t i) const { return slots_.at(i).body; }
    // The other way round: the officer with this body, on the street or not.
    // std::nullopt for any other body.
    [[nodiscard]] std::optional<std::size_t> indexOf(b2BodyId body) const;

    // Puts officer `i` on the street at `at`, standing still, as if they just
    // got out of the car there. One who is out already moves there. It does not
    // check for solids.
    void place(PhysicsWorld& physics, std::size_t i, Vec2 at);
    // Takes officer `i` off the street. It does nothing if they are not on it.
    void remove(PhysicsWorld& physics, std::size_t i);
    void removeAll(PhysicsWorld& physics);

    // Call it just before the physics step. Each officer on the street thinks
    // (see stepOfficer()), and their body gets the velocity they want.
    // They know only `orders` and `trail`, and never the player's real place.
    // Nobody has a car to go back to yet (#429). So once the chase is over,
    // they stand still.
    void beforeStep(PhysicsWorld& physics, const PoliceOrders& orders, const Trail& trail,
                    const CollisionMap& solids, const StandingCars& standingCars);
    // The velocity that the controls ask for in this step. The world slows it
    // where a car is in the way (see World::limitPeople()).
    [[nodiscard]] Vec2 control(std::size_t i) const { return slots_.at(i).control; }
    void setControl(PhysicsWorld& physics, std::size_t i, Vec2 velocity);

    // Call it just after the physics step. It reads where each body went, and
    // checks who was hit by one of `cars`. The rules are the ones for a
    // pedestrian (see Pedestrians::afterStep()): a hit faster than kKnockSpeed
    // knocks an officer down, and one faster than kCarKillSpeed takes all their
    // health. They stay on the street until kill().
    void afterStep(const PhysicsWorld& physics, std::span<const CarView> cars, float dt);

    // How many officers the player's car knocked down in the last afterStep().
    [[nodiscard]] std::size_t knockedByPlayer() const { return knockedByPlayer_; }
    // How many knockdowns there have been since the pool was made.
    [[nodiscard]] std::uint64_t knockdowns() const { return knockdowns_; }

    // Harm and death work as they do for a pedestrian (see Pedestrians::harm(),
    // killedBy() and kill()). A dead officer's body is off.
    void harm(std::size_t i, float damage, HarmedBy by);
    [[nodiscard]] HarmedBy killedBy(std::size_t i) const { return slots_.at(i).killedBy; }
    void kill(PhysicsWorld& physics, std::size_t i);
    [[nodiscard]] std::uint64_t kills() const { return kills_; }
    [[nodiscard]] std::uint64_t killsBy(HarmedBy cause) const {
        return killsBy_.at(static_cast<std::size_t>(cause));
    }
    // Replaces the health of officer `i`. The game never does this. Tests use it.
    void setHealth(std::size_t i, const Health& health) { slots_.at(i).health = health; }

    // The same excuse as for a pedestrian (see Pedestrians::notePlayerCar()):
    // the player's car may throw an officer into another car.
    void notePlayerCar(const PhysicsWorld& physics,
                       const std::optional<Pedestrians::PlayerCar>& playerCar);
    [[nodiscard]] bool hitByPlayer(std::size_t i) const {
        return active(i) && slots_.at(i).playerHitStepsLeft > 0;
    }

    // Where the body of every officer on the street is now. The world asks
    // right after the physics step, before afterStep().
    [[nodiscard]] std::vector<Vec2> bodyPlaces(const PhysicsWorld& physics) const;
    // Adds every officer on the street, as a body that can push the player.
    void addPushers(const PhysicsWorld& physics, std::vector<MovingBody>& bodies) const;
    // True if a circle touches an officer on the street. Just touching counts.
    [[nodiscard]] bool touches(Vec2 center, float radius) const;

    // An officer has a body on the street, or sits in the car. Never both, and
    // never neither. Returns the broken rule for officer `i`, or std::nullopt.
    [[nodiscard]] std::optional<std::string_view> bodyProblem(const PhysicsWorld& physics,
                                                              std::size_t i) const;
    // Turns the body on or off, and leaves the officer's state as it is. The
    // game never does this. Tests use it to break the rule above.
    void setBodyOn(PhysicsWorld& physics, std::size_t i, bool on);

private:
    struct Slot {
        // The PhysicsWorld owns the body. This is only its id.
        b2BodyId body{};
        Officer officer;
        Vec2 position;
        Vec2 previousPosition;
        float previousFacing = 0.0F;
        WalkState walk;
        WalkState previousWalk;
        Vec2 control;
        // How fast the body really moved in the step before the last one. The
        // knock check uses it (see Pedestrians::afterStep()).
        Vec2 motion;
        int playerHitStepsLeft = 0; // see kPlayerHitExcuseSteps
        Health health;
        HarmedBy killedBy = HarmedBy::Nobody;
        // A car knocked them down in the last step. The brain hears of it in
        // the next one.
        bool knocked = false;
    };

    // The brain's state says it all. A second flag could disagree with it.
    [[nodiscard]] static bool isOut(const Slot& slot) {
        return slot.officer.state != OfficerState::InCar;
    }

    // Takes health from the officer in `slot`.
    static void harmOfficer(Slot& slot, float damage, HarmedBy by);

    std::vector<Slot> slots_;
    std::size_t knockedByPlayer_ = 0;
    std::uint64_t knockdowns_ = 0;
    std::uint64_t kills_ = 0;
    // The deaths of each cause. The index is the HarmedBy value.
    std::array<std::uint64_t, kHarmedByCount> killsBy_{};
};

} // namespace haganav::core
