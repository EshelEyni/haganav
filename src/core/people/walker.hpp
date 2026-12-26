#pragma once

// The brain of one pedestrian. They walk the sidewalks, wait and cross at
// crossings, and step out of the way of a car or the player. When a car
// knocks them down, they lie still for a moment, get up unhurt and walk on.
// When they hear a shot, they run away from it for a while.
//
// The caller passes in the surroundings, and stepWalker() returns a
// velocity. The world (#194) turns that velocity into a Box2D body. So this
// is pure logic, with no raylib and no Box2D.

#include "core/art/mulberry32.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp" // the step lengths of kPedestrianGait
#include "core/people/walk_network.hpp"
#include "core/walk_cycle.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace haganav::core {

// --- Speeds -------------------------------------------------------------------

// Each person walks at kPedestrianMinWalkSpeed plus up to
// kPedestrianWalkSpeedRange more, picked from their seed: 1.3 to 1.9 m/s.
// The player walks at 7 m/s. People are slower on purpose, so they look
// calm next to the player.
inline constexpr float kPedestrianMinWalkSpeed = 1.3F;   // meters per second
inline constexpr float kPedestrianWalkSpeedRange = 0.6F; // meters per second

// How fast a person steps out of the way of a car. No velocity from
// stepWalker() is ever faster than this.
inline constexpr float kPedestrianRunSpeed = 4.5F; // meters per second

// A person crosses a road this many times faster than they walk.
inline constexpr float kCrossSpeedFactor = 1.2F;

// A pedestrian's legs. The stride is 1 at 1.6 m/s, the middle of the walk
// speeds, and kRunStride at kPedestrianRunSpeed. The cycle lengths match
// the drawn figure, so the feet do not slide (see pedestrian_size.hpp).
inline constexpr float kPedestrianGaitWalkSpeed = 1.6F; // meters per second
inline constexpr Gait kPedestrianGait{kPedestrianWalkCycleMeters, kPedestrianRunCycleMeters,
                                      kPedestrianGaitWalkSpeed, kPedestrianRunSpeed};

// --- Walking ------------------------------------------------------------------

// A person walks this far to the right of the network line. Two people who
// meet then pass on the right, and both stay on the paving.
inline constexpr float kKeepRight = 0.4F; // meters

// Where a line bends, the side step turns with it at this many radians per
// meter walked. So a person rounds a corner instead of jumping across it.
// A full turn back (pi radians) takes about 1.6 m.
inline constexpr float kSideTurnPerMeter = 2.0F;

// A person stands at least this long before a crossing, even if it is
// clear.
inline constexpr float kMinWaitSeconds = 0.5F;

// A person who is farther than this from their place on the line was pushed
// (by the player, say). They walk back to the network (Return).
inline constexpr float kOffPlaceDistance = 0.6F; // meters

// A smaller push leaves a gap to the place. The person makes it up while
// they walk on, at no more than this speed. The cap keeps a person soft, so
// a running player can push them aside. A person who asked for a run back in
// every step would stand like a post.
inline constexpr float kCatchUpSpeed = 1.5F; // meters per second

// Return only looks this far for a network point. With none in reach, the
// person stands still. The world removes them once they are out of view.
inline constexpr float kReturnReach = 30.0F; // meters

// --- Dodging ------------------------------------------------------------------

// A person looks this far ahead in time for a threat's closest approach.
inline constexpr float kDodgeLookAhead = 1.5F; // seconds

// A threat is close when it comes within its radius, plus kPedestrianRadius,
// plus this margin.
inline constexpr float kDodgeMargin = 0.8F; // meters

// A dodge lasts at least this long.
inline constexpr float kMinDodgeSeconds = 0.4F;

// A threat slower than this has no path to step out of. A parked car or a
// player who stands still is not a threat.
inline constexpr float kMinThreatSpeed = 0.5F; // meters per second

// --- Running away ---------------------------------------------------------------

// A person who hears a shot runs away from it for this long. Each new shot
// starts the time again.
inline constexpr float kFleeSeconds = 8.0F;

// How fast they run, on sidewalks and on crossings. It is well below
// kPedestrianRunSpeed, so they can still catch up with their place while
// they round a corner.
inline constexpr float kFleeSpeed = 3.6F; // meters per second

// To see where a way leads, a person looks this far along it, past the next
// nodes too. They do not look at the far end of a link: a long street can lead
// right past the danger and still end far behind it.
inline constexpr float kFleeLookAhead = 10.0F; // meters

// Shots this close to each other count as one danger. So a gun that fires
// from one spot makes a person turn round once at most, not at every shot.
inline constexpr float kSameDangerDistance = 3.0F; // meters

// --- Stuck --------------------------------------------------------------------

// A person who wants to walk on, but stays within kStuckDistance of one spot
// for kStuckSeconds, is stuck. Something they cannot pass stands on their
// line. Most often it is a car that stands across the sidewalk. The car
// may wait for them in turn: a person at its front is in its way (#227).
// Then neither would ever move. So a stuck person turns back.
// A person who walks covers kStuckDistance in under a second, so a slow
// walk or a short push never counts as stuck.
inline constexpr float kStuckSeconds = 3.0F;
inline constexpr float kStuckDistance = 1.0F; // meters

// --- Down and up --------------------------------------------------------------

// A knocked person lies still this long after the knock. Then they get up.
inline constexpr float kDownSeconds = 3.0F;
// The fall to the ground takes this long, at the start of kDownSeconds.
inline constexpr float kFallSeconds = 0.25F;
// Getting up takes this long.
inline constexpr float kGetUpSeconds = 0.6F;

// --- The walker ---------------------------------------------------------------

enum class WalkerState : std::uint8_t {
    Walk,        // along a sidewalk or corner link
    WaitToCross, // at the start of a crossing, until it is clear
    Cross,       // across the road. Never stops on the way.
    Dodge,       // a quick step sideways, out of a threat's path
    Down,        // knocked down: lying still
    GetUp,       // standing up again
    Return,      // walking straight back to the network
};

// One pedestrian's state. The position is not here: the world owns it and
// passes it to stepWalker() each step.
struct Walker {
    WalkerState state = WalkerState::Return;
    std::size_t link = 0; // the link the person walks on (or walks back to)
    float station = 0.0F; // meters along the link, from its first point
    bool forward = true;  // true: toward the link's last point. False: back.
    // This person's walk speed, meters per second. makeWalker() picks it
    // from the seed. The default keeps a plain Walker{} able to move.
    float speed = kPedestrianMinWalkSpeed;
    float facing = 0.0F; // radians: 0 points east, pi/2 points north
    WalkState walk;      // the legs and arms, for the figure
    float timer = 0.0F;  // seconds in the current state
    float side = 0.0F;   // radians: the way from the line to the person's place
    Vec2 dodge;          // the way the person steps while dodging (unit)
    // The spot where the person last made headway, and how long they have
    // stayed near it since (see kStuckSeconds).
    Vec2 stuckAt;
    float stuckTimer = 0.0F; // seconds
    // The danger the person runs from, and how many seconds they still run.
    // 0 means nothing scares them. This is no state of its own: a scared
    // person still walks, waits and crosses, only faster and somewhere else.
    Vec2 danger;
    float fleeTimer = 0.0F;
};

// A moving car, or the player.
struct Threat {
    Vec2 position;
    Vec2 velocity;
    float radius = 0.0F; // a circle around the whole thing, in meters
};

// What the person sees around them this step.
struct WalkerSurroundings {
    std::span<const Threat> threats;
    bool crossingClear = true; // #198 fills this in
    bool knocked = false;      // #198 fills this in
    // Where the shooter stood, if a shot was heard (Pedestrians::hearShot()
    // fills this in). Never pass the place that the bullet hit: if the two
    // places took turns, a person between them would turn round at every shot.
    std::optional<Vec2> danger = std::nullopt;
};

// The walk speed of the person with this seed: kPedestrianMinWalkSpeed plus
// up to kPedestrianWalkSpeedRange. It mixes kSpeedSeedMix into the seed
// first. So the caller may seed the step rng with the same number, and the
// speed and the first turn still come from different random numbers.
// The mix is 2^32 divided by the golden ratio. It is a common choice,
// because its bits are a good mix of ones and zeros.
inline constexpr std::uint32_t kSpeedSeedMix = 0x9E3779B9U;
[[nodiscard]] float walkSpeedOf(std::uint32_t seed);

// A new person standing on `link` at `station`, ready to walk. `forward`
// picks the way along the link. The speed comes from `seed`. The person
// faces the way they walk, and their place is kKeepRight to the right of
// the line. On a crossing link they start across at once. A link out of
// range gives a person in Return, who first looks for the network.
[[nodiscard]] Walker makeWalker(std::uint32_t seed, const WalkNetwork& network, std::size_t link,
                                float station, bool forward);

// The person's place: kKeepRight from the line, at their link and station,
// on their side. Walk, WaitToCross and Cross keep the person on it. A link
// out of range gives no place (nullopt).
[[nodiscard]] std::optional<Vec2> placeOf(const Walker& walker, const WalkNetwork& network);

// One simulation step of `dt` seconds for the person at `position`. It
// updates `walker` and returns the velocity the person wants, in meters per
// second. All randomness comes from `rng`, so the same seed gives the same
// walk.
//
// - Walk: follow the link at the person's speed, kKeepRight to the right of
//   the line. At a node, pick the next link at random. Never go straight
//   back, unless it is a dead end.
// - WaitToCross: before a Crossing link, stand at its start until
//   `crossingClear` is true, and at least kMinWaitSeconds.
// - Cross: walk across at kCrossSpeedFactor times the walk speed.
// - Dodge: a threat is close when its straight path, in the next
//   kDodgeLookAhead seconds, comes within its radius + kPedestrianRadius +
//   kDodgeMargin of the person. Then step sideways, away from its path, at
//   kPedestrianRunSpeed. Keep going for at least kMinDodgeSeconds, and
//   until no threat is close. Then Return.
// - Down: when `knocked` is true, stop for kDownSeconds. Then GetUp for
//   kGetUpSeconds, then Return.
// - Return: walk straight to the nearest network point, then Walk on from
//   there. With no network point within kReturnReach, stand still.
// - In Walk, WaitToCross and Cross: a person more than kOffPlaceDistance
//   from their place (pushed) switches to Return. A person closer than that
//   makes up the gap at no more than kCatchUpSpeed.
// - In Walk, Cross and Return: a person who is stuck (see kStuckSeconds)
//   turns back and walks their link the other way. One in Return walks on
//   at once, from the side of the line where they stand.
// - A `danger` scares the person for kFleeSeconds. Down, GetUp, Dodge and
//   Return come first and work as above. In the other states:
//   - They turn round if the way back leads away from the danger better.
//   - They move at kFleeSpeed, on a crossing too.
//   - At a node they take the link that leads farthest from the danger,
//     with no random number. If no link leads away, as at a dead end, they
//     stay there.
//   - They still wait at a crossing that is not clear. But if a sidewalk or
//     a corner there leads away, they take that one instead.
//
// The facing turns toward the velocity, and the walk cycle moves with the
// distance walked (kPedestrianGait). The velocity is never faster than
// kPedestrianRunSpeed. A position that is not finite, or no time, gives a
// zero velocity.
[[nodiscard]] Vec2 stepWalker(Walker& walker, const WalkNetwork& network, Vec2 position,
                              const WalkerSurroundings& around, Mulberry32& rng, float dt);

// How far the person has fallen, for the figure: 0 standing, 1 lying. It
// rises from 0 to 1 in kFallSeconds after a knock, and falls back to 0
// during GetUp.
[[nodiscard]] float downAmount(const Walker& walker);

} // namespace haganav::core
