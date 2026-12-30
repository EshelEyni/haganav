#pragma once

// The rules for crimes and for the phone calls that report them (#405): what
// each crime is worth, who can make it known, and how long a call takes. This
// is pure logic with no Box2D, no raylib and no random numbers. The world
// finds out what the player did and who saw it. These rules say what follows.

#include "core/fixed_timestep.hpp"
#include "core/math.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// --- What a crime is worth --------------------------------------------------------

enum class CrimeKind : std::uint8_t {
    Shooting,    // one shot from the player's gun
    HitCar,      // the player drove into another car
    HurtPerson,  // the first bullet in a person, or a knockdown by the player's car
    KillPerson,  // a person died of it
    StealCar,    // the player took a parked car
    HurtOfficer, // like HurtPerson, but a police officer
    KillOfficer, // keep this one last: kCrimeKindCount counts up to it
};

inline constexpr std::size_t kCrimeKindCount = static_cast<std::size_t>(CrimeKind::KillOfficer) + 1;

// How the police get to know about a crime.
enum class KnownBy : std::uint8_t {
    PoliceOrCaller, // police see it, or a person who saw it calls them
    PoliceOnly,     // only police who see it: people on the street do not care
    Always,         // the police know at once, also when nobody saw it
};

struct CrimeRule {
    int points = 0; // what it adds to the wanted level's points
    KnownBy known = KnownBy::PoliceOrCaller;
    // A crime of this kind counts again only this many steps after the last
    // one that counted. 0: every single one counts.
    int repeatSteps = 0;
};

[[nodiscard]] CrimeRule ruleOf(CrimeKind kind);

// One crime of the player.
struct Crime {
    CrimeKind kind = CrimeKind::Shooting;
    Vec2 at;                        // where the player was
    std::optional<std::size_t> car; // the car the player sat in, if any
    std::uint64_t tick = 0;         // the simulation step in which it happened
};

// --- Driving into another car ----------------------------------------------------------

// The player's car hits another car. It is a crime only if both of these hold.
// The first says that the blow was hard. It is how much the velocity of the
// player's car changed in one step. All cars weigh the same, and they do not
// bounce. So driving into a standing car takes only half of the speed: a car at
// 5 m/s changes by about 2.5. With 2 here, the crime starts at a bit over 4 m/s.
inline constexpr float kCarBlowChange = 2.0F; // meters per second
// The second says who is to blame. It is how fast the player's car drove into
// the other one. A car that stands still, or that is hit from behind, has 0 or
// less here.
inline constexpr float kCarBlowSpeed = 3.0F; // meters per second

// --- Crimes that repeat -------------------------------------------------------------

// The gun fires ten shots a second. If each one counted, a single burst would
// bring all the police of the city. So a kind with a repeat time counts once,
// and then not again until that time is over.
class RepeatTimes {
public:
    // True if a crime of this kind in step `tick` counts. It changes nothing.
    [[nodiscard]] bool counts(CrimeKind kind, std::uint64_t tick) const;

    // Starts the repeat time. Call it only for a crime that somebody saw. After
    // a shot that nobody saw, the next shot in front of people must count.
    void note(CrimeKind kind, std::uint64_t tick);

    // The call about `lost` will never land, so the police do not know of it.
    // If it started the repeat time that runs now, that time ends. Else the
    // police would ignore the next crime, although it is news to them.
    void forget(const Crime& lost);

private:
    // One entry for each kind: the last step that note() was told about.
    std::array<std::optional<std::uint64_t>, kCrimeKindCount> last_;
};

// --- Who calls ----------------------------------------------------------------------

inline constexpr std::size_t kMaxCallers = 3; // for one crime
inline constexpr float kWitnessSight = 30.0F; // a person sees the player this far, in meters

// A person who saw a crime. The id belongs to this one person. The index of
// their slot would not do: a new person gets the slot once this one is gone.
struct Witness {
    std::uint32_t id = 0;
    float distance = 0.0F; // meters to the player
};

// The ids of the kMaxCallers closest witnesses, closest first. With equal
// distances, the first in the list wins. So the same list always gives the
// same callers. With fewer witnesses, all of them call.
[[nodiscard]] std::vector<std::uint32_t> closestWitnesses(std::span<const Witness> witnesses);

// --- The calls ----------------------------------------------------------------------

inline constexpr int kReportSteps = 4 * kSimHz; // from the crime until the police know
inline constexpr std::size_t kMaxCalls = 32;    // that wait at the same time

// People on the phone about one crime.
struct Call {
    Crime crime;
    std::vector<std::uint32_t> callers; // the living ones, never empty
    int stepsLeft = kReportSteps;
};

// All the calls that wait. A call lands when its time is over. If all its
// callers die first, it is lost.
class Calls {
public:
    // Starts a call. Only the first kMaxCallers ids call. Without any id
    // there is no call. When kMaxCalls wait already, the new one is refused.
    // Returns true if the call waits now.
    bool add(const Crime& crime, std::span<const std::uint32_t> callers);

    // Strikes this person from every call. A call with nobody left is lost.
    // Call it before step(). Then a caller who dies in the very step in which
    // the call would land still stops it.
    // Returns the crimes whose call is lost. RepeatTimes::forget() must hear of
    // each one.
    [[nodiscard]] std::vector<Crime> personDied(std::uint32_t id);

    // Removes the waiting calls about this kind of crime, because the police
    // saw one themselves. Nobody stopped these calls, so stopped() stays.
    // Returns how many it removed.
    int drop(CrimeKind kind);

    // Removes every waiting call. The counts below stay, because they are about
    // the whole game. `calls = Calls{}` would set them back to 0.
    void clear();

    // Runs one simulation step. Returns the crimes whose call lands in it,
    // oldest call first. A call lands in the kReportSteps-th step after add().
    [[nodiscard]] std::vector<Crime> step();

    // Oldest first. Any change to the calls makes this view invalid.
    [[nodiscard]] std::span<const Call> all() const { return calls_; }

    // How many calls were lost because all their callers died.
    [[nodiscard]] int stopped() const { return stopped_; }
    // How many calls add() refused because kMaxCalls waited already.
    [[nodiscard]] int refused() const { return refused_; }
    // How many calls drop() and clear() removed.
    [[nodiscard]] int removed() const { return removed_; }

private:
    std::vector<Call> calls_;
    int stopped_ = 0;
    int refused_ = 0;
    int removed_ = 0;
};

// --- What becomes of a crime ------------------------------------------------------------

enum class CrimeFate : std::uint8_t {
    Seen,     // the police know at once
    Called,   // somebody saw it, and calls the police
    Unseen,   // nobody saw it who would tell the police
    Repeated, // it is part of a crime that counted a moment ago (see RepeatTimes)
};

inline constexpr std::size_t kCrimeFateCount = static_cast<std::size_t>(CrimeFate::Repeated) + 1;

// Decides what becomes of a new crime. `policeSaw` is true if some police saw
// it, and `witnesses` are the other people who did. It may start a call in
// `calls`, or drop the ones that the police need no more. Only for Seen must
// the caller tell the police (see learnOf() in wanted.hpp).
[[nodiscard]] CrimeFate judgeCrime(const Crime& crime, bool policeSaw,
                                   std::span<const Witness> witnesses, Calls& calls,
                                   RepeatTimes& repeats);

} // namespace haganav::core
