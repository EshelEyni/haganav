#pragma once

#include "core/combat/weapon.hpp"
#include "core/fixed_timestep.hpp"
#include "core/input.hpp"
#include "core/world.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace haganav::core {

// The outcome of a headless run.
struct HeadlessReport {
    std::uint64_t framesRequested = 0;
    std::uint64_t framesRun = 0;
    bool ok = true;
    std::vector<std::string> violations; // empty when ok
    // The frames that ended with the player on foot touching a solid (see
    // kWallContactMargin). A run with none never tested "not inside a solid".
    // Frames in a car do not count: that check is for the player on foot.
    std::uint64_t wallContactFrames = 0;
    // The frames that ended with the player in a car. A run with none never
    // drove, so it did not test the car physics or the driven car's rules.
    std::uint64_t driveFrames = 0;
    // How many pedestrians were active at the end, and the most that were
    // active after any frame. A city run with a peak of 0 never tested the
    // pedestrians. The test scene has none.
    std::size_t pedestrians = 0;
    std::size_t peakPedestrians = 0;
    // The same for the AI traffic cars. A city run with a peak of 0 never
    // tested the traffic. The test scene has none.
    std::size_t trafficCars = 0;
    std::size_t peakTrafficCars = 0;
    // How many times a car knocked a pedestrian down in the run (see
    // World::knockdowns()). The test scene has no pedestrians, so it is 0.
    std::uint64_t knockdowns = 0;
    // The steps that ended with two AI cars touching, excused or not (see
    // World::trafficContactSteps()). The test scene has no traffic, so 0.
    std::uint64_t trafficContacts = 0;
    // How many times the junction watchdog let an AI car in (see
    // junctions.hpp). The test scene has no traffic, so 0.
    std::uint64_t junctionTimeouts = 0;
    // How many shots the player fired in the run (see World::shotsFired()).
    std::uint64_t shotsFired = 0;
    // How many of them hit a person, and how many people died (see
    // World::peopleHit() and World::kills()). The test scene has no people.
    std::uint64_t peopleHit = 0;
    std::uint64_t kills = 0;
    // How many of the dead an AI car killed (see World::killsByAiCars()). Such
    // a death is allowed, so no check fails on it. But it should be rare. A
    // jump in this number is a sign that the traffic broke.
    std::uint64_t killsByAiCars = 0;
    // How many of the dead the player killed (see World::killsByPlayer()).
    std::uint64_t killsByPlayer = 0;
    // The player's cash at the end, in shekels (see World::cash()).
    int cash = 0;
    // The player's health at the end, 0 to 100 (see World::playerHealth()).
    float playerHealth = 0.0F;
    // The player's armor at the end, 0 to 100 (see World::armor()).
    float armor = 0.0F;
    // How many times the player's health ran out and they woke up at a clinic
    // (see World::clinicVisits()).
    std::uint64_t clinicVisits = 0;
    // How many times the police arrested the player and they woke up at a
    // station (see World::arrests()), and what they paid in fines, in shekels.
    std::uint64_t arrests = 0;
    int fines = 0;
    // How many crimes the player committed, seen or not (see World::crimeLog()).
    std::uint64_t crimes = 0;
    // What became of them. The police learned at once of `crimesSeen`, and by
    // phone of `crimesReported`. Nobody who tells the police saw `crimesUnseen`.
    // The rest repeated an earlier crime (see RepeatTimes), or their call never
    // landed. `callsStopped` calls ended because all their callers died.
    std::uint64_t crimesSeen = 0;
    std::uint64_t crimesReported = 0;
    std::uint64_t crimesUnseen = 0;
    int callsStopped = 0;
    // The wanted level at the end, and the highest one after any frame.
    int wantedLevel = 0;
    int peakWantedLevel = 0;
    // The frames that ended in a chase, and those that ended in a search. Then
    // how many chases the player got away from by hiding. Waking up at a clinic
    // or a station ends a chase too, but that is no escape.
    std::uint64_t chaseFrames = 0;
    std::uint64_t searchFrames = 0;
    std::uint64_t chasesEscaped = 0;
    // The police cars in the streets at the end, and the most after any frame.
    // Then how many people a police car killed. `kills` counts them too.
    std::size_t policeCars = 0;
    std::size_t peakPoliceCars = 0;
    std::uint64_t killsByPoliceCars = 0;
    // The police officers on foot at the end, and the most after any frame.
    std::size_t officers = 0;
    std::size_t peakOfficers = 0;
    // How many officers died, whoever killed them. `kills` counts them too.
    std::uint64_t officersKilled = 0;
    Vec2 finalCameraFocus;
    Vec2 finalPlayerPosition;
    std::optional<Vec2> finalCratePosition; // empty in city mode
};

// How long each part of the script is, in frames. Together they make one
// cycle of scriptedInput().
inline constexpr std::uint64_t kScriptOnFootFrames = std::uint64_t{22} * kSimHz;
inline constexpr std::uint64_t kScriptSeekFrames = std::uint64_t{6} * kSimHz;
inline constexpr std::uint64_t kScriptDriveFrames = std::uint64_t{10} * kSimHz;
inline constexpr std::uint64_t kScriptStopFrames = std::uint64_t{3} * kSimHz;
inline constexpr std::uint64_t kScriptShootFrames = std::uint64_t{6} * kSimHz;

// The shoot part starts here, counted from the start of the cycle.
inline constexpr std::uint64_t kScriptShootStart =
    kScriptOnFootFrames + kScriptSeekFrames + kScriptDriveFrames + kScriptStopFrames;

// How long one cycle of scriptedInput() is, in frames: 47 seconds. CI runs
// 3600 frames (60 s), so every CI run does one full cycle.
inline constexpr std::uint64_t kScriptCycleFrames = kScriptShootStart + kScriptShootFrames;

// How far away the script looks for a person to shoot at, in meters. It is
// less than kSmgRange, so every shot at a person can reach them.
inline constexpr float kScriptAimReach = 35.0F;
static_assert(kScriptAimReach < kSmgRange, "the script must not aim at people out of range");

// The scripted input for a given frame, so headless runs exercise the input
// path, the collisions and the cars. Each cycle of kScriptCycleFrames does
// this:
// 1. On foot, 22 s:
//    - walk a square: 2 s east, north, west, then south;
//    - run the same square, so each side is twice as long;
//    - run one way for 3 s, then back for 3 s. The way turns each cycle:
//      north, west, south, then east. In most places one of them pushes the
//      player into a building or the city edge for a while.
// 2. Seek, 6 s: run to a parked car by the shortest free way, around
//    buildings, walls, trees and AI cars that stand still (see
//    nextSeekPoint() in seek_route.hpp). If no car has a free way within
//    kSeekReach, run straight at the nearest parked car. Press E (get in)
//    once a car is within kEnterRange. E never takes a car with an AI
//    driver, so the seek never runs to one. A player who gets in early
//    waits in the car, with no pedal down, until the drive starts.
// 3. Drive, 10 s: full throttle, then a hard right turn at speed (the car
//    slides), then 1 s more of that turn with the handbrake (the car
//    drifts), then the brake (it stops the car, and then drives it
//    backward), then the gas with a hard left turn. A player still on foot
//    keeps seeking. Hitting a wall is fine: it tests "no car inside a solid".
// 4. Stop, 3 s: both pedals, which stop the car and keep it stopped. Press E
//    (get out) on every step while in the car. The game ignores E while the
//    car is faster than kMaxExitSpeed, so the player gets out as soon as the
//    car is slow enough. Once out, the player stands still.
// 5. Shoot, 6 s: stand still and fire for 1 s, then rest for 0.5 s, four
//    times. Aim at the closest person within kScriptAimReach with a free
//    line to them. With nobody there, fire the way the player faces. A
//    player still in a car does the same as in the stop part, and starts to
//    shoot once out. The script cannot get a gun, so runHeadless() hands
//    one out. This part is last on purpose: a change to it moves nothing in
//    the first cycle before it.
// It also zooms in or out once every few seconds.
// The script reads the world: is the player in a car, where are the cars and
// the people, and what is in the way? It never changes the world, and it
// remembers nothing between two frames. The world itself is deterministic, so
// the same run always gives the same input.
[[nodiscard]] InputState scriptedInput(std::uint64_t frame, const World& world);

// How close the player must come to a solid for a frame to count as a wall
// contact, in meters. A wall stops the player at its surface, or a few
// millimeters in (see kSolidOverlapTolerance in world.hpp). So 2 cm catches
// every frame where a wall stops the player, or where the player slides
// along it, and nothing much farther away.
inline constexpr float kWallContactMargin = 0.02F;

// An extra invariant check. It gets the world and the frame number, and
// returns the broken rules (empty when all is well). Tests use it to break
// an invariant on purpose; later milestones can add their own rules.
using ExtraCheck = std::function<std::vector<std::string>(const World&, std::uint64_t frame)>;

// Runs `frames` fixed simulation steps with scripted input and checks the
// world invariants after every step. `extraCheck`, when set, runs after the
// world's own checks. Stops at the first frame with a broken invariant.
// At the start of each shoot part of the script, a player with less than one
// pack of ammo gets the gun and one more pack. So every shoot part can fire.
// It also checks:
// - the world's invariants once before frame 0, so a player that starts
//   inside a solid fails at once (the first step could push it out);
// - when `requireContactAndDrive` is true, that a run of a full script
//   cycle had at least one wall contact frame, one drive frame and one shot.
//   From the default start, the first cycle reaches a wall, steals a car
//   and fires the gun. A run with no contact did not really test the
//   collisions, a run with no drive did not test the cars, and a run with
//   no shot did not test the gun. Hitting a person is not required: maybe
//   nobody stands in view. In a city with sidewalks, at least
//   one pedestrian must have been active too, or the run did not test the
//   pedestrians. In a city with usable lanes, at least one AI car must have
//   been active, or the run did not test the traffic. A start the user
//   picked (--player-at) may be far from any wall, car, sidewalk or lane,
//   so main() turns the rule off for it.
[[nodiscard]] HeadlessReport runHeadless(World& world, std::uint64_t frames,
                                         const ExtraCheck& extraCheck = {},
                                         bool requireContactAndDrive = true);

// One line of JSON. Agents and CI read it.
[[nodiscard]] std::string toJson(const HeadlessReport& report);

} // namespace haganav::core
