#pragma once

// The AI traffic of a city (#195). It drives the cars of the traffic pool
// (Cars::addTrafficPool()) along the city's lanes.
//
// AI cars appear on the lanes in a ring around the camera, out of view, and
// leave once they are far away (spawn_ring.hpp). Each car on the streets has
// a traffic agent (agent.hpp): it follows its route through the junctions,
// and gives the car its pedals and its wheel in every step. Box2D then
// moves the car, as it moves the player's car.
//
// Each car keeps a safe gap to what is ahead of it: other cars, the player
// and the pedestrians (gap.hpp). At junctions the cars take turns by
// give-way rules (junctions.hpp). A car drives around a car that stands
// still for good, and a stranded car drives back onto its lane (detour.hpp).
//
// Cars owns the cars and the PhysicsWorld owns their bodies. This class
// keeps only the AI part of each car, so it gets both as parameters.
//
// This is pure logic with no raylib.

#include "core/art/mulberry32.hpp"
#include "core/cars.hpp"
#include "core/fixed_timestep.hpp"
#include "core/map/city_map.hpp"
#include "core/map/parked_cars.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"
#include "core/physics_world.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/detour.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/junctions.hpp"
#include "core/traffic/routes.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

// Seeds the random numbers that pick where AI cars appear, their colors,
// and their agents' seeds.
inline constexpr std::uint32_t kTrafficSeed = 2;

// --- Where a new car may appear ---------------------------------------------------

// The spawn ring picks a spot on a lane's line (Lane::points). The new car
// then stands at the closest point of its lane path, facing along the path
// (#251). Near a sharp corner of the line, the path cuts inside it. Every
// rule below holds where the car stands.

// A new car appears at least this far from every road graph node. A lane
// path stops up to kMaxJunctionSetback (12 m) before a node. So the new car
// always stands on its lane's path, and never in a junction.
inline constexpr float kTrafficNodeClearance = 12.0F; // meters

// No other AI car, and not the player's car, may be this close to the spot.
// A new car starts at rest. One that appeared right in front of a moving
// car would make it brake hard.
inline constexpr float kTrafficSpawnCarGap = 10.0F; // meters, center to center

// No pedestrian may stand this close to the spot, and the player must be
// farther away than kTrafficSpawnPlayerGap. Both are measured from the new
// car's center.
inline constexpr float kTrafficSpawnPersonGap = 4.0F;  // meters
inline constexpr float kTrafficSpawnPlayerGap = 15.0F; // meters

// The new car's box, grown by this much, must touch no car at all. The
// gap above only looks at moving cars. This also keeps a new car off a
// parked car, or off a car the player left in the road. The lanes keep
// clear of the parked cars, but on a narrow street only by a few tens of
// centimeters, so the box grows only a little to the sides.
inline constexpr Vec2 kTrafficSpawnBoxMargin{1.0F, 0.1F}; // meters: at each end, at each side

// On the first step the pool fills up at once, as close as this to the
// camera. The streets are then not empty at the start. The same happens after
// refill(). A try can miss, so it allows two tries for each car. Other steps
// add at most one car.
inline constexpr float kTrafficFirstFillInner = 15.0F; // meters
inline constexpr std::size_t kTrafficFirstFillTries = 2 * kMaxTrafficCars;

// A stranded car (see agent.hpp) holds still in the road, and so does a
// blocked one (see gap.hpp), until a detour (detour.hpp) gets it going
// again. It leaves once it is this far past the edge of the view, so nobody
// sees it vanish.
inline constexpr float kStrandedViewMargin = 10.0F; // meters

// --- What World::checkInvariants() allows ---------------------------------------

// No AI car may be farther than the despawn distance plus this from the
// center of the last spawn and despawn pass. A car can drive on a little
// in the step after that pass, and a crash can throw it.
inline constexpr float kTrafficDespawnSlack = 30.0F; // meters

// An AI car that is not stranded must stay this close to its lane. A car
// that goes past it while something touches it, or in the
// kTrafficContactMemorySteps steps after a touch, is excused until it is
// back on its lane. It slows down to steer back, so that can take longer
// than the touch memory. A car that drifts off on its own is a bug.
// The memory only counts down while the car moves. A car that waits in a
// queue can be pushed off its line, and it only drifts out once it drives.
inline constexpr float kMaxLaneError = 1.5F; // meters
inline constexpr int kTrafficContactMemorySteps = 2 * kSimHz;

// Two AI cars crash when their boxes touch (World::checkInvariants()). Box2D
// lets two shapes in contact rest up to its "linear slop" apart: 5 mm. So
// boxes this close count as touching: twice the slop. It must not be much
// more. Two cars that pass each other on a narrow street can come within a
// few centimeters with no touch, and that is no crash.
inline constexpr float kTrafficTouchMargin = 0.01F; // meters

// A crash that the player starts is not the AI's fault. An AI car is
// excused for this long after the player on foot or the player's car
// touches it. An excused AI car passes its excuse on to every AI car it
// touches, so the excuse spreads down a pile-up. But it passes on only the
// steps it has left. So every excuse in a pile-up ends at most this long
// after the player's last touch. Two excused cars that keep touching do
// not renew each other (#253). If they still touch then, it is a crash.
// A touch that starts or passes on an excuse counts even if Box2D parts the
// two cars again inside the same step (#283).
//
// But a touch that an excuse covers keeps its excuse while both cars stand
// still (#256). The touch counts down from the excuse the cars had, and only
// while one of the two moves. The player's car can shove a waiting queue
// together, or two cars head-on, and drive away. In a run, two AI cars then
// stood pressed head-on, and no AI car drove into anything. An AI car waits
// while the car it touches stands still, so such cars can stay pressed for a
// long time.
// The touch runs down by one step in each step in which one of the two cars
// moves faster than kCarStopSpeed. A slow push counts too: one step for each
// kCarStopSpeed times one step (8.3 mm) that it moves a car. A car that
// pushes a car which holds still is slowed down by it. In a test, a car that
// backed into a held car at 0.6 m/s pushed it 1.6 m in 9 s, under 8.3 mm in
// every step. An AI car's engine (kCarEngineAcceleration) is weaker than the
// brake of a car that holds still (kCarBrakeDeceleration), so a faulty AI car
// can push like that. So a car that drives on and keeps pressing into the
// other one still crashes, fast or slow, once the touch's time runs out.
// One case is still not caught: a car that presses with the gas, but cannot
// move the other car at all, is not reported while the touch lasts.
// This time belongs to the touch, not to the cars, and no car passes it on.
// A third car that later drives into one of them crashes as soon as their
// own excuses have run out.
// A car that first touches another one late, near the end of its excuse,
// passes on only a few steps. Once both cars stand still, the touch keeps
// those steps, however few. They run out only if the two cars still move
// about 3 s after the player's touch. By then a pushed AI car has braked to a
// stop (kCarBrakeDeceleration stops even a car at top speed in about 2 s),
// or it drives by itself again. A crash it drives into then is its own.
//
// A pedestrian whom the player's car just hit counts as the player here
// (TrafficPerson::hitByPlayer). People on foot cannot push a car: the limit
// (Cars::limitApproaches()) stops a person, a line or a crowd (#237), and
// the player on foot too (#239). But the player's car can squeeze a person
// into an AI car and shove it along, and never touch the AI car itself. In
// a test, the player's car hit a person at a waiting AI car's rear bumper
// at 5 to 20 m/s, with the gas held down. It shoved the AI car 3.8 to 5.1 m,
// into the car ahead.
// Only the person's touch shows that the player started it.
// A touch from any other person excuses nothing. That person cannot move
// the car, so an excuse would only hide a real crash: a person brushes a
// waiting car, and a moment later it drives into another one (#245).
//
// A car that nobody drives counts as the player's car here, for a short
// while after the moving player's car touched it (kPlayerPushExcuseSteps).
// That is a parked car, or a car the player left. The player's car can shove
// it into an AI car, and push that AI car into the next one, and never touch
// an AI car itself (#258). In a run, the player's car hit a parked car at
// 7 m/s with the gas held down. The parked car hit the back of a waiting AI
// car, and the player's car pushed both on for 1.3 s, into the car ahead.
// An AI car never gets this mark, even when the player's car touched it.
// That touch already excuses it, and it passes on only the steps it has
// left (#253).
//
// A police car that chases the player (TrafficSurroundings::chasers) follows
// no lane and no traffic rule. So while it moves, its touch counts as the
// player's car here, and so does its push on a car that nobody drives (#414).
// A chaser that stands still excuses nothing. A patrol follows every traffic
// rule, so it is judged like any other AI car.
inline constexpr int kCrashExcuseSteps = 3 * kSimHz;

// How long a car that nobody drives counts as the player's car after the
// moving player's car, or a moving chaser, touched it (see
// kCrashExcuseSteps). It is the same time as for a person the player's car
// hits (kPlayerHitExcuseSteps in pedestrians.hpp). Once the pushing car lets
// go, the pushed car's parking brake (kCarParkingBrake) takes 5 m/s off its
// speed in this time. A longer time would hide real faults.
inline constexpr int kPlayerPushExcuseSteps = kSimHz / 2;

// --- Detours (detour.hpp) ---------------------------------------------------------

// A detour's way must be clear for this far past its end, on the lane. The
// car can then pull all the way back in, and never stops half on the other
// side: kStandstillGap plus a car.
inline constexpr float kDetourClearAhead = kStandstillGap + (2.0F * kCarHalfSize.x); // meters

// --- Detours near a junction or a narrow bend (#246) ----------------------------------
//
// A car can stand still for good just before a junction zone or a bend zone
// (junctions.hpp), or just past one. A pass around it then runs into the
// zone. The junction rules know nothing of the detour's region, so a detour
// used to keep half a car away from every zone. Then no car could get past
// such a car, and its lane stayed closed until the cars that waited behind
// it despawned. A triage of long stands found this behind 18% of the time
// that AI cars stood still for over a minute.
//
// Now a detour may run into the zones of the car's group: the next junction
// or bend, and the zones that follow it closely. It may not run into any
// other zone. The car then takes its turn there for the whole detour, as a
// driver who pulls out to pass a parked car at a corner waits until the
// junction is clear:
// - The junction rules see the car on its moved path: its track through the
//   zones is the detour's track. So a car whose track the detour crosses
//   waits for it, and the other way round.
// - Until the rules let it in, the car does not start. It stands where it
//   is, and the rules see its stop line there: kDetourTurnLine ahead of
//   its front bumper. So it asks at once, and it commits as soon as the
//   rules let it in. A committed car never stops for the rules again until
//   it has left its group (junctions.hpp). So it holds its turn for the
//   whole way through the zones.
// - The region (Traffic::Detour) leaves out the boxes in those zones. The
//   junction rules keep the other cars out there instead. Otherwise a car
//   that the rules let in first could stop short of a box that the waiting
//   car has not reached yet, inside the junction, and each would wait for
//   the other.
// - The detour also needs room on its way through the group (rule 2),
//   along the moved path. A car whose way fills up while it waits gives up
//   the detour. Its agent goes back to how it was, and it tries again later.
//   So it never holds its region while its way out is full. While it waits
//   for another car (rules 1, 3 and 4), it does hold its region. That car
//   may itself wait for the region. So the wait ends after
//   kDetourGiveUpSteps, and the car gives up the detour (#242).
// - A car that has committed to its group already gives that up when it
//   plans such a detour: the rules must judge its new track first.
//
// Two more rules let the cars that wait at a zone get past a still car:
// - A car that the junction rules hold may plan a detour too. Its detour
//   runs into the zone, so it waits for its turn anyway.
// - Rule 2 holds a car at its stop line while a car stands on its way out
//   of the junction. If that is a car that stands still for good, it never
//   clears. So the held car plans a pass around it, from its stop line,
//   through the zone. Along the moved path, the still car is no longer on
//   its way.
// The detour's own checks (detour.hpp, and kDetourWatchExtra below) still
// keep it clear of every car that comes the other way.
inline constexpr float kDetourTurnLine = kCommitMargin; // meters

// A person in a detour's way keeps the car from starting on it only when
// they are within kDetourClearAhead of the car's front, or stand still:
// slower than kDetourStillPerson. A person farther along who walks moves on
// before the car gets there. If not, the car's gap keeping stops it for
// them, as on its lane. And a walker who cannot get past the car turns
// back after a few seconds (see kStuckSeconds in walker.hpp).
inline constexpr float kDetourStillPerson = 0.3F; // meters per second

// No other AI car may be on its way into a detour, as far as it looks ahead
// (gapLookAhead()) plus this. A car farther off sees the detour in time, and
// stops short of it.
inline constexpr float kDetourWatchExtra = 20.0F; // meters

// A car that backs up keeps this much room to whatever is behind it. It
// backs up at kBackUpSpeed, with the brake pedal at kBackUpPedal (at rest,
// the brake pedal drives a car backward, see stepCarMotion()). It counts as
// far enough back within kBackUpDone of its goal.
inline constexpr float kBackUpGap = 0.5F;   // meters
inline constexpr float kBackUpSpeed = 1.0F; // meters per second
inline constexpr float kBackUpPedal = 0.3F;
inline constexpr float kBackUpDone = 0.2F; // meters

// The car's own sweep (sweptBoxes() in detour.hpp) guards every move of a
// detour. A car starts a detour, a rejoin, or the drive off after it backs
// up only when its sweep over the next kDetourStartSweep meters keeps
// kDetourSweepGap to every other car and every person, and touches no
// solid. The sweep covers the turn from the car's heading onto the moved
// path. On the way, the car looks kDetourHoldSweep meters ahead along its
// sweep in each step. If that would come within kDetourSweepGap of a car or
// a person, it stops and waits. The gap is small on purpose: a car on its
// lane keeps only about 0.25 m to the cars parked at the curb.
// So on a detour the sweep looks out for the still cars beside the way, and
// the gap keeping leaves them out up to the detour's end (nearestAhead()).
// Its corridor starts as a straight line at the front bumper. Where the
// path turns, that line cuts through a car that the car is just passing.
// The car then stopped there for good, with room to drive on (#242).
//
// A detour through a junction or a bend (#246) can be much longer than
// kDetourStartSweep, with a tight turn far along it. The boxes that
// clearDetour() checks lie exactly on the moved path. The car cannot turn as
// tightly as the path, so it cuts the corner or swings wide. In a run, a car
// pulled out 30 m before a bend with a parked car on its inside. At the bend
// its corner was 10 cm short of room. It stood there until the run ended,
// and kept its turn in the junction all that time.
// So before a car starts, its sweep must also be clear of solids and of cars
// that stand still for good on the whole way. People and cars that drive do
// not count here. They will have moved on by then. The first
// kDetourStartSweep meters have the start check. The gap is kDetourSweepGap
// again: an ordinary pass comes that close to the cars at the far curb. The
// car never drives exactly as this forecast. So a car that only just fits may
// still stop halfway. Then it gives up the detour (kDetourGiveUpSteps). A
// wider gap here is no way out: it also keeps a stranded car that stands
// close to a parked car from ever driving back onto its lane.
//
// The same tight turn can also carry the car wide of its path. In two runs,
// a car with its wheel at full lock drifted 1.5 m off its detour, and that
// is kMaxLaneError. So a detour is no good if the sweep strays more than
// kMaxDetourSwing from the path. That is less than kMaxLaneError, because
// the real car swings a little wider than the sweep. A much lower limit
// also refuses detours that work.
// A detour can end right before a bend. The car then goes wide just after
// the end. So the check goes on for kDetourEndSweep past it.
inline constexpr float kDetourStartSweep = 8.0F; // meters
inline constexpr float kDetourHoldSweep = 3.0F;  // meters
inline constexpr float kDetourSweepGap = 0.05F;  // meters
inline constexpr float kDetourEndSweep = 6.0F;   // meters
inline constexpr float kMaxDetourSwing = 1.1F;   // meters
// A stranded car came to rest after a crash, often right next to another
// car. It starts back only once it has kDetourStartGap all around it now.
inline constexpr float kDetourStartGap = 0.2F; // meters

// --- A car that stands on its detour (#242) --------------------------------------
//
// Something can hold a car on its detour for good:
// - A person who waits to cross stands in its way, and it stands on the
//   crossing. The person goes only once no car touches the crossing.
// - Its next few meters come too close to a parked car, although the check
//   before the start (fitsWholeWay()) saw room there.
// - Another car stands in its way, and waits for it in turn.
// All that time, the car keeps its region and its turn at the junction, so
// other cars wait too. In a run, one car stood like this for 420 s.
//
// So a car that has stood on its detour for kDetourGiveUpSteps gives it up:
// 1. It backs up straight, by as much as it has room for, but at most
//    kMaxBackUp. That takes it off a crossing, and it gives it room to
//    steer. It must not back up too far off its path (see kYieldLaneError).
// 2. It is stranded there (StrandCause::GaveUp). It drops its region and
//    its turn, and other cars drive around it, as around any stranded car.
// 3. Like any stranded car, it looks for a way back onto its lane twice a
//    second (planRejoin()). It judges the way from where it stands now. So
//    a car whose still car has left just drives back onto its lane.
//
// Ten seconds is longer than a person needs to walk across a street, so a
// car does not give up for someone who is only passing. It is also longer
// than kJunctionWatchdogSteps. So a car that waits for its turn gets the
// watchdog's help first. If it still has no turn, it gives the detour up
// too. It has not moved yet, so it needs no way back (dropWait()).
inline constexpr int kDetourGiveUpSteps = 10 * kSimHz;

// --- A car off its line, and knots (#238) -----------------------------------------

// The gap keeping watches a corridor along the car's path (gap.hpp). A car
// that a push left off its path does not drive where that corridor is. It
// drives along its nose while it steers back, so its corners may swing into
// a car beside the corridor. In a jam, an AI car stood 1.46 m off its lane,
// turned toward another AI car. That car drove off across its front and out
// of its corridor. The first car then drove off too, and ran into the other
// car's back corner.
// So a car whose front corners stick out of its corridor by more than
// kStartSweepOutside (see cornersOutside() in gap.hpp) also checks its own
// sweep (sweptBoxes() in detour.hpp) while it is no faster than
// kDetourSpeed. The sweep runs for as far as the car may drive now (its stop
// distance), and at most kDetourStartSweep. If it would come within
// kDetourSweepGap of a car or a person, the car waits. A car that nobody
// drives does not count (see abandoned()): it would never move out of the
// way. The gap keeping and the detours deal with it.
// A car that stood still off its line "creeps" back to it: it drives no
// faster than kDetourSpeed, and it checks its sweep at every step, until it
// is back on its line. The sweep steers as a car does at a crawl. A faster
// car swings wider than that. In a jam, a car that another car had made
// room for sped up and ran into that car this way.
inline constexpr float kStartSweepOutside = 0.25F; // meters

// An AI car that stands behind a still car, and finds no way around it, is
// "stuck". In a jam, the player's car pushed an AI car up to a car the
// player then left in the road. Its corner stuck out into the other lane.
// A car that came the other way waited for it, and stood in the way of its
// detour. So a stuck car counts as a still car (see stillCar()). The cars
// that wait for it then drive around it, as around any still car. And a
// detour may start in front of a stuck car (see clearDetour()). Two cars
// that stood behind the same still car, one on each side, each waited for
// the other to come through first.
//
// Two AI cars can still block each other for good (a "knot"). Neither one
// can drive around the other. A knot is one of these:
// - Each car waits for the other: the other one is ahead of it, or in its
//   sweep.
// - One car waits in front of a stuck car. For example, the stuck car's
//   corner is in its way. A car that waits behind a stuck car, say in a
//   queue in its lane, is not in a knot. Backing up cannot help it, so it
//   drives around the stuck car instead.
// After a car has waited kKnotWaitSteps in a knot, one car gives way: it
// backs up (as before a detour, see kBackUpGap) until it is out of the
// other car's way. That is the corridor of the other car's gap keeping,
// and its sweep if it is off its line. The corridor at rest already looks
// 20 m ahead (kMinGapLookAhead), far past any car in a knot. But the sweep
// starts where the car stands. So the car that gives way checks the sweep
// until the other car has driven kYieldPassed. A sweep from where it stands
// now is not enough. The other car sweeps again as it drives, and a car
// that backed up too little was in its way again. The car also keeps
// kYieldSweepGap from that sweep. The sweep turns the car back to its line
// a little sooner than the car does, so a car that kept only
// kDetourSweepGap stood in the way again. The car backs up in steps of
// kYieldStep, and no more than kMaxBackUp. Its center may end at most
// kYieldLaneError off its own path, or no farther off than it is now. Then
// it stands still while the other car drives on.
//
// Who gives way is a fixed rule, so a run always does the same thing. A
// stuck car gives way to the car that waits for it. Of two cars that wait
// for each other, the one with the lower index tries first. If backing up
// does not free the other car's way, the other one tries. If no car can,
// they try again after kKnotRetrySteps.
//
// The car that gives way drives on once the other car has moved
// kYieldPassed from where it stood, or has left, or after kYieldMaxSteps.
inline constexpr int kKnotWaitSteps = 2 * kSimHz;
inline constexpr int kKnotRetrySteps = kSimHz;
inline constexpr float kYieldSweepGap = 0.3F;                // meters
inline constexpr float kYieldStep = 0.5F;                    // meters
inline constexpr float kYieldLaneError = 1.0F;               // meters
inline constexpr float kYieldPassed = 2.0F * kCarHalfSize.x; // meters
inline constexpr int kYieldMaxSteps = 10 * kSimHz;

// The edges where AI cars may appear: the usable edges (Routes::usable())
// in the largest group of lanes where a car can drive from any lane to any
// other. Graph books call such a group "strongly connected". A car that
// starts outside it may drive into it, or into a small loop of its own. But
// it never comes back, so the traffic would slowly drain away from the
// rest of the city. The list is in edge order.
[[nodiscard]] std::vector<std::size_t> spawnEdges(const Routes& routes);

// --- What the traffic sees around it ----------------------------------------------

// A person the traffic must look out for: the player or a pedestrian.
struct TrafficPerson {
    Vec2 position;
    Vec2 velocity; // meters per second
    float radius = 0.0F;
    // True for a person whom the moving player's car touched in the
    // last kPlayerHitExcuseSteps steps (Pedestrians::hitByPlayer()). The
    // player may have thrown them into an AI car (see kCrashExcuseSteps).
    bool hitByPlayer = false;
};

// Everyone who is not an AI car, in one step. The world fills it in before
// the traffic step, for the spawn checks and the gap keeping. It fills it in
// again after the physics step, for the crash check.
struct TrafficSurroundings {
    // The player. While the player drives, its position and velocity are
    // the car's.
    TrafficPerson player;
    // The car the player drives, or std::nullopt on foot.
    std::optional<std::size_t> playerCar;
    // Everyone else on foot: every active pedestrian, and every officer.
    std::vector<TrafficPerson> pedestrians;
    // The police cars that a chase drives now, as indices in Cars. Such a car
    // has no agent (see Traffic::release()). Without this list, the traffic
    // would take it for a car that nobody drives.
    std::vector<std::size_t> chasers;
};

class Traffic {
public:
    // A test the world passes in: true if a car's box touches a solid that
    // stops a car (World::carTouchesSolid()). A new car must not.
    using SolidTest = std::function<bool(const TurnedBox& box)>;

    // Builds the city's lanes (buildLanes()), which keep clear of `parked`,
    // and the routes over them (Routes). The routes' paths keep clear of the
    // solids that `touchesSolid` finds (clearOfSolids()). AI cars appear on
    // the lanes of spawnEdges(). `pool` lists the car index of every traffic
    // slot (Cars::trafficCars()). The traffic copies what it needs, so the
    // map and the lists may go away afterward. The test is kept, so what it
    // reads must outlive the traffic.
    Traffic(const CityMap& map, std::span<const ParkedCar> parked,
            std::span<const std::size_t> pool, SolidTest touchesSolid = {});

    // Adds a slot for each police car in `cars` (Cars::policeCars()). Call it
    // once, after the police pool exists. The constructor cannot do it: the
    // pool is made last (see Cars::addPolicePool()). `cars` must be in order,
    // and come after every traffic car. A car that does not is skipped, so a
    // second call changes nothing.
    // The traffic never puts a car of its own into these slots. Only
    // startPatrol() and addPatrol() do.
    void addPoliceSlots(std::span<const std::size_t> cars);

    // True if the city has a lane in spawnEdges(), so AI cars can appear
    // somewhere.
    [[nodiscard]] bool hasLanes() const { return !spawnLines_.edges.empty(); }

    [[nodiscard]] const Routes& routes() const { return routes_; }

    // Call it just before the physics step, before Cars::beforeStep().
    // - It removes each AI car farther than the despawn distance from
    //   `view.center`, and each stranded or blocked one that is out of view.
    // - It adds new cars in the spawn ring (see the spawn rules above). On
    //   the first call, and on the first one after refill(), the pool fills
    //   up at once, from kTrafficFirstFillInner out. Other calls add at most
    //   one car.
    // - Each AI car's agent picks its pedals and wheel. Its stop distance
    //   keeps kStandstillGap to the nearest thing ahead (gap.hpp), or
    //   kDetourStandoff to a car that stands still for good. The input
    //   goes on the end of `drivers`, for Cars::beforeStep().
    // - A car that waits behind a car that stands still for good drives
    //   around it, and a stranded car drives back onto its lane, when the
    //   way is clear (detour.hpp). `touchesSolid` tells whether the way
    //   runs into a building or a wall.
    // A pool car that something else turned on has no agent: it gets no
    // driver, but it still leaves when it is far away. One that something
    // else turned off loses its agent. A police car with no agent is not the
    // traffic's business: it stays, near or far.
    void beforeStep(PhysicsWorld& physics, Cars& cars, SpawnView view,
                    const TrafficSurroundings& around, const SolidTest& touchesSolid,
                    std::vector<Cars::Driver>& drivers);

    // Makes the next beforeStep() fill the pool at once, as the very first one
    // did (see Pedestrians::refill()).
    void refill() { filled_ = false; }

    // Call it just after the physics step. It notes which AI cars touch
    // something (PhysicsWorld::touchesAnything()), and which ones that
    // excuses for being off their lane (see kMaxLaneError). It notes the
    // cars that the player's car pushes (see kPlayerPushExcuseSteps). It
    // also finds the AI cars that touch each other, and which of them
    // crashed (see crashes()). `around` holds everyone as the step left
    // them. While the player drives, `around.playerCar` is the car, and
    // `around.player` is not used.
    void afterStep(const PhysicsWorld& physics, const Cars& cars,
                   const TrafficSurroundings& around);

    // Puts an AI car on `edge`, `station` meters along its lane from the
    // lane's first point, facing along it, at rest. Its agent's routes come
    // from `seed`, which also picks its color. It takes the first free slot
    // of the pool. Like World::placeCar(), it does not check for solids or
    // other cars. Tests use it to set up a junction. It gives the car's
    // index, or std::nullopt when the pool is full, or the edge has no lane
    // path to follow.
    std::optional<std::size_t> startCar(PhysicsWorld& physics, Cars& cars, std::size_t edge,
                                        float station, std::uint32_t seed);

    // The same for police car `car`: it joins the traffic as a patrol. A
    // patrol is a normal AI car. It follows every rule, it leaves as AI cars
    // do, and every check holds for it. It gives false, and changes nothing,
    // if `car` has no police slot or is in the world already, or if the edge
    // has no lane path to follow.
    bool startPatrol(PhysicsWorld& physics, Cars& cars, std::size_t car, std::size_t edge,
                     float station, std::uint32_t seed);

    // One try to put police car `car` on the streets as a patrol, as a new AI
    // car appears: at a random free lane spot in the spawn ring around `view`,
    // so out of view, with every test of a new AI car. It gives true if the
    // car is there now. The random numbers come from `random`. So the traffic's
    // own AI cars still draw the same numbers.
    bool addPatrol(PhysicsWorld& physics, Cars& cars, std::size_t car, SpawnView view,
                   const TrafficSurroundings& around, const SolidTest& touchesSolid,
                   Mulberry32& random);

    // Lets go of police car `car`, at any moment. It stays in the world, as
    // it is, but the traffic does not drive it any more: it loses its agent,
    // its detour, its turn at a junction, and its touches. Then somebody else
    // drives it (see TrafficSurroundings::chasers), or nobody does. It does
    // nothing for any other car. Call it between two steps. A crash of the
    // last step still counts: the car was a patrol then.
    void release(std::size_t car);

    // The junction zones (junctions.hpp).
    [[nodiscard]] const JunctionZones& zones() const { return zones_; }

    // Each pair of AI cars that crashed in the last step: their boxes touch
    // (kTrafficTouchMargin), neither is stranded, and no crash excuse covers
    // either of them or their touch (kCrashExcuseSteps). Each pair is (lower
    // index, higher index), in order. A patrol counts as an AI car. A
    // released police car does not (see release()).
    [[nodiscard]] std::span<const std::pair<std::size_t, std::size_t>> crashes() const {
        return crashes_;
    }
    // How many steps ended with two AI cars touching, excused or not.
    [[nodiscard]] std::uint64_t contactSteps() const { return contactSteps_; }
    // How many times the junction watchdog let a car in (junctions.hpp).
    [[nodiscard]] std::uint64_t junctionTimeouts() const { return junctionTimeouts_; }

    // --- Questions about car `car`, an index into Cars ---
    // Each one is false for a car that is not an AI car on the streets now.

    // True if an agent drives the car. For a police car: it is a patrol.
    [[nodiscard]] bool drives(std::size_t car) const;
    // True if the car's agent gave up (see TrafficAgent::stranded).
    [[nodiscard]] bool stranded(std::size_t car) const;
    // True if the car drives a detour now, or backs up to start one.
    [[nodiscard]] bool onDetour(std::size_t car) const;
    // True if the car waited in a knot in the last step (see kKnotWaitSteps).
    [[nodiscard]] bool inKnot(std::size_t car) const;
    // True if the car gives way in a knot now: it backs up, or waits.
    [[nodiscard]] bool yielding(std::size_t car) const;
    // True if the car is not stranded, is more than kMaxLaneError off its
    // lane, and no touch excuses it (see kMaxLaneError).
    [[nodiscard]] bool leftLane(std::size_t car) const;
    // True if the car is active and farther than the despawn distance plus
    // kTrafficDespawnSlack from the center of the last spawn pass.
    [[nodiscard]] bool pastDespawn(const Cars& cars, std::size_t car) const;

private:
    // A detour that a car takes (detour.hpp).
    struct Detour {
        // Car-sized boxes along the moved path, a meter apart, from where
        // the car starts to where it is back on its lane. Other AI cars stop
        // short of them (see nearestAhead()). A box drops out once the car
        // is past it. A box that reaches into one of `zones` is not here.
        std::vector<TurnedBox> region;
        GrowingBox bounds; // around the region, for a quick first test
        // While the car first backs up: the moved path it drives after
        // that, the station on it where the detour ends, and the station
        // where the car's center must be when it starts. Once the car
        // drives the moved path, `path` is empty.
        std::vector<PathPoint> path;
        float end = 0.0F;
        float backTo = 0.0F;
        // The zones of the car's group that its way runs into (#246). The
        // car takes its turn there for the whole detour: it starts only
        // once the junction rules let it in (see kDetourTurnLine).
        std::vector<std::size_t> zones;
        // While the car waits for that turn: its agent as it was before it
        // took the detour's path. A car that gives up the wait goes back to
        // it (see dropWait()).
        std::optional<TrafficAgent> before;
        // How many steps in a row the car has stood on its way, or waited
        // for its turn (see kDetourGiveUpSteps).
        int stoodSteps = 0;
        // Once the car gives the detour up: the station where its center
        // stops backing up (see kDetourGiveUpSteps).
        std::optional<float> retreatTo;

        [[nodiscard]] bool backingUp() const { return !path.empty(); }
    };

    // A car that gives way in a knot (see kKnotWaitSteps).
    struct Yield {
        std::size_t to = 0;  // the car it lets through, an index in Cars
        float backTo = 0.0F; // the station on its path where its center stops
        Vec2 toAt;           // where that car stood when the yield began
        int steps = 0;       // how long the yield has lasted
    };

    // One slot of the pool.
    struct Slot {
        std::size_t car = 0; // the index in Cars
        // True for a police car (addPoliceSlots()). It never changes.
        bool police = false;
        // The AI driver, while the car is on the streets.
        std::optional<TrafficAgent> agent;
        // Steps of driving left until a touch is too long ago to excuse the
        // car for going off its lane (see kMaxLaneError).
        int contactStepsLeft = 0;
        // True while the car is off its lane because of a touch.
        bool offLaneExcused = false;
        // How long the car has stood behind the same obstacle (gap.hpp).
        StandingWait wait;
        // Its pass through the next group of junction zones (junctions.hpp).
        JunctionPass pass;
        // Steps left until a crash is its own fault again (kCrashExcuseSteps).
        int crashExcuseSteps = 0;
        // How many steps in a row the car stood still, up to
        // kDetourWaitSteps.
        int standSteps = 0;
        // Steps left until the car may look for a detour again.
        int detourRetry = 0;
        std::optional<Detour> detour;
        // The car it stood and waited for in the last step, if any: what its
        // gap keeping or its sweep stops it for. An index in Cars.
        std::optional<std::size_t> waitCar;
        // True if, in the last step, it stood behind a still car and found
        // no way around it: it is stuck (see kKnotWaitSteps).
        bool stuck = false;
        // True while it creeps back to its line (see kStartSweepOutside).
        bool creep = false;
        // How many steps in a row it has been in a knot with its waitCar, up
        // to kKnotWaitSteps. Steps left until its knot may be untied again.
        int knotSteps = 0;
        int knotRetry = 0;
        std::optional<Yield> yield;
    };

    // What drive() works out for one car before the junction rules judge it.
    struct CarStep {
        std::vector<float> stations; // the agent's path stations
        // The junction zones on its way (zonesAhead()). The first `group`
        // of them are its group (groupSize()).
        std::vector<ZonePass> zones;
        std::size_t group = 0;
        float toLine = 0.0F; // from the front bumper to the stop line, meters
        float rear = 0.0F;   // the rear bumper, meters along the path
        float speed = 0.0F;  // forward, never below zero
        // What leaves no room on its way through the group (rule 2).
        std::optional<Obstacle> wayBlocker;
        bool held = false;       // the junction rules stop it at its stop line
        bool byWatchdog = false; // a zone let it in only by the watchdog

        [[nodiscard]] std::span<const ZonePass> groupZones() const {
            return std::span(zones).first(group);
        }
        // Where the car leaves its group, meters along its path.
        [[nodiscard]] float groupOut() const { return zones[group - 1].crossing.out; }
    };

    // The lines where cars may appear: the lane of each edge of
    // spawnEdges(). Line k of the sampler is the lane of edge edges[k].
    struct SpawnLines {
        std::vector<std::size_t> edges;
        SpawnSampler sampler;
    };
    [[nodiscard]] static SpawnLines findSpawnLines(const Routes& routes);

    // The graph nodes, filed in grid cells, so a spot only checks the nodes
    // near it. Each cell lists every node within kTrafficNodeClearance of it.
    using NodeCell = std::vector<Vec2>;
    [[nodiscard]] static GridIndex<NodeCell> nodeGrid(std::span<const Vec2> nodes);

    // Removes the cars that are too far away, or stranded and out of view.
    void despawn(PhysicsWorld& physics, Cars& cars, float viewRadius);
    // Adds cars between `inner` and the ring's outer edge, into free slots.
    // It makes `tries` tries, or stops when the pool is full. Each try adds
    // at most one car.
    void spawn(PhysicsWorld& physics, Cars& cars, const TrafficSurroundings& around,
               const SolidTest& touchesSolid, float inner, std::size_t tries);
    // Where a new car may appear: from `inner` to `outer` meters around
    // `center`.
    struct SpawnArea {
        Vec2 center;
        float inner = 0.0F;
        float outer = 0.0F;
    };
    // One try to put a new car with its agent into `slot`, for spawn() and
    // addPatrol(). It gives true if it did.
    bool appear(Slot& slot, PhysicsWorld& physics, Cars& cars, const TrafficSurroundings& around,
                const SolidTest& touchesSolid, const SpawnArea& area, Mulberry32& random);
    // The first free slot for a new traffic car, or nullptr if the pool is
    // full. A police slot is never free here.
    [[nodiscard]] Slot* freeSlot(const Cars& cars);
    // Puts a car on `edge` into `slot`, for startCar() and startPatrol(). It
    // gives false if the edge has no lane path to follow.
    bool startIn(Slot& slot, PhysicsWorld& physics, Cars& cars, std::size_t edge, float station,
                 std::uint32_t seed);
    // Each AI car's agent picks its input for this step.
    void drive(const PhysicsWorld& physics, const Cars& cars, const TrafficSurroundings& around,
               const SolidTest& touchesSolid, std::vector<Cars::Driver>& drivers);
    // Fills in carSteps_[s] for each slot s with an agent that is not
    // stranded, and moves its junction pass on. It grows the path window of
    // a car that is about to ask, until the car sees its whole group.
    void seeJunctions(const PhysicsWorld& physics, const Cars& cars);
    // Fills in the zones on the way of the car in `slot`, its group and its
    // stop line, from the path of its `agent` as it is now. `front` is the
    // car's front bumper, meters along the path. car.rear must be set.
    void seeGroup(const Slot& slot, const TrafficAgent& agent, CarStep& car, float front) const;
    // Judges each zone with the junction rules. It sets CarStep::held, and
    // commits the cars that go. A car goes only if every zone of its group
    // lets it in.
    void judgeJunctions(const PhysicsWorld& physics, const Cars& cars,
                        const TrafficSurroundings& around);
    // Where a car's way runs through its group of zones, in meters along
    // its path: where it enters the first zone and leaves the last one.
    // `rear` is the car's rear bumper.
    struct WayThrough {
        float in = 0.0F;
        float out = 0.0F;
        float rear = 0.0F;
    };
    // The first car or person that leaves no room on the way through the
    // group of zones of the car in `slot`, along `path` (rule 2 in
    // junctions.hpp): its center, and its index for a car. std::nullopt if
    // the way is clear. The way starts at the first zone's edge, or at the
    // car's front bumper once that is past the edge.
    [[nodiscard]] std::optional<Obstacle> wayBlocker(const Slot& slot, const PhysicsWorld& physics,
                                                     const Cars& cars,
                                                     const TrafficSurroundings& around,
                                                     std::span<const PathPoint> path,
                                                     const WayThrough& way);
    // True if the group of `car` holds a zone where cars have no room to
    // pass. False if it has no group.
    [[nodiscard]] bool noPassingIn(const CarStep& car) const;
    // The AI cars ahead of the car in `slot` on its way, up to `limit`
    // meters along its path, the nearest first: their places in slots_.
    [[nodiscard]] std::vector<std::size_t> aheadOnWay(const Slot& slot, const Cars& cars,
                                                      const CarStep& car, float limit) const;
    // The nearest car ahead, if the cars ahead leave no room to wait between
    // the group of the car in `slot` and the next zone (see "Room to wait" in
    // junctions.hpp). std::nullopt if there is room.
    [[nodiscard]] std::optional<Obstacle> queueBlocker(const Slot& slot, const Cars& cars,
                                                       const CarStep& car) const;
    // The first group of zones (groupSize()) of a car on `agent`'s route
    // that drives `path`, with its center `along` meters along it. A detour
    // looks at the group along its moved path. The zones are empty if there
    // is no zone ahead.
    struct GroupAhead {
        std::vector<std::size_t> zones;
        WayThrough way;
    };
    [[nodiscard]] GroupAhead groupAhead(const TrafficAgent& agent, std::span<const PathPoint> path,
                                        float along) const;
    // True if a chase drives car `car` now (TrafficSurroundings::chasers).
    [[nodiscard]] static bool isChaser(const TrafficSurroundings& around, std::size_t car);
    // The chasers that moved in the last step. A car with an agent is never
    // one of them: a patrol hands out no excuses (see kCrashExcuseSteps).
    [[nodiscard]] std::vector<std::size_t> movingChasers(const Cars& cars,
                                                         const TrafficSurroundings& around) const;
    // A car that nobody drives, which the moving player's car or a moving
    // chaser touched in the last kPlayerPushExcuseSteps steps.
    struct PushedCar {
        std::size_t car = 0; // the index in Cars
        int stepsLeft = 0;   // steps until the touch is too long ago
    };
    // Marks each car that nobody drives and that the moving player's car or
    // a moving chaser touches now, and lets the older marks run out (see
    // kPlayerPushExcuseSteps). Call it before noteCrashes(), which reads
    // the marks.
    void notePushes(const PhysicsWorld& physics, const Cars& cars,
                    const TrafficSurroundings& around);
    // A touch between two AI cars that a crash excuse covers (see
    // kCrashExcuseSteps). The cars are indices in Cars, with first < second.
    struct ExcusedTouch {
        std::size_t first = 0;
        std::size_t second = 0;
        int stepsLeft = 0; // steps until the touch is a crash
        // Where the two cars stood when the touch last ran down, or when it
        // began. A slow push moves them away from these spots.
        Vec2 firstAt;
        Vec2 secondAt;
    };
    // Finds the AI cars that touch, spreads the crash excuses, and lists
    // the crashes (see afterStep()).
    void noteCrashes(const PhysicsWorld& physics, const Cars& cars,
                     const TrafficSurroundings& around);
    // Drops the excused touches of car `car`. A car that starts anew on the
    // streets brings none of its old touches along.
    void forgetTouches(std::size_t car);
    // The nearest thing in the corridor ahead of the car in `slot`, which
    // has an agent. `position` and `now` are the car's. On a detour, it
    // leaves out the still cars beside the way (see kDetourSweepGap).
    [[nodiscard]] std::optional<Obstacle>
    nearestAhead(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                 const TrafficSurroundings& around, Vec2 position, const CarMotion& now);

    // --- Detours (detour.hpp) ---

    // True if car `car` stands still for good. It is not the player's car or
    // a chaser, and either nobody drives it and it stands still
    // (abandoned()), or it is a stuck AI car (see kKnotWaitSteps).
    [[nodiscard]] bool stillCar(const PhysicsWorld& physics, const Cars& cars,
                                const TrafficSurroundings& around, std::size_t car) const;
    // True if car `car` stands still, and nobody drives it: a parked car, a
    // car the player left, or a stranded AI car.
    [[nodiscard]] bool abandoned(const PhysicsWorld& physics, const Cars& cars,
                                 const TrafficSurroundings& around, std::size_t car) const;
    // Looks for a way around the still car `still` for the car in `slot`.
    // If it finds a clear one, the car starts on it, and it gives true.
    bool planPass(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                  const TrafficSurroundings& around, const SolidTest& touchesSolid,
                  std::size_t still);
    // The same for a stranded car: a way back onto its lane (planRejoin()).
    // A car that gave up its detour may find none, because the still car is
    // still in its lane. Then it looks for a new way around that car.
    bool planWayBack(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                     const TrafficSurroundings& around, const SolidTest& touchesSolid);
    // A way for a stranded car back onto its lane.
    bool planRejoin(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                    const TrafficSurroundings& around, const SolidTest& touchesSolid);
    // The still cars in the lane of the car in `slot` that it must pass in
    // one go: the one with extent `first` on its path, and every one that
    // stands closer than kDetourMergeGap after another one of them. It gives
    // the extent that covers them all.
    [[nodiscard]] PathExtent passedAtOnce(const Slot& slot, const PhysicsWorld& physics,
                                          const Cars& cars, const TrafficSurroundings& around,
                                          PathExtent first);
    // The detour along `moved` for the car in `slot`, for its center from
    // station `from` to `to`, if its way is clear: no solid, no car or
    // person, no other detour, and no AI car on its way into it. `group` is
    // the car's group along `moved`, for a car at `from`. The way may run
    // into its zones (#246), but into no other zone. Then the car's way
    // through them must have room too (rule 2), and the detour lists them
    // (Detour::zones). Otherwise std::nullopt.
    [[nodiscard]] std::optional<Detour>
    clearDetour(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                const TrafficSurroundings& around, const SolidTest& touchesSolid,
                std::span<const PathPoint> moved, float from, float to, const GroupAhead& group);
    // True if the car in `slot` waits for its turn at the zones of its
    // detour: it has not committed to its group (`car`), and its detour
    // runs into it (see kDetourTurnLine).
    [[nodiscard]] static bool waitsForTurn(const Slot& slot, const CarStep& car);
    // True if the car in `slot` is on a detour, and has left all of the
    // detour's zones: none of them (`car`) is under it, or ahead of it
    // before the detour ends.
    [[nodiscard]] static bool pastDetourZones(const Slot& slot, const CarStep& car);
    // The car in `slot` gives up its wait for a turn: its agent goes back
    // to how it was before the detour, and it drops the detour and its pass.
    static void dropWait(Slot& slot);
    // True if the car in `slot` can back up `distance` meters and still
    // keep kBackUpGap to any car, person or solid behind it. It is static:
    // it needs nothing of the Traffic itself, only what it is given.
    [[nodiscard]] static bool roomBehind(const Slot& slot, const Cars& cars,
                                         const TrafficSurroundings& around,
                                         const SolidTest& touchesSolid, float distance);
    // One step of a car that backs up to the start of its detour.
    DriveInput backUp(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                      const TrafficSurroundings& around, const SolidTest& touchesSolid);
    // The station on its path where the center of the car in `slot` would be
    // after it backed up `distance` meters straight. std::nullopt if it has
    // no room behind it, or would end too far off its path (see
    // kYieldLaneError).
    [[nodiscard]] static std::optional<float> spotBehind(const Slot& slot, const Cars& cars,
                                                         const TrafficSurroundings& around,
                                                         const SolidTest& touchesSolid,
                                                         float distance);
    // One step of a car that gives up its detour (see kDetourGiveUpSteps).
    static DriveInput giveUpDetour(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                                   const TrafficSurroundings& around,
                                   const SolidTest& touchesSolid);
    // A car's sweep (sweptBoxes()) to check: from `position` and `heading`,
    // along `path` for `distance` meters. `along` is near the car's spot
    // on the path. The boxes after the first must keep `gap`. The first box
    // is where the car stands now. It must keep `nowGap`, if there is one.
    struct Sweep {
        std::span<const PathPoint> path;
        Vec2 position;
        float heading = 0.0F;
        float along = 0.0F;
        float distance = 0.0F;
        float gap = 0.0F;
        std::optional<float> nowGap;
        // Without a `nowGap`: leave out the boxes of the first `skip` meters.
        float skip = 0.0F;
        // True if a car that nobody drives and that stands still
        // (abandoned()) does not count. A stuck AI car still counts: it may
        // find a way on later.
        bool skipStill = false;
        // True if only what never moves away counts: solids, and cars that
        // stand still for good (stillCar()).
        bool onlyStill = false;
    };
    // What the sweep comes too close to: another car, the player on foot or
    // a pedestrian. With `touchesSolid`, a box that touches a solid counts
    // as well. std::nullopt if the sweep keeps clear of all of them.
    [[nodiscard]] std::optional<Obstacle>
    sweepBlocker(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                 const TrafficSurroundings& around, const Sweep& sweep,
                 const SolidTest* touchesSolid);
    // True if sweepBlocker() finds something.
    [[nodiscard]] bool sweepTouches(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                                    const TrafficSurroundings& around, const Sweep& sweep,
                                    const SolidTest* touchesSolid) {
        return sweepBlocker(slot, physics, cars, around, sweep, touchesSolid).has_value();
    }

    // True if the car in `slot` fits past everything that stands still on
    // the whole way of a detour: `whole` is its sweep from the start to the
    // end. This sets the sweep's gap and what counts (see
    // kDetourSweepGap).
    [[nodiscard]] bool fitsWholeWay(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                                    const TrafficSurroundings& around,
                                    const SolidTest& touchesSolid, Sweep whole);

    // --- A car off its line, and knots (see kStartSweepOutside) ---

    // True if the front corners of the car in `slot`, which has an agent,
    // stick out of its corridor by more than kStartSweepOutside.
    [[nodiscard]] static bool offLine(const Slot& slot, const Cars& cars);
    // The start check of a car off its line: what its sweep over the next
    // `distance` meters comes too close to, if anything. A car that nobody
    // drives does not count (see abandoned()).
    [[nodiscard]] std::optional<Obstacle>
    startBlocker(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                 const TrafficSurroundings& around, float distance);
    // Counts how long each car has been in a knot, and makes one car of each
    // knot give way (see kKnotWaitSteps).
    void untieKnots(const Cars& cars, const TrafficSurroundings& around,
                    const SolidTest& touchesSolid);
    // Starts a yield for the car in `slot`, which lets the car in `other`
    // through, if backing up frees that car's way. Gives true if it did.
    static bool startYield(Slot& slot, const Slot& other, const Cars& cars,
                           const TrafficSurroundings& around, const SolidTest& touchesSolid);
    // One step of a car that gives way.
    static DriveInput yieldStep(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                                const TrafficSurroundings& around, const SolidTest& touchesSolid);

    // True if `p` is closer than kTrafficNodeClearance to a graph node.
    [[nodiscard]] bool nearNode(Vec2 p) const;
    // True if a moving car (an AI car, a police car or the player's) is closer than
    // kTrafficSpawnCarGap to `p`, or a person is too close (see above).
    [[nodiscard]] bool crowded(const Cars& cars, const TrafficSurroundings& around, Vec2 p) const;

    // The slot of car `car`, or nullptr for a car that is not in the pool.
    [[nodiscard]] const Slot* slotOf(std::size_t car) const;
    [[nodiscard]] Slot* slotOf(std::size_t car);

    Routes routes_;
    JunctionZones zones_;
    SpawnLines spawnLines_;
    GridIndex<NodeCell> nodes_;
    // Every active car, by place, for the gap keeping.
    CarGrid carGrid_;
    // The cars near one corridor. It is kept between calls, so the search
    // does not allocate a new list for every car in every step.
    std::vector<std::size_t> nearbyCars_;
    // In car order: first Cars::trafficCars(), then the police cars (see
    // addPoliceSlots()). slotOf() needs this order.
    std::vector<Slot> slots_;
    // One for each slot. seeJunctions() fills it anew in each step, and
    // judgeJunctions() and drive() read it.
    std::vector<CarStep> carSteps_;
    std::uint64_t step_ = 0; // how many times drive() ran: the clock of rule 4
    std::vector<std::pair<std::size_t, std::size_t>> crashes_;
    // The cars with a push mark (see notePushes()). Few cars have one at a
    // time, so a short list is enough.
    std::vector<PushedCar> pushed_;
    // The touches of the last step that an excuse covers (noteCrashes()).
    // Few cars touch at a time, so a short list is enough.
    std::vector<ExcusedTouch> excusedTouches_;
    std::uint64_t contactSteps_ = 0;
    std::uint64_t junctionTimeouts_ = 0;
    // Picks where cars appear, their colors and their agents' seeds.
    Mulberry32 rng_{kTrafficSeed};
    bool filled_ = false; // true once a step filled the pool (see refill())
    // The center and ring of the last spawn and despawn pass.
    Vec2 spawnCenter_;
    SpawnRing ring_;
};

} // namespace haganav::core
