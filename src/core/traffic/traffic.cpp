#include "core/traffic/traffic.hpp"

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/detour.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/junctions.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// The stop distance of a car with nothing ahead of it: no stop.
constexpr float kNoStop = std::numeric_limits<float>::infinity();

// The grid cell size for the graph nodes, in meters.
constexpr float kNodeCellSize = 32.0F;

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// A car's box, grown by half of kTrafficTouchMargin on every side. Two such
// boxes touch when the cars are at most kTrafficTouchMargin apart.
TurnedBox touchBox(const Cars& cars, std::size_t car) {
    constexpr float kHalfMargin = kTrafficTouchMargin / 2.0F;
    return {cars.position(car),
            {kCarHalfSize.x + kHalfMargin, kCarHalfSize.y + kHalfMargin},
            cars.heading(car)};
}

// True if two cars touched in the last step. Two tests, because each one
// misses a touch that the other one sees (#283):
// - The boxes, where the cars are now. Box2D can solve a fast hit inside one
//   step, and the cars have already parted at its end. In a run, the player's
//   car hit an AI car at 23 m/s, and the step ended with 17 mm between them.
//   The boxes miss that.
// - The push that Box2D gave the two in the step. It has none for a car that
//   was moved into another one after the step (Cars::afterStep()), or for two
//   cars that rest side by side.
bool touchedInLastStep(const PhysicsWorld& physics, const Cars& cars, std::size_t a,
                       std::size_t b) {
    return boxTouchesBox(touchBox(cars, a), touchBox(cars, b)) ||
           physics.pushedInLastStep(cars.body(a), cars.body(b));
}

// How far a car moves in one step at kCarStopSpeed: about 8.3 mm.
constexpr float kStopStepDistance = kCarStopSpeed * static_cast<float>(kSimStepSeconds);

// True if car `car` moved faster than kCarStopSpeed in the last step. The
// speed comes from the distance it moved, as in World::movingPlayerCar().
// A car that hit something may have lost its velocity by the end of the
// step, but it still moved, and pushed, during it. A place that is not a
// finite number gives false, because NaN fails every comparison.
bool movedInLastStep(const Cars& cars, std::size_t car) {
    return distanceBetween(cars.previousPosition(car), cars.position(car)) > kStopStepDistance;
}

// kMaxRejoinDegrees in radians, the unit headingError() works in.
constexpr float kMaxRejoinHeading = kMaxRejoinDegrees * std::numbers::pi_v<float> / 180.0F;

// The direction of a path at `along`, as a heading, measured over this far
// on each side.
constexpr float kPoseReach = 0.5F; // meters

// The heading of the path at `along`: the way a car there faces.
float headingAlong(std::span<const PathPoint> path, float along) {
    const Vec2 way =
        sub(pointAlongPath(path, along + kPoseReach), pointAlongPath(path, along - kPoseReach));
    return std::atan2(way.y, way.x);
}

// Where a new car stands, and the way it faces.
struct Pose {
    Vec2 point;
    float heading = 0.0F;
};

// Where a new AI car starts: the point on its agent's path closest to
// `spot`, facing along the path. It looks near the agent's spot on the
// path, where the agent's first step looks for the car. std::nullopt for a
// path with no direction.
//
// A spawn spot comes from the lane's line (Lane::points). On a straight
// part, the lane path lies right on that line. But the path rounds off each
// sharp corner of the line (see kLaneCornerCut), so near such a corner the
// two part. In #251 a car appeared on the line 1.4 m before a 68 degree
// corner. It stood 0.25 m beside its path, with its nose 27 degrees off.
// It started at rest in a curve tighter than it could turn from there. So
// it swung out 1.5 m and left its lane. On its path, it would have been in
// line with the curve.
std::optional<Pose> startPose(const TrafficAgent& agent, Vec2 spot) {
    const std::optional<PathProjection> here = closestOnPath(
        agent.path, spot, {.from = agent.along - kSearchBehind, .to = agent.along + kSearchAhead});
    if (!here) {
        return std::nullopt;
    }
    return Pose{.point = here->point, .heading = headingAlong(agent.path, here->distance)};
}

// A stranded car tries to steer back onto its lane at once. When something
// stands in the way, it tries to drive on beside its lane for these many
// meters first.
constexpr std::array<float, 3> kRejoinHolds{0.0F, 6.0F, 12.0F};

// A detour's region has a car-sized box every this many meters. Each box
// must also be clear of solids, grown by kDetourSolidMargin: the car never
// follows its path exactly.
constexpr float kDetourRegionStep = 1.0F;  // meters
constexpr float kDetourSolidMargin = 0.2F; // meters

// A detour's box is behind the car once its center is a car's length and
// a little more behind the car's center.
constexpr float kRegionPassed = (2.0F * kCarHalfSize.x) + 0.5F; // meters

// While a car backs up, the next this many meters behind it must stay free.
constexpr float kBackUpLook = 0.3F; // meters

// A car can be knocked several meters along its path. A stranded car looks
// for its spot this far to each side of its last one.
constexpr float kRejoinSearch = 10.0F; // meters

// The pedals of a car that backs up slowly. At rest or rolling back, the
// brake pedal drives the car backward. At kBackUpSpeed it lets go and rolls.
DriveInput backUpInput(Vec2 velocity, float heading) {
    const float backward = -forwardSpeed(velocity, heading);
    return backward < kBackUpSpeed ? DriveInput{.brake = kBackUpPedal} : DriveInput{};
}

// A stranded car drives again. A car that is not stranded stays as it is.
void unstrand(TrafficAgent& agent) {
    agent.stranded = false;
    agent.strandCause = StrandCause::None;
}

// The box of car `car`, as it stands now.
TurnedBox carBox(const Cars& cars, std::size_t car) {
    return {cars.position(car), kCarHalfSize, cars.heading(car)};
}

// Marks an edge that is in no group yet.
constexpr std::size_t kNoGroup = std::numeric_limits<std::size_t>::max();

// The lanes a car on `edge` may drive into next: the usable lane at the end
// of each way on from it (Routes::waysOn()). pickWayOn() picks from the
// same ways. A way skips the one-point lanes it drives through, so no way
// ends on one. So a one-point lane is never in the big group, and no car
// appears on one.
std::vector<std::size_t> nextEdges(const Routes& routes, std::size_t edge) {
    std::vector<std::size_t> next;
    for (const WayOn& way : routes.waysOn(edge)) {
        if (routes.usable(way.to)) {
            next.push_back(way.to);
        }
    }
    return next;
}

} // namespace

std::vector<std::size_t> spawnEdges(const Routes& routes) {
    // Kosaraju's method finds the groups in two walks over the edges. The
    // walks keep their own stack, not a recursive call for each edge. A
    // city has thousands of edges, and so many nested calls could overflow
    // the program's stack.
    const std::size_t count = routes.edges().size();
    std::vector<std::vector<std::size_t>> ahead(count);  // where a car may go next
    std::vector<std::vector<std::size_t>> behind(count); // where it may come from
    for (std::size_t e = 0; e < count; ++e) {
        if (routes.usable(e)) {
            ahead[e] = nextEdges(routes, e);
            for (const std::size_t n : ahead[e]) {
                behind[n].push_back(e);
            }
        }
    }

    // Walk 1: go ahead as deep as possible from each edge. List each edge
    // once the walk has seen everything ahead of it.
    std::vector<std::size_t> done;
    std::vector<bool> seen(count, false);
    // Each entry: an edge, and how many of the edges ahead of it the walk
    // has tried.
    std::vector<std::pair<std::size_t, std::size_t>> stack;
    for (std::size_t start = 0; start < count; ++start) {
        if (seen[start] || !routes.usable(start)) {
            continue;
        }
        seen[start] = true;
        stack.emplace_back(start, 0);
        while (!stack.empty()) {
            const std::size_t e = stack.back().first;
            if (stack.back().second < ahead[e].size()) {
                const std::size_t n = ahead[e][stack.back().second++];
                if (!seen[n]) {
                    seen[n] = true;
                    stack.emplace_back(n, 0);
                }
            } else {
                done.push_back(e);
                stack.pop_back();
            }
        }
    }

    // Walk 2: go backward, from the edge listed last. Everything that walk
    // reaches and no earlier walk took is one group.
    std::vector<std::size_t> group(count, kNoGroup);
    std::size_t groups = 0;
    std::size_t biggest = kNoGroup;
    std::size_t biggestSize = 0;
    std::vector<std::size_t> todo;
    for (auto start = done.rbegin(); start != done.rend(); ++start) {
        if (group[*start] != kNoGroup) {
            continue;
        }
        std::size_t size = 0;
        group[*start] = groups;
        todo.push_back(*start);
        while (!todo.empty()) {
            const std::size_t e = todo.back();
            todo.pop_back();
            ++size;
            for (const std::size_t b : behind[e]) {
                if (group[b] == kNoGroup) {
                    group[b] = groups;
                    todo.push_back(b);
                }
            }
        }
        // Only a bigger group wins, so a tie keeps the one found first.
        if (size > biggestSize) {
            biggest = groups;
            biggestSize = size;
        }
        ++groups;
    }

    std::vector<std::size_t> edges;
    for (std::size_t e = 0; e < count; ++e) {
        if (group[e] == biggest && biggest != kNoGroup) {
            edges.push_back(e);
        }
    }
    return edges;
}

Traffic::SpawnLines Traffic::findSpawnLines(const Routes& routes) {
    // A car may appear only where it can keep driving forever, and come
    // back: on an edge of spawnEdges().
    std::vector<std::size_t> edges = spawnEdges(routes);
    std::vector<std::vector<Vec2>> lines;
    lines.reserve(edges.size());
    for (const std::size_t e : edges) {
        lines.push_back(routes.lanes()[e].points);
    }
    // The sampler copies what it needs, so `lines` may go away after this.
    return {std::move(edges), SpawnSampler(lines)};
}

GridIndex<Traffic::NodeCell> Traffic::nodeGrid(std::span<const Vec2> nodes) {
    // The grid covers every spot within the clearance of a node. A spot
    // outside it is far from every node.
    GrowingBox bounds = boxOf(nodes);
    if (bounds.isEmpty()) {
        bounds = GrowingBox{Vec2{}, Vec2{}}; // a map with no nodes
    }
    GridIndex<NodeCell> grid(bounds.grown(kTrafficNodeClearance), kNodeCellSize);
    for (const Vec2 node : nodes) {
        // Each node goes into every cell within the clearance of it. Then a
        // spot only needs to look in its own cell.
        grid.forCells(GrowingBox{node, node}.grown(kTrafficNodeClearance),
                      [node](NodeCell& cell) { cell.push_back(node); });
    }
    return grid;
}

Traffic::Traffic(const CityMap& map, std::span<const ParkedCar> parked,
                 std::span<const std::size_t> pool, SolidTest touchesSolid)
    : routes_(map, buildLanes(map, parked, kCarHalfSize), std::move(touchesSolid)),
      zones_(map, routes_), spawnLines_(findSpawnLines(routes_)), nodes_(nodeGrid(map.graph.nodes)),
      carGrid_(GrowingBox{map.city.boundsMin, map.city.boundsMax}) {
    slots_.reserve(pool.size());
    for (const std::size_t car : pool) {
        slots_.push_back(Slot{.car = car});
    }
    carSteps_.resize(slots_.size());
}

void Traffic::addPoliceSlots(std::span<const std::size_t> cars) {
    for (const std::size_t car : cars) {
        // slotOf() searches the slots by car index, so they must stay sorted.
        if (slots_.empty() || slots_.back().car < car) {
            slots_.push_back(Slot{.car = car, .police = true});
        }
    }
    carSteps_.resize(slots_.size()); // one for each slot
}

void Traffic::beforeStep(PhysicsWorld& physics, Cars& cars, SpawnView view,
                         const TrafficSurroundings& around, const SolidTest& touchesSolid,
                         std::vector<Cars::Driver>& drivers) {
    spawnCenter_ = view.center;
    ring_ = trafficRing(view.cameraDistance);
    despawn(physics, cars, viewRadius(view.cameraDistance));
    if (filled_) {
        spawn(physics, cars, around, touchesSolid, ring_.inner, 1);
    } else {
        // The first step: fill the whole pool, from close by. Nothing has
        // been drawn yet, so nobody sees the cars appear. The step after
        // refill() does the same.
        spawn(physics, cars, around, touchesSolid, kTrafficFirstFillInner, kTrafficFirstFillTries);
        filled_ = true;
    }
    drive(physics, cars, around, touchesSolid, drivers);
}

void Traffic::afterStep(const PhysicsWorld& physics, const Cars& cars,
                        const TrafficSurroundings& around) {
    for (Slot& slot : slots_) {
        if (!slot.agent) {
            continue;
        }
        // A car that stands keeps its memory (see kMaxLaneError).
        const bool moving = lengthOf(cars.velocity(physics, slot.car)) > kCarStopSpeed;
        if (physics.touchesAnything(cars.body(slot.car))) {
            slot.contactStepsLeft = kTrafficContactMemorySteps;
        } else if (slot.contactStepsLeft > 0 && moving) {
            --slot.contactStepsLeft;
        }
        // Written as "not within" on purpose: a NaN error counts as off.
        const bool offLane = !(std::abs(slot.agent->lateralError) <= kMaxLaneError);
        if (!offLane) {
            slot.offLaneExcused = false; // back on its lane: the excuse is used up
        } else if (slot.contactStepsLeft > 0) {
            slot.offLaneExcused = true;
        }
    }
    notePushes(physics, cars, around);
    noteCrashes(physics, cars, around);
}

void Traffic::despawn(PhysicsWorld& physics, Cars& cars, float viewRadius) {
    for (Slot& slot : slots_) {
        if (!cars.active(slot.car)) {
            // Off, perhaps by World::deactivateCar(): it has no driver now.
            slot.agent.reset();
            slot.detour.reset();
            slot.yield.reset();
            continue;
        }
        if (slot.police && !slot.agent) {
            continue; // not a patrol: somebody else decides when it leaves
        }
        const Vec2 at = cars.position(slot.car);
        // shouldDespawn() also says yes to a place that is not finite.
        const bool tooFar = shouldDespawn(at, spawnCenter_, ring_);
        const bool stuck = slot.agent && (slot.agent->stranded || isBlocked(slot.wait));
        const bool stuckOutOfView =
            stuck && distanceBetween(at, spawnCenter_) > viewRadius + kStrandedViewMargin;
        if (tooFar || stuckOutOfView) {
            cars.deactivate(physics, slot.car);
            slot.agent.reset();
            slot.detour.reset();
            slot.yield.reset();
        }
    }
}

void Traffic::spawn(PhysicsWorld& physics, Cars& cars, const TrafficSurroundings& around,
                    const SolidTest& touchesSolid, float inner, std::size_t tries) {
    // A try counts even when it finds no spot. So a step with no free lane
    // nearby never spends more than `tries` searches.
    for (std::size_t attempt = 0; attempt < tries; ++attempt) {
        Slot* const free = freeSlot(cars);
        if (free == nullptr) {
            return; // the pool is full
        }
        appear(*free, physics, cars, around, touchesSolid,
               {.center = spawnCenter_, .inner = inner, .outer = ring_.outer}, rng_);
    }
}

bool Traffic::appear(Slot& slot, PhysicsWorld& physics, Cars& cars,
                     const TrafficSurroundings& around, const SolidTest& touchesSolid,
                     const SpawnArea& area, Mulberry32& random) {
    // A new car never appears in a junction zone, or so near one that its
    // front is past its stop line: it would stand in the way of the cars
    // that take their turn there.
    const auto isBlocked = [this, &cars, &around](Vec2 p) {
        return nearNode(p) || zones_.contains(p, kStopLineGap + kCarHalfSize.x) ||
               crowded(cars, around, p);
    };
    const std::optional<SpawnSpot> spot =
        spawnLines_.sampler.pick(area.center, area.inner, area.outer, random, isBlocked);
    if (!spot) {
        return false;
    }
    // Who the new car is. Each one gets its own seed, so its route does
    // not depend on any other car's.
    const std::uint32_t look = random.nextU32();
    const std::uint32_t seed = random.nextU32();
    const std::size_t edge = spawnLines_.edges[spot->line];
    TrafficAgent agent = startAgent(routes_, edge, spot->station, seed);
    // The car stands on its path, facing along it (see startPose()). A
    // spawn edge is usable, so it always has a lane path. The test for a
    // stranded agent is only a guard. The spot's own tests ran before
    // the car moved onto its path, so they run again where it stands.
    const std::optional<Pose> pose = agent.stranded ? std::nullopt : startPose(agent, spot->point);
    if (!pose || isBlocked(pose->point)) {
        return false;
    }
    // Its whole box must be clear of the solids and of every car, parked
    // ones too.
    const TurnedBox box{pose->point, kCarHalfSize, pose->heading};
    const TurnedBox roomy{
        pose->point,
        {kCarHalfSize.x + kTrafficSpawnBoxMargin.x, kCarHalfSize.y + kTrafficSpawnBoxMargin.y},
        pose->heading};
    // activate() says no to a place that is not finite.
    if (touchesSolid(box) || cars.touchesBox(roomy) ||
        !cars.activate(physics, slot.car, pose->point, pose->heading, look)) {
        return false;
    }
    // A fresh slot: everything else goes back to its start value.
    slot = Slot{.car = slot.car, .police = slot.police, .agent = std::move(agent)};
    forgetTouches(slot.car);
    return true;
}

bool Traffic::addPatrol(PhysicsWorld& physics, Cars& cars, std::size_t car, SpawnView view,
                        const TrafficSurroundings& around, const SolidTest& touchesSolid,
                        Mulberry32& random) {
    Slot* const slot = slotOf(car);
    if (slot == nullptr || !slot->police || cars.active(car)) {
        return false;
    }
    const SpawnRing ring = trafficRing(view.cameraDistance);
    return appear(*slot, physics, cars, around, touchesSolid,
                  {.center = view.center, .inner = ring.inner, .outer = ring.outer}, random);
}

Traffic::Slot* Traffic::freeSlot(const Cars& cars) {
    const auto free = std::ranges::find_if(
        slots_, [&cars](const Slot& s) { return !s.police && !cars.active(s.car); });
    return free != slots_.end() ? &*free : nullptr;
}

void Traffic::drive(const PhysicsWorld& physics, const Cars& cars,
                    const TrafficSurroundings& around, const SolidTest& touchesSolid,
                    std::vector<Cars::Driver>& drivers) {
    // Cars moved in the last step, and some appeared or left just now.
    carGrid_.update(cars);
    ++step_;
    // First every car looks at its next junction, and then the rules judge
    // each junction as a whole. A car may only go when no other car that
    // drives across its way goes too, so the rules need all of them at once.
    seeJunctions(physics, cars);
    judgeJunctions(physics, cars, around);
    // In a knot that has lasted long enough, one car gives way.
    untieKnots(cars, around, touchesSolid);
    // Which cars are stuck in this step. stillCar() reads the values of the
    // last step until the loop is over, so the order of the slots does not
    // matter.
    std::vector<bool> stuckNow(slots_.size(), false);
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        Slot& slot = slots_[s];
        // Only a car that stands and waits sets it again below.
        slot.waitCar.reset();
        if (!slot.agent) {
            continue;
        }
        const CarStep& car = carSteps_[s];
        // The agent sees the car as its body is now, before the step.
        const CarMotion now{.velocity = cars.velocity(physics, slot.car),
                            .heading = cars.heading(slot.car),
                            .turnRate = physics.angularVelocity(cars.body(slot.car))};
        const Vec2 position = cars.position(slot.car);
        const bool standing = lengthOf(now.velocity) <= kCarStopSpeed;
        slot.standSteps = standing ? std::min(slot.standSteps + 1, kDetourWaitSteps) : 0;
        slot.detourRetry = std::max(slot.detourRetry - 1, 0);
        // A car that gives way in a knot backs up, then waits.
        if (slot.yield) {
            drivers.push_back(
                {.car = slot.car, .input = yieldStep(slot, physics, cars, around, touchesSolid)});
            continue;
        }
        // A car that backs up to the start of its detour drives backward.
        // Its agent takes over again once it is there.
        if (slot.detour && slot.detour->backingUp()) {
            drivers.push_back(
                {.car = slot.car, .input = backUp(slot, physics, cars, around, touchesSolid)});
            continue;
        }
        // A car that waits for its turn at the zones of its detour (see
        // kDetourTurnLine). Once it has committed, the turn is its own, and
        // it drives the detour. It gives the detour up if its way through
        // the zones fills up first (rule 2), or if the zones are no longer
        // its group. It also gives up after it waited too long (see
        // kDetourGiveUpSteps). Then it waits a moment, and looks for a new way.
        // A car that stood right at the far edge of the zones may turn out
        // to be past them already: the moved path has slightly other
        // stations. Then it has no turn to wait for, and it drives too.
        // Giving up would only lead to the same detour again, for good.
        if (slot.detour && slot.detour->before) {
            if (isCommitted(slot.pass) || pastDetourZones(slot, car)) {
                slot.detour->before.reset();
                slot.detour->stoodSteps = 0;
            } else if (!waitsForTurn(slot, car) || (car.held && car.wayBlocker) ||
                       ++slot.detour->stoodSteps >= kDetourGiveUpSteps) {
                dropWait(slot);
                drivers.push_back({.car = slot.car, .input = kHoldStop});
                continue;
            }
        }
        // A car that has stood on its detour for too long gives it up (see
        // kDetourGiveUpSteps). A car that still waits for its turn is not on
        // its way yet.
        if (slot.detour && !slot.detour->before) {
            Detour& detour = *slot.detour;
            detour.stoodSteps = standing ? detour.stoodSteps + 1 : 0;
            if (detour.retreatTo || detour.stoodSteps >= kDetourGiveUpSteps) {
                drivers.push_back(
                    {.car = slot.car,
                     .input = giveUpDetour(slot, physics, cars, around, touchesSolid)});
                continue;
            }
        }
        // A car that stood still off its line creeps back to it (see
        // kStartSweepOutside). On a detour, the detour's own rules hold.
        const bool off = !slot.detour && !slot.agent->stranded && offLine(slot, cars);
        if (!off) {
            slot.creep = false;
        } else if (standing) {
            slot.creep = true;
        }
        const std::optional<Obstacle> ahead =
            nearestAhead(slot, physics, cars, around, position, now);
        // The car ahead, if it stands still for good (detour.hpp).
        std::optional<std::size_t> stillAhead;
        if (ahead && ahead->car && stillCar(physics, cars, around, *ahead->car)) {
            stillAhead = ahead->car;
        }
        const float gap = ahead ? ahead->gap : kNoStop;
        // The car must always be able to stop kStandstillGap short of the
        // obstacle, or kDetourStandoff short of a still car. A gap shorter
        // than that gives a stop distance below zero: the driver then stops
        // as fast as it can, with the brake fully down until the car stands
        // (drivePath()).
        float stopDistance = gap - (stillAhead ? kDetourStandoff : kStandstillGap);
        if (car.held) {
            stopDistance = std::min(stopDistance, car.toLine); // stop at the stop line
        }
        // A slow car off its line that may drive on checks its own sweep
        // first, and so does a car that creeps (see kStartSweepOutside).
        std::optional<Obstacle> sweptInto;
        if (off && stopDistance > 0.0F && (slot.creep || lengthOf(now.velocity) <= kDetourSpeed)) {
            sweptInto = startBlocker(slot, physics, cars, around,
                                     std::min(stopDistance, kDetourStartSweep));
        }
        // A car held at a junction because its way is full waits behind
        // what fills it. If that never moves, the car counts as blocked. So
        // does a car that its sweep holds.
        const bool heldByWay = car.held && car.wayBlocker.has_value();
        std::optional<Obstacle> waitFor = ahead;
        if (sweptInto) {
            waitFor = sweptInto;
        } else if (heldByWay) {
            waitFor = Obstacle{.gap = 0.0F, .center = car.wayBlocker->center};
        }
        noteWait(slot.wait, standing, waitFor);
        // The car it waits for, as noteWait() counts a wait. A car stops
        // farther back from a still car (see kDetourStandoff).
        const bool behindStill = !sweptInto && !heldByWay && stillAhead.has_value();
        if (standing && waitFor &&
            waitFor->gap <= (behindStill ? kDetourStandoff + kWaitGap : kWaitGap)) {
            slot.waitCar = waitFor->car;
        }
        // After a short wait, a stranded car looks for a way back onto its
        // lane, and a car behind a still car for a way around it. One that
        // finds a way starts on it in the next step. The junction rules may
        // hold the car (#246). Its way around then runs into the zone, so it
        // waits for its turn there first (see kDetourTurnLine). A car that
        // rule 2 holds at its stop line, because a still car stands on its
        // way out, looks for a way around that car.
        std::optional<std::size_t> still;
        if (stillAhead && gap <= kDetourStandoff + kWaitGap) {
            still = stillAhead;
        } else if (heldByWay && car.wayBlocker->car &&
                   stillCar(physics, cars, around, *car.wayBlocker->car)) {
            still = car.wayBlocker->car;
        }
        if (!slot.detour && slot.detourRetry == 0 && slot.standSteps >= kDetourWaitSteps) {
            const bool stranded = slot.agent->stranded;
            if (stranded || still) {
                const bool started =
                    stranded ? planWayBack(slot, physics, cars, around, touchesSolid)
                             : planPass(slot, physics, cars, around, touchesSolid, *still);
                if (started) {
                    slot.waitCar.reset(); // it drives on now
                    drivers.push_back({.car = slot.car, .input = kHoldStop});
                    continue;
                }
                slot.detourRetry = kDetourRetrySteps;
            }
        }
        // After a try that found no way around the still car, it waits
        // kDetourRetrySteps before the next one.
        stuckNow[s] = standing && stillAhead && gap <= kDetourStandoff + kWaitGap && !slot.detour &&
                      slot.detourRetry > 0;
        if (sweptInto) {
            drivers.push_back({.car = slot.car, .input = kHoldStop});
            continue;
        }
        // On a detour, the car looks at where its body will be in the next
        // few meters. Its corners may swing wide of its path. If they would
        // touch someone, it waits.
        if (slot.detour && slot.agent->detourEnd &&
            sweepTouches(slot, physics, cars, around,
                         {.path = slot.agent->path,
                          .position = position,
                          .heading = now.heading,
                          .along = slot.agent->along,
                          .distance = kDetourHoldSweep,
                          .gap = kDetourSweepGap},
                         nullptr)) {
            drivers.push_back({.car = slot.car, .input = kHoldStop});
            continue;
        }
        DriveInput input = stepAgent(*slot.agent, routes_, now, position, stopDistance);
        if (slot.creep && forwardSpeed(now.velocity, now.heading) >= kDetourSpeed) {
            input.throttle = 0.0F; // it creeps: no faster than kDetourSpeed
        }
        if (slot.detour && slot.agent->detourEnd) {
            // Other cars may use the part of the way that the car is past.
            const Vec2 forward{std::cos(now.heading), std::sin(now.heading)};
            std::erase_if(slot.detour->region, [&](const TurnedBox& box) {
                return dot(sub(box.center, position), forward) < -kRegionPassed;
            });
        } else {
            slot.detour.reset(); // back on its lane, or stranded on the way
        }
        drivers.push_back({.car = slot.car, .input = input});
    }
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        slots_[s].stuck = stuckNow[s];
    }
}

void Traffic::seeJunctions(const PhysicsWorld& physics, const Cars& cars) {
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        Slot& slot = slots_[s];
        CarStep& car = carSteps_[s];
        car.zones.clear();
        car.group = 0;
        car.wayBlocker.reset();
        car.held = false;
        car.byWatchdog = false;
        if (!slot.agent || slot.agent->stranded) {
            slot.pass = {};
            continue;
        }
        TrafficAgent& agent = *slot.agent;
        car.speed =
            std::max(forwardSpeed(cars.velocity(physics, slot.car), cars.heading(slot.car)), 0.0F);
        // The car's spot on its path, found near its last spot, as the agent
        // and the gap keeping find it.
        const std::optional<PathProjection> spot =
            closestOnPath(agent.path, cars.position(slot.car),
                          {.from = agent.along - kSearchBehind, .to = agent.along + kSearchAhead});
        if (!spot || !std::isfinite(car.speed)) {
            slot.pass = {}; // the agent strands this car in this step
            continue;
        }
        const float front = spot->distance + kCarHalfSize.x;
        car.rear = spot->distance - kCarHalfSize.x;
        seeGroup(slot, agent, car, front);
        // A car that is about to ask must see its whole group. Otherwise it
        // would commit to the front part of it, and the rest would join
        // later, with no check by the rules. A car can leave one group and
        // commit to the next one in the same step, so this does not skip a
        // committed car. The path grows in whole lanes, so one or two more
        // lanes are nearly always enough.
        while (car.group > 0 && asksAt(car.toLine, car.speed) &&
               !groupEnds(car.zones, pathLength(agent.path))) {
            const float ahead = pathLength(agent.path) - agent.along;
            if (agent.pathEnds || ahead >= kMaxGroupAhead) {
                break;
            }
            growWindow(agent, routes_, ahead + kChainRoom);
            seeGroup(slot, agent, car, front);
        }
        // Then it looks for the next zone, as far as the cars ahead of it
        // could fill the road (see queueBlocker()).
        while (noPassingIn(car) && car.group == car.zones.size() && asksAt(car.toLine, car.speed)) {
            const float end = pathLength(agent.path);
            const float ahead = end - agent.along;
            if (end - car.groupOut() >= roomToWait(aheadOnWay(slot, cars, car, end).size()) ||
                agent.pathEnds || ahead >= kMaxGroupAhead) {
                break;
            }
            growWindow(agent, routes_, ahead + kQueueSpace);
            seeGroup(slot, agent, car, front);
        }
        notePass(slot.pass,
                 PassView{.group = car.groupZones(), .toLine = car.toLine, .speed = car.speed},
                 step_);
    }
}

void Traffic::seeGroup(const Slot& slot, const TrafficAgent& agent, CarStep& car,
                       float front) const {
    car.stations = pathStations(agent.path);
    car.zones = zonesAhead(zones_, routes_, agent, car.stations, car.rear);
    car.group = groupSize(car.zones);
    car.toLine = car.group > 0 ? car.zones.front().crossing.in - kStopLineGap - front : 0.0F;
    // A car that waits for its turn to drive a detour into its group
    // stands where it is. Its stop line is right there (#246).
    if (waitsForTurn(slot, car)) {
        car.toLine = std::min(car.toLine, kDetourTurnLine);
    }
}

void Traffic::judgeJunctions(const PhysicsWorld& physics, const Cars& cars,
                             const TrafficSurroundings& around) {
    // 1. Each car at each zone of its group, sorted by zone, then by slot.
    // So each zone is one run in the list, and the order never changes from
    // run to run.
    struct AtZone {
        std::size_t zone = 0;
        std::size_t slot = 0;
        std::size_t place = 0; // the zone's place in the car's group
        auto operator<=>(const AtZone&) const = default;
    };
    std::vector<AtZone> atZones;
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        CarStep& car = carSteps_[s];
        if (car.group == 0) {
            continue;
        }
        const JunctionPass& pass = slots_[s].pass;
        if (pass.asking && !isCommitted(pass)) {
            car.wayBlocker = wayBlocker(
                slots_[s], physics, cars, around, slots_[s].agent->path,
                {.in = car.zones.front().crossing.in, .out = car.groupOut(), .rear = car.rear});
            if (!car.wayBlocker) {
                car.wayBlocker = queueBlocker(slots_[s], cars, car);
            }
        }
        for (std::size_t g = 0; g < car.group; ++g) {
            atZones.push_back({.zone = car.zones[g].zone, .slot = s, .place = g});
        }
    }
    std::ranges::sort(atZones);

    // 2. What each zone's rules see of each car there.
    std::vector<ZoneCar> zoneCars;
    zoneCars.reserve(atZones.size());
    for (const AtZone& at : atZones) {
        const Slot& slot = slots_[at.slot];
        const CarStep& car = carSteps_[at.slot];
        const ZonePass& zonePass = car.zones[at.place];
        const ZoneCrossing& crossing = zonePass.crossing;
        const JunctionPass& pass = slot.pass;
        // The track starts half a car before the zone's edge, or at the
        // rear bumper once that is farther on.
        const float trackFrom = std::max(crossing.in - kCarHalfSize.x, car.rear);
        const float trackTo = crossing.out + kCarHalfSize.x;
        const int topRank = zones_.zones()[at.zone].topRank;
        // From the front bumper to this zone's own line, along the path. It
        // cannot come from `toLine`: the stop line of a car that waits for
        // its turn to start a detour is right there (kDetourTurnLine), but
        // the car may still be 20 m from the zone.
        const float front = car.rear + (2.0F * kCarHalfSize.x);
        const float toZoneLine = crossing.in - kStopLineGap - front;
        const float heading = cars.heading(slot.car);
        const Vec2 halfCar = scaled(Vec2{std::cos(heading), std::sin(heading)}, kCarHalfSize.x);
        zoneCars.push_back(
            {.car = slot.car,
             .fromEdge = zonePass.fromEdge,
             .track = pathStretch(slot.agent->path, car.stations, trackFrom, trackTo),
             .toLine = car.toLine,
             .secondsToZone =
                 secondsAlongPath(slot.agent->path, car.stations,
                                  {.from = front, .to = front + toZoneLine}, car.speed),
             .speed = car.speed,
             .minor = zonePass.fromEdge && zones_.rankOf(*zonePass.fromEdge) < topRank,
             .asking = pass.asking,
             .committed = isCommitted(pass),
             .near = at.place == 0 || zones_.zones()[at.zone].noPassing() ||
                     nearZone(toZoneLine, car.speed),
             // As of the last step. See "Queues" in junctions.hpp.
             .waitsFor = slot.waitCar,
             .rear = sub(cars.position(slot.car), halfCar),
             .front = add(cars.position(slot.car), halfCar),
             .ahead = pathStretch(slot.agent->path, car.stations, front, trackTo),
             .later = car.groupZones().subspan(at.place + 1),
             .inside = car.rear >= trackFrom,
             .askedAt = pass.askedAt,
             .stoodAtLine = pass.stoodAtLine,
             .waited = pass.asking ? static_cast<int>(std::min<std::uint64_t>(
                                         step_ - pass.askedAt, kJunctionWatchdogSteps))
                                   : 0,
             .wayClear = !car.wayBlocker,
             .detour = slot.detour.has_value()});
    }

    // 3. Judge every zone. A car goes only if every zone of its group lets
    // it in. So one zone that holds it is enough to hold it.
    for (std::size_t first = 0; first < atZones.size();) {
        std::size_t next = first;
        while (next < atZones.size() && atZones[next].zone == atZones[first].zone) {
            ++next;
        }
        const std::vector<ZoneVerdict> verdicts =
            judgeZone(std::span(zoneCars).subspan(first, next - first));
        for (std::size_t k = 0; k < verdicts.size(); ++k) {
            CarStep& car = carSteps_[atZones[first + k].slot];
            car.held = car.held || !verdicts[k].mayEnter;
            car.byWatchdog = car.byWatchdog || verdicts[k].byWatchdog;
        }
        first = next;
    }

    // 4. The cars that go and can no longer stop commit.
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        const CarStep& car = carSteps_[s];
        if (car.group > 0 && takeVerdict(slots_[s].pass, car.groupZones(), !car.held,
                                         car.byWatchdog, car.toLine, car.speed)) {
            ++junctionTimeouts_;
        }
    }
}

std::optional<Obstacle> Traffic::wayBlocker(const Slot& slot, const PhysicsWorld& physics,
                                            const Cars& cars, const TrafficSurroundings& around,
                                            std::span<const PathPoint> path,
                                            const WayThrough& way) {
    // A corridor as if the car stood with its front bumper at the first
    // zone's edge. It reaches kExitRoom past the group's far edge.
    //
    // A push can shove a car past that edge, into the zone (#265). Then the
    // corridor starts at the car's own front bumper instead. The car only
    // drives forward, so nothing behind its front bumper is in its way.
    // Without this, the corridor would reach back over the car's own body,
    // and past its rear bumper. A car that waits close behind it, for this
    // very car, would fill its way. Each car would wait for the other one,
    // for good.
    const float carFront = way.rear + (2.0F * kCarHalfSize.x); // meters along the path
    const float from = std::max(way.in, carFront);
    const float center = from - kCarHalfSize.x;
    // A car already kExitRoom past the group has no way left ahead of it.
    // The look-ahead is then 0 or less, so the corridor is empty, and the
    // way is clear.
    const GapCorridor corridor(path, pointAlongPath(path, center), {.from = center, .to = center},
                               (way.out - from) + kExitRoom);
    if (corridor.empty()) {
        return std::nullopt;
    }
    // Anyone on foot who stays on the way: they are on it now, and they
    // will still be on it in a moment (see personLater()). The player in a
    // car is that car.
    const auto stays = [&corridor](const TrafficPerson& person) {
        return corridor.gapTo(person.position, person.radius) &&
               corridor.gapTo(personLater(person.position, person.velocity), person.radius);
    };
    if (!around.playerCar && stays(around.player)) {
        return Obstacle{.center = around.player.position};
    }
    for (const TrafficPerson& person : around.pedestrians) {
        if (stays(person)) {
            return Obstacle{.center = person.position};
        }
    }
    // A car that stands or crawls on the way.
    nearbyCars_.clear();
    carGrid_.carsNear(corridor.bounds().grown(kGapCorridorHalfWidth + lengthOf(kCarHalfSize)),
                      nearbyCars_);
    for (const std::size_t i : nearbyCars_) {
        if (i == slot.car || cars.speed(physics, i) >= kExitCrawlSpeed) {
            continue;
        }
        const Vec2 at = cars.position(i);
        if (const std::optional<float> gap =
                corridor.gapTo(TurnedBox{at, kCarHalfSize, cars.heading(i)})) {
            return Obstacle{.gap = *gap, .center = at, .car = i};
        }
    }
    // Another car's detour (detour.hpp) that runs over the way.
    const GrowingBox reach =
        corridor.bounds().grown(kGapCorridorHalfWidth + lengthOf(kCarHalfSize));
    for (const Slot& other : slots_) {
        if (&other == &slot || !other.detour || !other.detour->bounds.overlaps(reach)) {
            continue;
        }
        for (const TurnedBox& box : other.detour->region) {
            if (corridor.gapTo(box)) {
                return Obstacle{.center = box.center};
            }
        }
    }
    return std::nullopt;
}

bool Traffic::noPassingIn(const CarStep& car) const {
    return std::ranges::any_of(car.groupZones(), [this](const ZonePass& pass) {
        return zones_.zones()[pass.zone].noPassing();
    });
}

std::vector<std::size_t> Traffic::aheadOnWay(const Slot& slot, const Cars& cars, const CarStep& car,
                                             float limit) const {
    if (!slot.agent) {
        return {}; // no path, so nothing is ahead on it
    }
    // A car may drive a detour or creep back to its line. So it counts from
    // farther to the side than a car on its line needs, but only if it goes
    // the same way: the oncoming lane can lie closer than that.
    constexpr float kSideReach = 3.0F;     // meters
    constexpr float kSameWayCosine = 0.5F; // less than 60 degrees apart
    const std::span<const PathPoint> path = slot.agent->path;
    const PathRange range{.from = car.rear + (2.0F * kCarHalfSize.x), .to = limit};
    std::vector<std::pair<float, std::size_t>> found; // meters along the path, slot
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        const Slot& other = slots_[s];
        if (&other == &slot || !other.agent) {
            continue;
        }
        const std::optional<PathProjection> spot =
            closestOnPath(path, cars.position(other.car), range);
        if (!spot || spot->distance <= range.from || spot->distance >= range.to ||
            std::abs(spot->lateralError) > kSideReach) {
            continue;
        }
        const Vec2 way = sub(pointAlongPath(path, spot->distance + 0.5F),
                             pointAlongPath(path, spot->distance - 0.5F));
        const float heading = cars.heading(other.car);
        if (dot(way, {std::cos(heading), std::sin(heading)}) >= kSameWayCosine * lengthOf(way)) {
            found.emplace_back(spot->distance, s);
        }
    }
    std::ranges::sort(found);
    std::vector<std::size_t> slots;
    slots.reserve(found.size());
    for (const auto& [along, s] : found) {
        slots.push_back(s);
    }
    return slots;
}

std::optional<Obstacle> Traffic::queueBlocker(const Slot& slot, const Cars& cars,
                                              const CarStep& car) const {
    if (!noPassingIn(car) || car.zones.size() == car.group) {
        return std::nullopt; // no zone ahead where the cars could have to wait
    }
    const ZonePass& next = car.zones[car.group];
    std::vector<std::size_t> waiting = aheadOnWay(slot, cars, car, next.crossing.in);
    // A car that has committed to the next zone drives on, so it needs no
    // room before it.
    std::erase_if(waiting, [&](std::size_t s) {
        const std::vector<std::size_t>& committed = slots_[s].pass.committedTo;
        return std::ranges::find(committed, next.zone) != committed.end();
    });
    if (waiting.empty() || next.crossing.in - car.groupOut() >= roomToWait(waiting.size())) {
        return std::nullopt;
    }
    const std::size_t blocker = slots_[waiting.front()].car;
    return Obstacle{.center = cars.position(blocker), .car = blocker};
}

Traffic::GroupAhead Traffic::groupAhead(const TrafficAgent& agent, std::span<const PathPoint> path,
                                        float along) const {
    // zonesAhead() walks the agent's route along its path. So a copy of
    // the agent with this path stands in for it. Only the fields that
    // zonesAhead() reads are filled in.
    const TrafficAgent probe{.edge = agent.edge,
                             .path = std::vector<PathPoint>(path.begin(), path.end()),
                             .along = along,
                             .lanesAhead = agent.lanesAhead};
    const std::vector<float> stations = pathStations(path);
    const float rear = along - kCarHalfSize.x;
    const std::vector<ZonePass> passes = zonesAhead(zones_, routes_, probe, stations, rear);
    const std::size_t size = groupSize(passes);
    GroupAhead group;
    group.way.rear = rear;
    if (size == 0) {
        return group;
    }
    for (std::size_t g = 0; g < size; ++g) {
        group.zones.push_back(passes[g].zone);
    }
    group.way.in = passes.front().crossing.in;
    group.way.out = passes[size - 1].crossing.out;
    return group;
}

bool Traffic::waitsForTurn(const Slot& slot, const CarStep& car) {
    // `before` is only there while the car waits. A car that drives its
    // detour may see one of the zones again later, on a small block.
    if (!slot.detour || !slot.detour->before || slot.detour->backingUp() || car.group == 0) {
        return false;
    }
    // A car that committed to its group has its turn already. notePass()
    // keeps that while the group's first zone is one it committed to.
    const std::vector<std::size_t>& committed = slot.pass.committedTo;
    if (std::ranges::find(committed, car.zones.front().zone) != committed.end()) {
        return false;
    }
    return std::ranges::any_of(car.groupZones(), [&slot](const ZonePass& pass) {
        return std::ranges::find(slot.detour->zones, pass.zone) != slot.detour->zones.end();
    });
}

bool Traffic::pastDetourZones(const Slot& slot, const CarStep& car) {
    if (!slot.detour || !slot.agent || !slot.agent->detourEnd || waitsForTurn(slot, car)) {
        return false;
    }
    // The route may come back to the same zone later, round a small block.
    // That visit is no part of the detour, so it does not count. A detour
    // can end just before a zone and still run into it: the car's front
    // reaches half a car farther than its center (see clearDetour()).
    const float end = *slot.agent->detourEnd + kCarHalfSize.x;
    return std::ranges::none_of(car.zones, [&slot, end](const ZonePass& pass) {
        return pass.crossing.in < end &&
               std::ranges::find(slot.detour->zones, pass.zone) != slot.detour->zones.end();
    });
}

void Traffic::dropWait(Slot& slot) {
    if (slot.detour && slot.detour->before) {
        // The car has not moved since it took the detour's path: it stood
        // and waited. So the old agent still fits where it is. A stranded
        // car that waited to drive back onto its lane is stranded again.
        *slot.agent = std::move(*slot.detour->before);
    }
    slot.detour.reset();
    slot.pass = {};
    slot.detourRetry = kDetourRetrySteps;
}

bool Traffic::isChaser(const TrafficSurroundings& around, std::size_t car) {
    return std::ranges::find(around.chasers, car) != around.chasers.end();
}

std::vector<std::size_t> Traffic::movingChasers(const Cars& cars,
                                                const TrafficSurroundings& around) const {
    std::vector<std::size_t> moving;
    for (const std::size_t car : around.chasers) {
        const Slot* slot = slotOf(car);
        const bool aiDrives = slot != nullptr && slot->agent.has_value();
        if (cars.active(car) && !aiDrives && movedInLastStep(cars, car)) {
            moving.push_back(car);
        }
    }
    return moving;
}

void Traffic::notePushes(const PhysicsWorld& physics, const Cars& cars,
                         const TrafficSurroundings& around) {
    const std::optional<std::size_t> playerCar = around.playerCar;
    // A car that nobody drives: it is in the world, it is not the player's
    // car, and neither an AI nor a chase drives it. An AI car stays out on
    // purpose (see kCrashExcuseSteps).
    const auto nobodyDrives = [&](std::size_t car) {
        const Slot* slot = slotOf(car);
        const bool aiDrives = slot != nullptr && slot->agent.has_value();
        const bool playerDrives = playerCar.has_value() && *playerCar == car;
        return cars.active(car) && !aiDrives && !playerDrives && !isChaser(around, car);
    };
    // The older marks run down, as Pedestrians::notePlayerCar() does it for
    // people. A car that someone drives now loses its mark at once.
    for (PushedCar& pushed : pushed_) {
        --pushed.stepsLeft;
    }
    std::erase_if(pushed_, [&](const PushedCar& pushed) {
        return pushed.stepsLeft <= 0 || !nobodyDrives(pushed.car);
    });
    // The cars whose push counts. A player's car or a chaser that stood still
    // pushed nobody. A car pressed against it was pushed by something else,
    // so it gets no mark.
    std::vector<std::size_t> pushers = movingChasers(cars, around);
    if (playerCar && cars.active(*playerCar) && movedInLastStep(cars, *playerCar)) {
        pushers.push_back(*playerCar);
    }
    if (pushers.empty()) {
        return;
    }
    // A car that something pushes moves, so Box2D keeps it awake. Only the
    // few awake cars need a look, not the thousands of parked ones.
    for (const std::size_t car : cars.awakeCars()) {
        if (!nobodyDrives(car) || std::ranges::none_of(pushers, [&](std::size_t pusher) {
                return touchedInLastStep(physics, cars, car, pusher);
            })) {
            continue;
        }
        // A fresh touch starts the time again.
        const auto known = std::ranges::find(pushed_, car, &PushedCar::car);
        if (known != pushed_.end()) {
            known->stepsLeft = kPlayerPushExcuseSteps;
        } else {
            pushed_.push_back({.car = car, .stepsLeft = kPlayerPushExcuseSteps});
        }
    }
}

void Traffic::noteCrashes(const PhysicsWorld& physics, const Cars& cars,
                          const TrafficSurroundings& around) {
    crashes_.clear();
    // The AI cars on the streets, by slot.
    std::vector<std::size_t> driving;
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        Slot& slot = slots_[s];
        if (slot.agent && cars.active(slot.car)) {
            driving.push_back(s);
        } else {
            slot.crashExcuseSteps = 0;
        }
    }
    // 1. The excuses run down, and the player hands out new ones (see
    // kCrashExcuseSteps). So does a pedestrian whom the player's car just
    // hit, a chaser that moves, and a car with no driver that one of these
    // cars just pushed (notePushes()). Any other pedestrian's touch excuses
    // nothing.
    const std::optional<std::size_t> playerCar = around.playerCar;
    const std::vector<std::size_t> chasers = movingChasers(cars, around);
    const auto touches = [](const TrafficPerson& person, const TurnedBox& box) {
        return circleTouchesBox(person.position, person.radius, box);
    };
    for (const std::size_t s : driving) {
        Slot& slot = slots_[s];
        slot.crashExcuseSteps = std::max(slot.crashExcuseSteps - 1, 0);
        const TurnedBox box = touchBox(cars, slot.car);
        const bool byPlayer = playerCar ? (cars.active(*playerCar) && *playerCar != slot.car &&
                                           touchedInLastStep(physics, cars, slot.car, *playerCar))
                                        : touches(around.player, box);
        const bool byThrownPedestrian =
            std::ranges::any_of(around.pedestrians, [&](const TrafficPerson& person) {
                return person.hitByPlayer && touches(person, box);
            });
        const bool byPushedCar = std::ranges::any_of(pushed_, [&](const PushedCar& pushed) {
            return touchedInLastStep(physics, cars, slot.car, pushed.car);
        });
        const bool byChaser = std::ranges::any_of(chasers, [&](std::size_t chaser) {
            return touchedInLastStep(physics, cars, slot.car, chaser);
        });
        if (byPlayer || byThrownPedestrian || byPushedCar || byChaser) {
            slot.crashExcuseSteps = kCrashExcuseSteps;
        }
    }
    // 2. Every pair of AI cars that touch. Two cars whose centers are
    // farther apart than two half diagonals cannot touch.
    const float reach = 2.0F * (lengthOf(kCarHalfSize) + kTrafficTouchMargin);
    std::vector<std::pair<std::size_t, std::size_t>> touching; // slots
    // The pairs that pass an excuse on: these, and every pair that hit each
    // other inside the step and parted again (see touchedInLastStep()). Those
    // are not crashes on their own yet (#313).
    std::vector<std::pair<std::size_t, std::size_t>> passing;
    for (std::size_t a = 0; a < driving.size(); ++a) {
        for (std::size_t b = a + 1; b < driving.size(); ++b) {
            const std::size_t i = slots_[driving[a]].car;
            const std::size_t j = slots_[driving[b]].car;
            if (distanceBetween(cars.position(i), cars.position(j)) <= reach &&
                boxTouchesBox(touchBox(cars, i), touchBox(cars, j))) {
                touching.emplace_back(driving[a], driving[b]);
                passing.emplace_back(driving[a], driving[b]);
            } else if (physics.pushedInLastStep(cars.body(i), cars.body(j))) {
                passing.emplace_back(driving[a], driving[b]);
            }
        }
    }
    if (!touching.empty()) {
        ++contactSteps_;
    }
    // 3. An excused car that touches another passes its excuse on. It
    // passes only the steps it has left, not a fresh kCrashExcuseSteps. So
    // every excuse in a pile-up runs out with the touch from the player
    // that started it. Two excused cars that keep touching cannot renew
    // each other (#253). A car only ever takes a longer excuse than its
    // own, so a fresh push still passes a full excuse down the pile-up.
    // Each pass only raises an excuse to one that some car already has, so
    // the loop ends.
    bool spread = true;
    while (spread) {
        spread = false;
        for (const auto& [a, b] : passing) {
            for (const auto& [from, to] : {std::pair{a, b}, std::pair{b, a}}) {
                if (slots_[to].crashExcuseSteps < slots_[from].crashExcuseSteps) {
                    slots_[to].crashExcuseSteps = slots_[from].crashExcuseSteps;
                    spread = true;
                }
            }
        }
    }
    // 4. A touch that an excuse covered in the last step keeps its own
    // excuse while both cars stand still (#256). It runs down by one step
    // each time one of them moves: faster than kCarStopSpeed in a step, or
    // kStopStepDistance away from where it stood when the touch last ran
    // down. The second test catches a slow push. A car that pushes a car
    // which holds still is slowed down by it, and may move less than
    // kStopStepDistance in every step. The touch never passes its excuse on
    // to a car.
    // 5. The crashes: neither car is stranded, and no excuse covers either
    // car or their touch. Every slot in `driving` has an agent. The lambda
    // checks it again, so that clang-tidy can see the optional is never
    // read empty.
    const auto mayCrash = [](const Slot& slot) { return slot.agent && !slot.agent->stranded; };
    std::vector<ExcusedTouch> excused;
    for (const auto& [a, b] : touching) {
        const Slot& one = slots_[a];
        const Slot& other = slots_[b];
        const std::size_t first = std::min(one.car, other.car);
        const std::size_t second = std::max(one.car, other.car);
        // After step 3, two cars that touch have the same excuse.
        int stepsLeft = std::max(one.crashExcuseSteps, other.crashExcuseSteps);
        const auto before = std::ranges::find_if(excusedTouches_, [&](const ExcusedTouch& t) {
            return t.first == first && t.second == second;
        });
        // Where the cars stand now. A touch that ran down keeps these spots.
        Vec2 firstAt = cars.position(first);
        Vec2 secondAt = cars.position(second);
        if (before != excusedTouches_.end()) {
            const bool moved = movedInLastStep(cars, first) || movedInLastStep(cars, second) ||
                               distanceBetween(before->firstAt, firstAt) > kStopStepDistance ||
                               distanceBetween(before->secondAt, secondAt) > kStopStepDistance;
            if (moved) {
                stepsLeft = std::max(stepsLeft, before->stepsLeft - 1);
            } else {
                stepsLeft = std::max(stepsLeft, before->stepsLeft);
                firstAt = before->firstAt;
                secondAt = before->secondAt;
            }
        }
        if (stepsLeft > 0) {
            excused.push_back({.first = first,
                               .second = second,
                               .stepsLeft = stepsLeft,
                               .firstAt = firstAt,
                               .secondAt = secondAt});
        } else if (mayCrash(one) && mayCrash(other)) {
            crashes_.emplace_back(first, second);
        }
    }
    // A touch that ended, or that no excuse covers now, is forgotten.
    excusedTouches_ = std::move(excused);
}

void Traffic::forgetTouches(std::size_t car) {
    std::erase_if(excusedTouches_, [car](const ExcusedTouch& touch) {
        return touch.first == car || touch.second == car;
    });
}

std::optional<std::size_t> Traffic::startCar(PhysicsWorld& physics, Cars& cars, std::size_t edge,
                                             float station, std::uint32_t seed) {
    Slot* const free = freeSlot(cars);
    if (free == nullptr || !startIn(*free, physics, cars, edge, station, seed)) {
        return std::nullopt;
    }
    return free->car;
}

bool Traffic::startPatrol(PhysicsWorld& physics, Cars& cars, std::size_t car, std::size_t edge,
                          float station, std::uint32_t seed) {
    Slot* const slot = slotOf(car);
    return slot != nullptr && slot->police && !cars.active(car) &&
           startIn(*slot, physics, cars, edge, station, seed);
}

bool Traffic::startIn(Slot& slot, PhysicsWorld& physics, Cars& cars, std::size_t edge,
                      float station, std::uint32_t seed) {
    TrafficAgent agent = startAgent(routes_, edge, station, seed);
    if (agent.stranded) {
        return false;
    }
    // The car stands on its path, facing along it.
    const Vec2 at = pointAlongPath(agent.path, agent.along);
    if (!cars.activate(physics, slot.car, at, headingAlong(agent.path, agent.along), seed)) {
        return false;
    }
    slot = Slot{.car = slot.car, .police = slot.police, .agent = std::move(agent)};
    forgetTouches(slot.car);
    return true;
}

void Traffic::release(std::size_t car) {
    Slot* const slot = slotOf(car);
    if (slot == nullptr || !slot->police) {
        return;
    }
    // A fresh slot with no agent. The detour's region and the junction pass
    // go with the old one, so no other car waits for them any more.
    *slot = Slot{.car = car, .police = true};
    forgetTouches(car);
}

std::optional<Obstacle> Traffic::nearestAhead(const Slot& slot, const PhysicsWorld& physics,
                                              const Cars& cars, const TrafficSurroundings& around,
                                              Vec2 position, const CarMotion& now) {
    const TrafficAgent& agent = *slot.agent;
    // The agent looks for the car near its spot from the last step. The
    // corridor starts from the same spot, so both follow the same part of
    // the path.
    const float speed = forwardSpeed(now.velocity, now.heading);
    const GapCorridor corridor(
        agent.path, position,
        {.from = agent.along - kSearchBehind, .to = agent.along + kSearchAhead},
        gapLookAhead(speed));
    if (corridor.empty()) {
        return std::nullopt; // the agent strands this car in this step
    }
    // From the front bumper to the end of the car's detour, if it drives one.
    const float detourLeft =
        agent.detourEnd ? *agent.detourEnd - agent.along - kCarHalfSize.x : 0.0F;
    std::optional<Obstacle> nearest;
    const auto consider = [&nearest](std::optional<float> gap, Vec2 center,
                                     std::optional<std::size_t> car = std::nullopt) {
        if (gap && (!nearest || *gap < nearest->gap)) {
            nearest = Obstacle{.gap = *gap, .center = center, .car = car};
        }
    };

    // Cars: only those filed near the corridor. No part of a car is farther
    // from its center than half its diagonal.
    const float carReach = kGapCorridorHalfWidth + lengthOf(kCarHalfSize);
    nearbyCars_.clear();
    carGrid_.carsNear(corridor.bounds().grown(carReach), nearbyCars_);
    for (const std::size_t i : nearbyCars_) {
        if (i == slot.car) {
            continue; // the car itself
        }
        const Vec2 at = cars.position(i);
        const std::optional<float> gap =
            corridor.gapTo(TurnedBox{at, kCarHalfSize, cars.heading(i)});
        // On a detour, only the sweep looks out for a still car beside the
        // way (see kDetourHoldSweep).
        if (gap && *gap < detourLeft && stillCar(physics, cars, around, i)) {
            continue;
        }
        consider(gap, at, i);
    }
    // Other cars' detours (detour.hpp): the car stops short of the way
    // another car drives around a still car, as it stops for that car.
    const GrowingBox reach = corridor.bounds().grown(carReach);
    for (const Slot& other : slots_) {
        if (&other == &slot || !other.detour || !other.detour->bounds.overlaps(reach)) {
            continue;
        }
        for (const TurnedBox& box : other.detour->region) {
            consider(corridor.gapTo(box), box.center);
        }
    }
    // People. The player in a car is that car, which the grid holds.
    if (!around.playerCar) {
        consider(corridor.gapTo(around.player.position, around.player.radius),
                 around.player.position);
    }
    for (const TrafficPerson& person : around.pedestrians) {
        consider(corridor.gapTo(person.position, person.radius), person.position);
    }
    return nearest;
}

bool Traffic::stillCar(const PhysicsWorld& physics, const Cars& cars,
                       const TrafficSurroundings& around, std::size_t car) const {
    // The player may drive on at any moment, and so may a chaser.
    if (around.playerCar == car || isChaser(around, car)) {
        return false;
    }
    // An AI driver drives on once its way is clear. A stuck one has no way
    // on (see kKnotWaitSteps).
    const Slot* slot = slotOf(car);
    if (slot != nullptr && slot->agent && !slot->agent->stranded) {
        return slot->stuck;
    }
    return cars.speed(physics, car) <= kCarStopSpeed;
}

bool Traffic::abandoned(const PhysicsWorld& physics, const Cars& cars,
                        const TrafficSurroundings& around, std::size_t car) const {
    const Slot* slot = slotOf(car);
    const bool driven = around.playerCar == car || isChaser(around, car) ||
                        (slot != nullptr && slot->agent && !slot->agent->stranded);
    return !driven && cars.speed(physics, car) <= kCarStopSpeed;
}

bool Traffic::planPass(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                       const TrafficSurroundings& around, const SolidTest& touchesSolid,
                       std::size_t still) {
    TrafficAgent& agent = *slot.agent;
    // The still car as the path sees it. The whole window is searched: the
    // car can stand a long way ahead.
    const PathRange window{.from = agent.along - kWindowBehind,
                           .to = agent.along + kMinWindowAhead};
    std::optional<PathExtent> extent = extentOnPath(agent.path, carBox(cars, still), window);
    if (!extent) {
        return false;
    }
    // 1. Other still cars in the lane soon after it join it. There is no
    // room to pull back in between them, so the car passes them all at
    // once. Cars at the curb stay out of the lane, so they do not join.
    extent = passedAtOnce(slot, physics, cars, around, *extent);

    // 2. The first offset whose way is clear wins.
    // A push may have left the car off its path's line. The pass starts
    // from where the car is.
    const float lateral = agent.lateralError;
    for (const float offset : passOffsets(*extent, lateral)) {
        const OffsetShape shape = passShape(*extent, offset, agent.along, lateral);
        // How far the car must back up first to have room to pull out.
        const float backUp = agent.along - shape.start;
        if (backUp > kMaxBackUp) {
            continue;
        }
        const bool backs = backUp > kBackUpDone;
        std::vector<PathPoint> moved = offsetPath(agent.path, shape);
        const float start = backs ? shape.start : agent.along;
        std::optional<Detour> detour =
            clearDetour(slot, physics, cars, around, touchesSolid, moved, start, shape.end,
                        groupAhead(agent, moved, start));
        if (!detour || (backs && !roomBehind(slot, cars, around, touchesSolid, backUp))) {
            continue;
        }
        // The car's own sweep, from where it starts to drive forward: here,
        // or where it is once it has backed up straight.
        const Vec2 here = cars.position(slot.car);
        const float heading = cars.heading(slot.car);
        const Vec2 from =
            backs ? sub(here, scaled(Vec2{std::cos(heading), std::sin(heading)}, backUp)) : here;
        if (sweepTouches(slot, physics, cars, around,
                         {.path = moved,
                          .position = from,
                          .heading = heading,
                          .along = backs ? shape.start : agent.along,
                          .distance = kDetourStartSweep,
                          .gap = kDetourSweepGap,
                          .nowGap = kDetourSweepGap},
                         &touchesSolid) ||
            !fitsWholeWay(slot, physics, cars, around, touchesSolid,
                          {.path = moved,
                           .position = from,
                           .heading = heading,
                           .along = start,
                           .distance = shape.end - start})) {
            continue;
        }
        if (backs) {
            // The agent gets the moved path once the car is back at its
            // start (see backUp()).
            detour->path = std::move(moved);
            detour->end = shape.end;
            detour->backTo = shape.start;
        } else {
            if (!detour->zones.empty()) {
                detour->before = agent; // it waits for its turn first
            }
            takeDetour(agent, std::move(moved), shape.end);
            unstrand(agent);
        }
        // A car that has committed to its group gives that up for a detour
        // into it. The rules judged its old track, so they must judge the
        // new one first (see kDetourTurnLine). The car stands, so it can
        // wait.
        if (!detour->zones.empty() && isCommitted(slot.pass)) {
            slot.pass = {};
        }
        slot.detour = std::move(detour);
        return true;
    }
    return false;
}

PathExtent Traffic::passedAtOnce(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                                 const TrafficSurroundings& around, PathExtent first) {
    if (!slot.agent) {
        return first;
    }
    const TrafficAgent& agent = *slot.agent;
    const PathRange window{.from = agent.along - kWindowBehind,
                           .to = agent.along + kMinWindowAhead};
    const GapCorridor lane(agent.path, cars.position(slot.car),
                           {.from = agent.along - kSearchBehind, .to = agent.along + kSearchAhead},
                           kMaxGapLookAhead);
    std::vector<PathExtent> others;
    nearbyCars_.clear();
    carGrid_.carsNear(lane.bounds().grown(kGapCorridorHalfWidth + lengthOf(kCarHalfSize)),
                      nearbyCars_);
    for (const std::size_t i : nearbyCars_) {
        if (i == slot.car || !lane.gapTo(carBox(cars, i)) || !stillCar(physics, cars, around, i)) {
            continue;
        }
        if (const std::optional<PathExtent> other =
                extentOnPath(agent.path, carBox(cars, i), window)) {
            others.push_back(*other);
        }
    }
    std::ranges::sort(others, {}, &PathExtent::near);
    for (const PathExtent& other : others) {
        if (other.near <= first.far + kDetourMergeGap) {
            first = merged(first, other);
        }
    }
    return first;
}

bool Traffic::planWayBack(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                          const TrafficSurroundings& around, const SolidTest& touchesSolid) {
    if (planRejoin(slot, physics, cars, around, touchesSolid)) {
        return true;
    }
    const TrafficAgent& agent = *slot.agent;
    if (agent.strandCause != StrandCause::GaveUp) {
        return false;
    }
    // The still car it was going around is the nearest one in its lane.
    const Vec2 position = cars.position(slot.car);
    const std::optional<Obstacle> ahead =
        nearestAhead(slot, physics, cars, around, position, {.heading = cars.heading(slot.car)});
    return ahead && ahead->car && stillCar(physics, cars, around, *ahead->car) &&
           planPass(slot, physics, cars, around, touchesSolid, *ahead->car);
}

bool Traffic::planRejoin(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                         const TrafficSurroundings& around, const SolidTest& touchesSolid) {
    TrafficAgent& agent = *slot.agent;
    // Only a car that something knocked off its lane, or one that gave up
    // its detour (see kDetourGiveUpSteps). A car at a dead end has nowhere
    // to go, and one with bad input has nothing to follow.
    if (agent.strandCause != StrandCause::OffPath && agent.strandCause != StrandCause::TurnedAway &&
        agent.strandCause != StrandCause::GaveUp) {
        return false;
    }
    const Vec2 position = cars.position(slot.car);
    const float heading = cars.heading(slot.car);
    const std::optional<PathProjection> here =
        closestOnPath(agent.path, position,
                      {.from = agent.along - kRejoinSearch, .to = agent.along + kRejoinSearch});
    // "Not within" on purpose: a NaN fails these tests.
    if (!here || !(std::abs(here->lateralError) <= kMaxDetourOffset) ||
        !(headingError(agent.path, here->distance, heading) <= kMaxRejoinHeading)) {
        return false;
    }
    std::vector<float> holds(kRejoinHolds.begin(), kRejoinHolds.end());
    // A still car in its lane may stand beside it or just ahead. Then it can
    // only pull in past that car, as after a pass (see passShape()).
    agent.along = here->distance;
    const PathExtent passed =
        passedAtOnce(slot, physics, cars, around, {.near = here->distance, .far = here->distance});
    if (passed.far > here->distance) {
        holds.push_back((passed.far - here->distance) + kCarHalfSize.x + kDetourPastGap);
    }
    for (const float hold : holds) {
        const OffsetShape shape = rejoinShape(here->distance, here->lateralError, hold);
        std::vector<PathPoint> moved = offsetPath(agent.path, shape);
        std::optional<Detour> detour =
            clearDetour(slot, physics, cars, around, touchesSolid, moved, shape.start, shape.end,
                        groupAhead(agent, moved, shape.start));
        // The car points up to kMaxRejoinDegrees off its path. While it
        // turns back, its corners swing out of the corridor that
        // clearDetour() checks. Its own sweep covers that swing. The sweep's
        // first box is the car itself: a car that stands next to another
        // car waits until it has room. Once it is back on the road, a touch
        // with an AI car would count as a crash.
        if (!detour ||
            sweepTouches(slot, physics, cars, around,
                         {.path = moved,
                          .position = position,
                          .heading = heading,
                          .along = here->distance,
                          .distance = kDetourStartSweep,
                          .gap = kDetourSweepGap,
                          .nowGap = kDetourStartGap},
                         &touchesSolid) ||
            !fitsWholeWay(slot, physics, cars, around, touchesSolid,
                          {.path = moved,
                           .position = position,
                           .heading = heading,
                           .along = here->distance,
                           .distance = shape.end - here->distance})) {
            continue;
        }
        // Back on the road. The moved path runs right through the car, so
        // the agent finds it there, on its line. A car that must wait for
        // its turn at a zone first keeps its stranded agent, in case it
        // gives up the wait.
        if (!detour->zones.empty()) {
            detour->before = agent;
        }
        takeDetour(agent, std::move(moved), shape.end);
        unstrand(agent);
        slot.detour = std::move(detour);
        slot.wait = {};
        slot.pass = {};
        slot.offLaneExcused = false;
        return true;
    }
    return false;
}

std::optional<Traffic::Detour> Traffic::clearDetour(const Slot& slot, const PhysicsWorld& physics,
                                                    const Cars& cars,
                                                    const TrafficSurroundings& around,
                                                    const SolidTest& touchesSolid,
                                                    std::span<const PathPoint> moved, float from,
                                                    float to, const GroupAhead& group) {
    // "Not" on purpose: a NaN station fails these tests.
    if (moved.empty() || !(from < to) || !(to + kCarHalfSize.x <= pathLength(moved))) {
        return std::nullopt;
    }
    // 1. A box every meter along the way. None may touch a solid. A box
    // that reaches into a zone must be in the car's group (#246). The car
    // then takes its turn there, and the junction rules keep the other
    // cars out of those zones. So such a box is not part of the region.
    Detour detour;
    for (float station = from;; station += kDetourRegionStep) {
        const float at = std::min(station, to);
        const Vec2 center = pointAlongPath(moved, at);
        const Vec2 along = sub(pointAlongPath(moved, at + kDetourRegionStep),
                               pointAlongPath(moved, at - kDetourRegionStep));
        const TurnedBox box{center, kCarHalfSize, std::atan2(along.y, along.x)};
        const TurnedBox roomy{
            center,
            {kCarHalfSize.x + kDetourSolidMargin, kCarHalfSize.y + kDetourSolidMargin},
            box.heading};
        if (touchesSolid(roomy)) {
            return std::nullopt;
        }
        const std::vector<std::size_t> near = zones_.zonesAt(center, kCarHalfSize.x);
        for (const std::size_t zone : near) {
            if (std::ranges::find(group.zones, zone) == group.zones.end()) {
                return std::nullopt; // a zone the car does not ask for
            }
            if (std::ranges::find(detour.zones, zone) == detour.zones.end()) {
                detour.zones.push_back(zone);
            }
        }
        if (near.empty()) {
            detour.region.push_back(box);
            for (const Vec2 corner : boxCorners(box)) {
                detour.bounds.add(corner);
            }
        }
        if (at >= to) {
            break;
        }
    }

    // 2. No car, no person and no other detour in the corridor along the
    // way, nor on the lane just past its end.
    const GapCorridor corridor(moved, pointAlongPath(moved, from), {.from = from, .to = from},
                               (to - from) + kDetourClearAhead);
    if (corridor.empty()) {
        return std::nullopt;
    }
    const GrowingBox reach =
        corridor.bounds().grown(kGapCorridorHalfWidth + lengthOf(kCarHalfSize));
    nearbyCars_.clear();
    carGrid_.carsNear(reach, nearbyCars_);
    for (const std::size_t i : nearbyCars_) {
        if (i != slot.car && corridor.gapTo(carBox(cars, i))) {
            return std::nullopt;
        }
    }
    const auto inWay = [&corridor](const TrafficPerson& person) {
        const std::optional<float> gap = corridor.gapTo(person.position, person.radius);
        return gap && (*gap <= kDetourClearAhead || lengthOf(person.velocity) < kDetourStillPerson);
    };
    if ((!around.playerCar && inWay(around.player)) ||
        std::ranges::any_of(around.pedestrians, inWay)) {
        return std::nullopt;
    }
    for (const Slot& other : slots_) {
        if (&other == &slot || !other.detour || !other.detour->bounds.overlaps(reach)) {
            continue;
        }
        if (std::ranges::any_of(other.detour->region, [&corridor](const TurnedBox& box) {
                return corridor.gapTo(box).has_value();
            })) {
            return std::nullopt;
        }
    }

    // 3. No AI car on its way into the detour, as far as it looks ahead. A
    // car that would meet this car first only follows it, so it is fine:
    // its gap keeping holds it behind this car. A stuck car does not come
    // either (see kKnotWaitSteps). It waits behind its still car, and its
    // gap keeping stops it short of this detour too.
    const TurnedBox self = carBox(cars, slot.car);
    for (const Slot& other : slots_) {
        if (&other == &slot || !other.agent || other.agent->stranded || !cars.active(other.car) ||
            (other.detour && other.detour->backingUp()) || other.stuck) {
            continue;
        }
        const Vec2 at = cars.position(other.car);
        const float speed =
            forwardSpeed(cars.velocity(physics, other.car), cars.heading(other.car));
        const float look = gapLookAhead(speed) + kDetourWatchExtra;
        if (!detour.bounds.grown(look + lengthOf(kCarHalfSize)).contains(at)) {
            continue; // too far off to get there soon
        }
        const TrafficAgent& theirs = *other.agent;
        const GapCorridor way(
            theirs.path, at,
            {.from = theirs.along - kSearchBehind, .to = theirs.along + kSearchAhead}, look);
        if (way.empty() || way.gapTo(self)) {
            continue;
        }
        if (std::ranges::any_of(detour.region, [&way](const TurnedBox& box) {
                return way.gapTo(box).has_value();
            })) {
            return std::nullopt;
        }
    }

    // 4. A detour into zones needs room on its way through them (rule 2),
    // or the car could never take its turn. It would only stand and hold
    // its region.
    if (!detour.zones.empty() &&
        wayBlocker(slot, physics, cars, around, moved, group.way).has_value()) {
        return std::nullopt;
    }
    return detour;
}

bool Traffic::roomBehind(const Slot& slot, const Cars& cars, const TrafficSurroundings& around,
                         const SolidTest& touchesSolid, float distance) {
    const Vec2 at = cars.position(slot.car);
    const float heading = cars.heading(slot.car);
    const Vec2 back{-std::cos(heading), -std::sin(heading)};
    // A box behind the rear bumper, as long as the way back plus the gap to
    // keep. It starts a hair behind the bumper, so it never touches the car
    // itself.
    constexpr float kHair = 0.05F; // meters
    const float half = (std::max(distance, 0.0F) + kBackUpGap) / 2.0F;
    const TurnedBox box{add(at, scaled(back, kCarHalfSize.x + kHair + half)),
                        {half, kCarHalfSize.y + kDetourSolidMargin},
                        heading};
    if (touchesSolid(box) || cars.touchesBox(box)) {
        return false;
    }
    const auto touches = [&box](const TrafficPerson& person) {
        return circleTouchesBox(person.position, person.radius, box);
    };
    return (around.playerCar || !touches(around.player)) &&
           std::ranges::none_of(around.pedestrians, touches);
}

DriveInput Traffic::backUp(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                           const TrafficSurroundings& around, const SolidTest& touchesSolid) {
    TrafficAgent& agent = *slot.agent;
    Detour& detour = *slot.detour;
    trackBackward(agent, cars.position(slot.car));
    const Vec2 velocity = cars.velocity(physics, slot.car);
    if (agent.along <= detour.backTo + kBackUpDone) {
        // Far enough back. Once the car stands still, it drives the moved
        // path from here, if its sweep is still clear. If not, it gives up
        // on this detour. From here it may find another one later.
        if (lengthOf(velocity) <= kCarStopSpeed) {
            if (sweepTouches(slot, physics, cars, around,
                             {.path = detour.path,
                              .position = cars.position(slot.car),
                              .heading = cars.heading(slot.car),
                              .along = detour.backTo,
                              .distance = kDetourStartSweep,
                              .gap = kDetourSweepGap,
                              .nowGap = kDetourSweepGap},
                             &touchesSolid) ||
                !fitsWholeWay(slot, physics, cars, around, touchesSolid,
                              {.path = detour.path,
                               .position = cars.position(slot.car),
                               .heading = cars.heading(slot.car),
                               .along = detour.backTo,
                               .distance = detour.end - detour.backTo})) {
                slot.detour.reset();
                slot.detourRetry = kDetourRetrySteps;
                return kHoldStop;
            }
            if (!detour.zones.empty()) {
                detour.before = agent; // it waits for its turn first
                // While the car backed up, the rules still saw its old path,
                // and may have let it in for that. They must judge the track
                // of the detour now.
                slot.pass = {};
            }
            takeDetour(agent, std::move(detour.path), detour.end);
            unstrand(agent);
            detour.path.clear();
        }
        return kHoldStop;
    }
    if (!roomBehind(slot, cars, around, touchesSolid, kBackUpLook)) {
        // Something came up behind the car. It gives up on this detour, and
        // looks for a new one later.
        slot.detour.reset();
        slot.detourRetry = kDetourRetrySteps;
        return kHoldStop;
    }
    return backUpInput(velocity, cars.heading(slot.car));
}

std::optional<float> Traffic::spotBehind(const Slot& slot, const Cars& cars,
                                         const TrafficSurroundings& around,
                                         const SolidTest& touchesSolid, float distance) {
    if (!slot.agent || !roomBehind(slot, cars, around, touchesSolid, distance)) {
        return std::nullopt;
    }
    const TrafficAgent& agent = *slot.agent;
    const float heading = cars.heading(slot.car);
    const Vec2 back{-std::cos(heading), -std::sin(heading)};
    const std::optional<PathProjection> spot =
        closestOnPath(agent.path, add(cars.position(slot.car), scaled(back, distance)),
                      {.from = agent.along - distance - kSearchBehind, .to = agent.along});
    // It must not back out of its own lane (see kMaxLaneError).
    if (!spot || !(std::abs(spot->lateralError) <=
                   std::max(std::abs(agent.lateralError), kYieldLaneError))) {
        return std::nullopt;
    }
    return spot->distance;
}

DriveInput Traffic::giveUpDetour(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                                 const TrafficSurroundings& around, const SolidTest& touchesSolid) {
    if (!slot.agent || !slot.detour) {
        return kHoldStop;
    }
    TrafficAgent& agent = *slot.agent;
    Detour& detour = *slot.detour;
    const Vec2 position = cars.position(slot.car);
    trackBackward(agent, position);
    if (!detour.retreatTo) {
        // The longest back-up there is room for, in steps of kYieldStep.
        detour.retreatTo = agent.along;
        for (int step = static_cast<int>(kMaxBackUp / kYieldStep); step > 0; --step) {
            const float distance = kYieldStep * static_cast<float>(step);
            if (const std::optional<float> spot =
                    spotBehind(slot, cars, around, touchesSolid, distance)) {
                detour.retreatTo = spot;
                break;
            }
        }
    }
    const Vec2 velocity = cars.velocity(physics, slot.car);
    if (agent.along > *detour.retreatTo + kBackUpDone) {
        if (roomBehind(slot, cars, around, touchesSolid, kBackUpLook)) {
            return backUpInput(velocity, cars.heading(slot.car));
        }
        detour.retreatTo = agent.along; // something came up behind it: it stops here
    }
    if (lengthOf(velocity) <= kCarStopSpeed) {
        // The detour is over. The car is stranded, and in later steps it
        // looks for a way back onto its lane.
        leaveDetour(agent, position);
        slot.detour.reset();
        slot.pass = {};
        slot.standSteps = 0;
    }
    return kHoldStop;
}

std::optional<Obstacle> Traffic::sweepBlocker(const Slot& slot, const PhysicsWorld& physics,
                                              const Cars& cars, const TrafficSurroundings& around,
                                              const Sweep& sweep, const SolidTest* touchesSolid) {
    const std::vector<TurnedBox> boxes = sweptBoxes(
        sweep.path, sweep.position, sweep.heading,
        {.from = sweep.along - kSearchBehind, .to = sweep.along + kSearchAhead}, sweep.distance);
    // Without a `nowGap`, the first box (the car as it stands) is left out.
    const std::span<const TurnedBox> all{boxes};
    // With a `skip`, so are the boxes of the first meters.
    const auto skipped = static_cast<std::size_t>(std::max(sweep.skip, 0.0F) / kSweepStep);
    const std::size_t firstBox = sweep.nowGap ? 0 : std::max<std::size_t>(skipped, 1);
    const std::span<const TurnedBox> counted = all.subspan(std::min(firstBox, all.size()));
    if (counted.empty()) {
        return std::nullopt;
    }
    if (touchesSolid != nullptr) {
        const auto solid = std::ranges::find_if(counted, *touchesSolid);
        if (solid != counted.end()) {
            return Obstacle{.gap = 0.0F, .center = solid->center};
        }
    }
    // Each box, grown by its gap: the room the car needs.
    std::vector<TurnedBox> roomy;
    roomy.reserve(counted.size());
    GrowingBox bounds;
    for (std::size_t k = 0; k < counted.size(); ++k) {
        const TurnedBox& box = counted[k];
        const float gap = k == 0 && sweep.nowGap ? *sweep.nowGap : sweep.gap;
        roomy.push_back({box.center, {box.halfSize.x + gap, box.halfSize.y + gap}, box.heading});
        for (const Vec2 corner : boxCorners(roomy.back())) {
            bounds.add(corner);
        }
    }
    nearbyCars_.clear();
    carGrid_.carsNear(bounds.grown(lengthOf(kCarHalfSize)), nearbyCars_);
    for (const std::size_t i : nearbyCars_) {
        if (i == slot.car || (sweep.skipStill && abandoned(physics, cars, around, i)) ||
            (sweep.onlyStill && !stillCar(physics, cars, around, i))) {
            continue;
        }
        const TurnedBox other = carBox(cars, i);
        if (std::ranges::any_of(
                roomy, [&other](const TurnedBox& box) { return boxTouchesBox(box, other); })) {
            return Obstacle{.gap = 0.0F, .center = other.center, .car = i};
        }
    }
    if (sweep.onlyStill) {
        return std::nullopt; // people walk on
    }
    const auto touches = [&roomy](const TrafficPerson& person) {
        return std::ranges::any_of(roomy, [&person](const TurnedBox& box) {
            return circleTouchesBox(person.position, person.radius, box);
        });
    };
    if (!around.playerCar && touches(around.player)) {
        return Obstacle{.gap = 0.0F, .center = around.player.position};
    }
    const auto person = std::ranges::find_if(around.pedestrians, touches);
    if (person != around.pedestrians.end()) {
        return Obstacle{.gap = 0.0F, .center = person->position};
    }
    return std::nullopt;
}

bool Traffic::fitsWholeWay(const Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                           const TrafficSurroundings& around, const SolidTest& touchesSolid,
                           Sweep whole) {
    whole.distance += kDetourEndSweep;
    // The same boxes as in sweepBlocker(): does the car keep to its path?
    PathRange search{.from = whole.along - kSearchBehind, .to = whole.along + kSearchAhead};
    for (const TurnedBox& box :
         sweptBoxes(whole.path, whole.position, whole.heading, search, whole.distance)) {
        const std::optional<PathProjection> here = closestOnPath(whole.path, box.center, search);
        // "Not within" on purpose: a NaN counts as too far.
        if (!here || !(std::abs(here->lateralError) <= kMaxDetourSwing)) {
            return false;
        }
        search = {.from = here->distance - kSweepStep, .to = here->distance + (2.0F * kSweepStep)};
    }
    whole.gap = kDetourSweepGap;
    whole.skip = kDetourStartSweep; // the start has its own check
    whole.onlyStill = true;
    return !sweepTouches(slot, physics, cars, around, whole, &touchesSolid);
}

bool Traffic::offLine(const Slot& slot, const Cars& cars) {
    const TrafficAgent& agent = *slot.agent;
    const float error = headingError(agent.path, agent.along, cars.heading(slot.car));
    // "Not within" on purpose: a NaN counts as off its line.
    return !(cornersOutside(agent.lateralError, error) <= kStartSweepOutside);
}

std::optional<Obstacle> Traffic::startBlocker(const Slot& slot, const PhysicsWorld& physics,
                                              const Cars& cars, const TrafficSurroundings& around,
                                              float distance) {
    const TrafficAgent& agent = *slot.agent;
    return sweepBlocker(slot, physics, cars, around,
                        {.path = agent.path,
                         .position = cars.position(slot.car),
                         .heading = cars.heading(slot.car),
                         .along = agent.along,
                         .distance = distance,
                         .gap = kDetourSweepGap,
                         .skipStill = true},
                        nullptr);
}

void Traffic::untieKnots(const Cars& cars, const TrafficSurroundings& around,
                         const SolidTest& touchesSolid) {
    // A car that drives normally: not stranded, not on a detour, and not
    // giving way already. Only such cars can be in a knot.
    const auto free = [](const Slot* slot) {
        return slot != nullptr && slot->agent && !slot->agent->stranded && !slot->detour &&
               !slot->yield;
    };
    // A stuck car gives way by backing up. That only helps a car in front
    // of it. A car that waits behind it, say in a queue in its lane, needs
    // a way around it instead (see stillCar()).
    const auto inFront = [&cars](const Slot& waiting, const Slot& stuck) {
        const float heading = cars.heading(stuck.car);
        const Vec2 forward{std::cos(heading), std::sin(heading)};
        return dot(sub(cars.position(waiting.car), cars.position(stuck.car)), forward) > 0.0F;
    };
    // 1. Each car counts how long it has been in a knot with the car it
    // waits for: that car waits for it too, or is stuck with this car in
    // front of it. Two cars that wait for each other count the same steps.
    // The counts use the waits of the last step, so the order of the slots
    // does not matter.
    for (Slot& slot : slots_) {
        slot.knotRetry = std::max(slot.knotRetry - 1, 0);
        const Slot* other = slot.waitCar ? slotOf(*slot.waitCar) : nullptr;
        const bool knot = free(&slot) && free(other) &&
                          (other->waitCar == slot.car || (other->stuck && inFront(slot, *other)));
        slot.knotSteps = knot ? std::min(slot.knotSteps + 1, kKnotWaitSteps) : 0;
    }
    // 2. Untie each knot once.
    for (Slot& slot : slots_) {
        if (slot.knotSteps < kKnotWaitSteps || slot.knotRetry > 0 || !slot.waitCar || slot.yield) {
            continue;
        }
        Slot* other = slotOf(*slot.waitCar);
        if (other == nullptr || other->yield) {
            continue;
        }
        const bool mutual = other->waitCar == slot.car;
        // Two cars that wait for each other: from the car with the lower
        // index, once that car has counted the knot too.
        if (mutual && (other->car < slot.car || other->knotSteps < kKnotWaitSteps)) {
            continue;
        }
        const bool untied = mutual ? startYield(slot, *other, cars, around, touchesSolid) ||
                                         startYield(*other, slot, cars, around, touchesSolid)
                                   : startYield(*other, slot, cars, around, touchesSolid);
        if (untied) {
            slot.knotSteps = 0;
            other->knotSteps = 0;
        } else {
            slot.knotRetry = kKnotRetrySteps;
        }
    }
}

bool Traffic::startYield(Slot& slot, const Slot& other, const Cars& cars,
                         const TrafficSurroundings& around, const SolidTest& touchesSolid) {
    const TrafficAgent& theirs = *other.agent;
    const Vec2 otherAt = cars.position(other.car);
    const float otherHeading = cars.heading(other.car);
    const PathRange theirSearch{.from = theirs.along - kSearchBehind,
                                .to = theirs.along + kSearchAhead};
    // The other car's way: the corridor of its gap keeping, and, if it is
    // off its line, its sweep until it has driven kYieldPassed (see
    // kYieldPassed).
    const GapCorridor corridor(theirs.path, otherAt, theirSearch, gapLookAhead(0.0F));
    std::vector<TurnedBox> sweep;
    if (offLine(other, cars)) {
        sweep = sweptBoxes(theirs.path, otherAt, otherHeading, theirSearch,
                           kDetourStartSweep + kYieldPassed);
        if (!sweep.empty()) {
            sweep.erase(sweep.begin()); // the car as it stands
        }
        for (TurnedBox& box : sweep) {
            box.halfSize = {box.halfSize.x + kYieldSweepGap, box.halfSize.y + kYieldSweepGap};
        }
    }
    const Vec2 at = cars.position(slot.car);
    const float heading = cars.heading(slot.car);
    const Vec2 back{-std::cos(heading), -std::sin(heading)};
    // The shortest back-up, in steps of kYieldStep, that gets the car out of
    // the other car's way. The loop counts whole steps: a float that grows
    // by 0.5 each time could miss kMaxBackUp by a rounding error.
    const int steps = static_cast<int>(kMaxBackUp / kYieldStep);
    for (int step = 1; step <= steps; ++step) {
        const float distance = kYieldStep * static_cast<float>(step);
        // The room behind only shrinks as the back-up grows.
        if (!roomBehind(slot, cars, around, touchesSolid, distance)) {
            return false;
        }
        const TurnedBox moved{add(at, scaled(back, distance)), kCarHalfSize, heading};
        const bool inWay = corridor.gapTo(moved).has_value() ||
                           std::ranges::any_of(sweep, [&moved](const TurnedBox& box) {
                               return boxTouchesBox(box, moved);
                           });
        if (inWay) {
            continue;
        }
        const std::optional<float> spot = spotBehind(slot, cars, around, touchesSolid, distance);
        if (!spot) {
            return false; // it would back out of its own lane
        }
        // A back-up ends up to kBackUpDone short of its goal (see
        // yieldStep()). So the goal lies that much farther back.
        slot.yield = Yield{.to = other.car, .backTo = *spot - kBackUpDone, .toAt = otherAt};
        return true;
    }
    return false;
}

DriveInput Traffic::yieldStep(Slot& slot, const PhysicsWorld& physics, const Cars& cars,
                              const TrafficSurroundings& around, const SolidTest& touchesSolid) {
    TrafficAgent& agent = *slot.agent;
    Yield& yield = *slot.yield;
    ++yield.steps;
    trackBackward(agent, cars.position(slot.car));
    const Vec2 velocity = cars.velocity(physics, slot.car);
    // Done once the other car drove on, or left. A car that has waited
    // kYieldMaxSteps drives on as well. It waits behind the other car again,
    // if it must, and its gap keeping still keeps it clear.
    const bool moved = !cars.active(yield.to) ||
                       !(distanceBetween(cars.position(yield.to), yield.toAt) <= kYieldPassed);
    if (moved || yield.steps >= kYieldMaxSteps) {
        slot.yield.reset();
        return kHoldStop;
    }
    if (agent.along > yield.backTo + kBackUpDone) {
        if (!roomBehind(slot, cars, around, touchesSolid, kBackUpLook)) {
            // Something came up behind the car. It stops here, and waits.
            yield.backTo = agent.along;
            return kHoldStop;
        }
        return backUpInput(velocity, cars.heading(slot.car));
    }
    return kHoldStop; // far enough back: it waits while the other car drives on
}

bool Traffic::nearNode(Vec2 p) const {
    const NodeCell* cell = nodes_.cellAt(p);
    // Outside the grid, every node is farther than the clearance.
    if (cell == nullptr) {
        return false;
    }
    return std::ranges::any_of(
        *cell, [p](Vec2 node) { return distanceBetween(p, node) < kTrafficNodeClearance; });
}

bool Traffic::crowded(const Cars& cars, const TrafficSurroundings& around, Vec2 p) const {
    const auto near = [p](Vec2 at, float gap) { return distanceBetween(p, at) <= gap; };
    if (near(around.player.position, kTrafficSpawnPlayerGap)) {
        return true;
    }
    if (std::ranges::any_of(around.pedestrians, [&near](const TrafficPerson& person) {
            return near(person.position, kTrafficSpawnPersonGap);
        })) {
        return true;
    }
    // The player's car is covered by the player's own gap above: in a car,
    // the player's position is the car's.
    return std::ranges::any_of(slots_, [&cars, &near](const Slot& slot) {
        return cars.active(slot.car) && near(cars.position(slot.car), kTrafficSpawnCarGap);
    });
}

const Traffic::Slot* Traffic::slotOf(std::size_t car) const {
    // The slots are sorted by car index, so a binary search finds one.
    const auto found = std::ranges::lower_bound(slots_, car, {}, &Slot::car);
    return found != slots_.end() && found->car == car ? &*found : nullptr;
}

Traffic::Slot* Traffic::slotOf(std::size_t car) {
    const auto found = std::ranges::lower_bound(slots_, car, {}, &Slot::car);
    return found != slots_.end() && found->car == car ? &*found : nullptr;
}

bool Traffic::drives(std::size_t car) const {
    const Slot* slot = slotOf(car);
    return slot != nullptr && slot->agent.has_value();
}

bool Traffic::stranded(std::size_t car) const {
    const Slot* slot = slotOf(car);
    return slot != nullptr && slot->agent && slot->agent->stranded;
}

bool Traffic::onDetour(std::size_t car) const {
    const Slot* slot = slotOf(car);
    return slot != nullptr && slot->agent && slot->detour;
}

bool Traffic::inKnot(std::size_t car) const {
    const Slot* slot = slotOf(car);
    return slot != nullptr && slot->agent && slot->knotSteps > 0;
}

bool Traffic::yielding(std::size_t car) const {
    const Slot* slot = slotOf(car);
    return slot != nullptr && slot->agent && slot->yield;
}

bool Traffic::leftLane(std::size_t car) const {
    const Slot* slot = slotOf(car);
    if (slot == nullptr || !slot->agent || slot->agent->stranded) {
        return false;
    }
    // Written as "not within" on purpose: a NaN error is reported.
    return !(std::abs(slot->agent->lateralError) <= kMaxLaneError) && !slot->offLaneExcused;
}

bool Traffic::pastDespawn(const Cars& cars, std::size_t car) const {
    const Slot* slot = slotOf(car);
    // Before the first pass there is no ring yet.
    if (slot == nullptr || !filled_ || !cars.active(car)) {
        return false;
    }
    // Written as "not within" on purpose: a NaN distance is reported.
    return !(distanceBetween(cars.position(car), spawnCenter_) <=
             ring_.despawn + kTrafficDespawnSlack);
}

} // namespace haganav::core
