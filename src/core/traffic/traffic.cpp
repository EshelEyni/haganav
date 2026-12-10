#include "core/traffic/traffic.hpp"

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/collision_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/junctions.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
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
                 std::span<const std::size_t> pool)
    : routes_(map, buildLanes(map, parked, kCarHalfSize)), zones_(map, routes_),
      spawnLines_(findSpawnLines(routes_)), nodes_(nodeGrid(map.graph.nodes)),
      carGrid_(GrowingBox{map.city.boundsMin, map.city.boundsMax}) {
    slots_.reserve(pool.size());
    for (const std::size_t car : pool) {
        slots_.push_back(Slot{.car = car});
    }
    carSteps_.resize(slots_.size());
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
        // been drawn yet, so nobody sees the cars appear.
        spawn(physics, cars, around, touchesSolid, kTrafficFirstFillInner, kTrafficFirstFillTries);
        filled_ = true;
    }
    drive(physics, cars, around, drivers);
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
    noteCrashes(cars, around);
}

void Traffic::despawn(PhysicsWorld& physics, Cars& cars, float viewRadius) {
    for (Slot& slot : slots_) {
        if (!cars.active(slot.car)) {
            // Off, perhaps by World::deactivateCar(): it has no driver now.
            slot.agent.reset();
            continue;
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
        }
    }
}

void Traffic::spawn(PhysicsWorld& physics, Cars& cars, const TrafficSurroundings& around,
                    const SolidTest& touchesSolid, float inner, std::size_t tries) {
    // A new car never appears in a junction zone, or so near one that its
    // front is past its stop line: it would stand in the way of the cars
    // that take their turn there.
    const auto isBlocked = [this, &cars, &around](Vec2 p) {
        return nearNode(p) || zones_.contains(p, kStopLineGap + kCarHalfSize.x) ||
               crowded(cars, around, p);
    };
    // A try counts even when it finds no spot. So a step with no free lane
    // nearby never spends more than `tries` searches.
    for (std::size_t attempt = 0; attempt < tries; ++attempt) {
        const auto free =
            std::ranges::find_if(slots_, [&cars](const Slot& s) { return !cars.active(s.car); });
        if (free == slots_.end()) {
            return; // the pool is full
        }
        const std::optional<SpawnSpot> spot =
            spawnLines_.sampler.pick(spawnCenter_, inner, ring_.outer, rng_, isBlocked);
        if (!spot) {
            continue;
        }
        // Who the new car is. Each one gets its own seed, so its route does
        // not depend on any other car's.
        const std::uint32_t look = rng_.nextU32();
        const std::uint32_t seed = rng_.nextU32();
        // The car faces along its lane. Its whole box must be clear of the
        // solids and of every car, parked ones too.
        const float heading = std::atan2(spot->direction.y, spot->direction.x);
        const TurnedBox box{spot->point, kCarHalfSize, heading};
        const TurnedBox roomy{
            spot->point,
            {kCarHalfSize.x + kTrafficSpawnBoxMargin.x, kCarHalfSize.y + kTrafficSpawnBoxMargin.y},
            heading};
        if (touchesSolid(box) || cars.touchesBox(roomy)) {
            continue;
        }
        const std::size_t edge = spawnLines_.edges[spot->line];
        TrafficAgent agent = startAgent(routes_, edge, spot->station, seed);
        // A spawn edge is usable, so it always has a lane path. This is only
        // a guard. activate() says no to a place that is not finite.
        if (agent.stranded || !cars.activate(physics, free->car, spot->point, heading, look)) {
            continue;
        }
        free->agent = std::move(agent);
        free->contactStepsLeft = 0;
        free->offLaneExcused = false;
        free->wait = {};
        free->pass = {};
        free->crashExcuseSteps = 0;
    }
}

void Traffic::drive(const PhysicsWorld& physics, const Cars& cars,
                    const TrafficSurroundings& around, std::vector<Cars::Driver>& drivers) {
    // Cars moved in the last step, and some appeared or left just now.
    carGrid_.update(cars);
    ++step_;
    // First every car looks at its next junction, and then the rules judge
    // each junction as a whole. A car may only go when no other car that
    // drives across its way goes too, so the rules need all of them at once.
    seeJunctions(physics, cars);
    judgeJunctions(physics, cars, around);
    for (std::size_t s = 0; s < slots_.size(); ++s) {
        Slot& slot = slots_[s];
        if (!slot.agent) {
            continue;
        }
        const CarStep& car = carSteps_[s];
        // The agent sees the car as its body is now, before the step.
        const CarMotion now{.velocity = cars.velocity(physics, slot.car),
                            .heading = cars.heading(slot.car),
                            .turnRate = physics.angularVelocity(cars.body(slot.car))};
        const Vec2 position = cars.position(slot.car);
        const std::optional<Obstacle> ahead = nearestAhead(slot, cars, around, position, now);
        // A car held at a junction because its way is full waits behind
        // what fills it. If that never moves, the car counts as blocked.
        const bool heldByWay = car.held && car.wayBlocker.has_value();
        const std::optional<Obstacle> waitFor =
            heldByWay ? std::optional<Obstacle>{Obstacle{.gap = 0.0F, .center = *car.wayBlocker}}
                      : ahead;
        noteWait(slot.wait, lengthOf(now.velocity) <= kCarStopSpeed, waitFor);
        // The car must always be able to stop kStandstillGap short of the
        // obstacle. A gap shorter than that gives a stop distance below
        // zero: the driver then stops as fast as it can.
        float stopDistance = ahead ? ahead->gap - kStandstillGap : kNoStop;
        if (car.held) {
            stopDistance = std::min(stopDistance, car.toLine); // stop at the stop line
        }
        const DriveInput input = stepAgent(*slot.agent, routes_, now, position, stopDistance);
        drivers.push_back({.car = slot.car, .input = input});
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
        const TrafficAgent& agent = *slot.agent;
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
        car.stations = pathStations(agent.path);
        const float front = spot->distance + kCarHalfSize.x;
        car.rear = spot->distance - kCarHalfSize.x;
        car.zones = zonesAhead(zones_, routes_, agent, car.stations, car.rear);
        car.group = groupSize(car.zones);
        car.toLine = car.group > 0 ? car.zones.front().crossing.in - kStopLineGap - front : 0.0F;
        notePass(slot.pass,
                 PassView{.group = car.groupZones(), .toLine = car.toLine, .speed = car.speed},
                 step_);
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
            car.wayBlocker = wayBlocker(slots_[s], physics, cars, around, car);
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
        const int topRank = zones_.zones()[at.zone].topRank;
        // The car's line at a later zone of its group lies as far past its
        // stop line as that zone's edge lies past the first zone's edge.
        const float toZoneLine = car.toLine + (crossing.in - car.zones.front().crossing.in);
        zoneCars.push_back(
            {.car = slot.car,
             .fromEdge = zonePass.fromEdge,
             .track = pathStretch(slot.agent->path, car.stations, trackFrom,
                                  crossing.out + kCarHalfSize.x),
             .toLine = car.toLine,
             .speed = car.speed,
             .minor = zonePass.fromEdge && zones_.rankOf(*zonePass.fromEdge) < topRank,
             .asking = pass.asking,
             .committed = isCommitted(pass),
             .near = at.place == 0 || nearZone(toZoneLine, car.speed),
             .inside = car.rear >= trackFrom,
             .askedAt = pass.askedAt,
             .stoodAtLine = pass.stoodAtLine,
             .waited = pass.asking ? static_cast<int>(std::min<std::uint64_t>(
                                         step_ - pass.askedAt, kJunctionWatchdogSteps))
                                   : 0,
             .wayClear = !car.wayBlocker});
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

std::optional<Vec2> Traffic::wayBlocker(const Slot& slot, const PhysicsWorld& physics,
                                        const Cars& cars, const TrafficSurroundings& around,
                                        const CarStep& car) {
    const TrafficAgent& agent = *slot.agent;
    // A corridor as if the car stood with its front bumper at the first
    // zone's edge. It reaches kExitRoom past the group's far edge.
    const float in = car.zones.front().crossing.in;
    const float out = car.zones[car.group - 1].crossing.out;
    const float center = in - kCarHalfSize.x;
    const GapCorridor way(agent.path, pointAlongPath(agent.path, center),
                          {.from = center, .to = center}, (out - in) + kExitRoom);
    if (way.empty()) {
        return std::nullopt;
    }
    // Anyone on foot who stays on the way: they are on it now, and they
    // will still be on it in a moment (see personLater()). The player in a
    // car is that car.
    const auto stays = [&way](const TrafficPerson& person) {
        return way.gapTo(person.position, person.radius) &&
               way.gapTo(personLater(person.position, person.velocity), person.radius);
    };
    if (!around.playerCar && stays(around.player)) {
        return around.player.position;
    }
    for (const TrafficPerson& person : around.pedestrians) {
        if (stays(person)) {
            return person.position;
        }
    }
    // A car that stands or crawls on the way.
    nearbyCars_.clear();
    carGrid_.carsNear(way.bounds().grown(kGapCorridorHalfWidth + lengthOf(kCarHalfSize)),
                      nearbyCars_);
    for (const std::size_t i : nearbyCars_) {
        if (i == slot.car || cars.speed(physics, i) >= kExitCrawlSpeed) {
            continue;
        }
        const Vec2 at = cars.position(i);
        if (way.gapTo(TurnedBox{at, kCarHalfSize, cars.heading(i)})) {
            return at;
        }
    }
    return std::nullopt;
}

void Traffic::noteCrashes(const Cars& cars, const TrafficSurroundings& around) {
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
    // 1. The excuses run down, and the player and the pedestrians hand out
    // new ones (see kCrashExcuseSteps and kPedestrianCrashExcuseSteps).
    const std::optional<std::size_t> playerCar = around.playerCar;
    const std::optional<TurnedBox> playerBox =
        playerCar && cars.active(*playerCar) ? std::optional<TurnedBox>{touchBox(cars, *playerCar)}
                                             : std::nullopt;
    const auto touches = [](const TrafficPerson& person, const TurnedBox& box) {
        return circleTouchesBox(person.position, person.radius, box);
    };
    for (const std::size_t s : driving) {
        Slot& slot = slots_[s];
        slot.crashExcuseSteps = std::max(slot.crashExcuseSteps - 1, 0);
        const TurnedBox box = touchBox(cars, slot.car);
        const bool byPlayer =
            playerCar ? (playerBox && *playerCar != slot.car && boxTouchesBox(box, *playerBox))
                      : touches(around.player, box);
        const bool byPedestrian = std::ranges::any_of(
            around.pedestrians, [&](const TrafficPerson& person) { return touches(person, box); });
        if (byPlayer) {
            slot.crashExcuseSteps = kCrashExcuseSteps;
        } else if (byPedestrian) {
            // A short excuse. It never cuts a longer one the car has.
            slot.crashExcuseSteps = std::max(slot.crashExcuseSteps, kPedestrianCrashExcuseSteps);
        }
    }
    // 2. Every pair of AI cars that touch. Two cars whose centers are
    // farther apart than two half diagonals cannot touch.
    const float reach = 2.0F * (lengthOf(kCarHalfSize) + kTrafficTouchMargin);
    std::vector<std::pair<std::size_t, std::size_t>> touching; // slots
    for (std::size_t a = 0; a < driving.size(); ++a) {
        for (std::size_t b = a + 1; b < driving.size(); ++b) {
            const std::size_t i = slots_[driving[a]].car;
            const std::size_t j = slots_[driving[b]].car;
            if (distanceBetween(cars.position(i), cars.position(j)) <= reach &&
                boxTouchesBox(touchBox(cars, i), touchBox(cars, j))) {
                touching.emplace_back(driving[a], driving[b]);
            }
        }
    }
    if (!touching.empty()) {
        ++contactSteps_;
    }
    // 3. An excused car that touches another hands it a full excuse. Each
    // pass can only raise an excuse to full, so this ends.
    bool spread = true;
    while (spread) {
        spread = false;
        for (const auto& [a, b] : touching) {
            for (const auto& [from, to] : {std::pair{a, b}, std::pair{b, a}}) {
                if (slots_[from].crashExcuseSteps > 0 &&
                    slots_[to].crashExcuseSteps < kCrashExcuseSteps) {
                    slots_[to].crashExcuseSteps = kCrashExcuseSteps;
                    spread = true;
                }
            }
        }
    }
    // 4. The crashes: neither car is stranded, and neither is excused.
    // Every slot in `driving` has an agent. The lambda checks it again, so
    // that clang-tidy can see the optional is never read empty.
    const auto canCrash = [](const Slot& slot) {
        return slot.agent && !slot.agent->stranded && slot.crashExcuseSteps == 0;
    };
    for (const auto& [a, b] : touching) {
        const Slot& first = slots_[a];
        const Slot& second = slots_[b];
        if (canCrash(first) && canCrash(second)) {
            crashes_.emplace_back(std::min(first.car, second.car), std::max(first.car, second.car));
        }
    }
}

std::optional<std::size_t> Traffic::startCar(PhysicsWorld& physics, Cars& cars, std::size_t edge,
                                             float station, std::uint32_t seed) {
    const auto free =
        std::ranges::find_if(slots_, [&cars](const Slot& s) { return !cars.active(s.car); });
    if (free == slots_.end()) {
        return std::nullopt;
    }
    TrafficAgent agent = startAgent(routes_, edge, station, seed);
    if (agent.stranded) {
        return std::nullopt;
    }
    // The car stands on its path, facing along it.
    const Vec2 at = pointAlongPath(agent.path, agent.along);
    const Vec2 along = sub(pointAlongPath(agent.path, agent.along + 0.5F),
                           pointAlongPath(agent.path, agent.along - 0.5F));
    if (!cars.activate(physics, free->car, at, std::atan2(along.y, along.x), seed)) {
        return std::nullopt;
    }
    free->agent = std::move(agent);
    free->contactStepsLeft = 0;
    free->offLaneExcused = false;
    free->wait = {};
    free->pass = {};
    free->crashExcuseSteps = 0;
    return free->car;
}

std::optional<Obstacle> Traffic::nearestAhead(const Slot& slot, const Cars& cars,
                                              const TrafficSurroundings& around, Vec2 position,
                                              const CarMotion& now) {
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
    std::optional<Obstacle> nearest;
    const auto consider = [&nearest](std::optional<float> gap, Vec2 center) {
        if (gap && (!nearest || *gap < nearest->gap)) {
            nearest = Obstacle{.gap = *gap, .center = center};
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
        consider(corridor.gapTo(TurnedBox{at, kCarHalfSize, cars.heading(i)}), at);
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

bool Traffic::stranded(std::size_t car) const {
    const Slot* slot = slotOf(car);
    return slot != nullptr && slot->agent && slot->agent->stranded;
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
