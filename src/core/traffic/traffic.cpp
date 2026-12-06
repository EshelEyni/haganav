#include "core/traffic/traffic.hpp"

#include "core/car.hpp"
#include "core/cars.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/spawn_ring.hpp"
#include "core/traffic/agent.hpp"
#include "core/traffic/gap.hpp"
#include "core/traffic/lanes.hpp"
#include "core/traffic/routes.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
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
    : routes_(map, buildLanes(map, parked, kCarHalfSize)), spawnLines_(findSpawnLines(routes_)),
      nodes_(nodeGrid(map.graph.nodes)),
      carGrid_(GrowingBox{map.city.boundsMin, map.city.boundsMax}) {
    slots_.reserve(pool.size());
    for (const std::size_t car : pool) {
        slots_.push_back(Slot{.car = car});
    }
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

void Traffic::afterStep(const PhysicsWorld& physics, const Cars& cars) {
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
    const auto isBlocked = [this, &cars, &around](Vec2 p) {
        return nearNode(p) || crowded(cars, around, p);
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
    }
}

void Traffic::drive(const PhysicsWorld& physics, const Cars& cars,
                    const TrafficSurroundings& around, std::vector<Cars::Driver>& drivers) {
    // Cars moved in the last step, and some appeared or left just now.
    carGrid_.update(cars);
    for (Slot& slot : slots_) {
        if (!slot.agent) {
            continue;
        }
        // The agent sees the car as its body is now, before the step.
        const CarMotion now{.velocity = cars.velocity(physics, slot.car),
                            .heading = cars.heading(slot.car),
                            .turnRate = physics.angularVelocity(cars.body(slot.car))};
        const Vec2 position = cars.position(slot.car);
        const std::optional<Obstacle> ahead = nearestAhead(slot, cars, around, position, now);
        noteWait(slot.wait, lengthOf(now.velocity) <= kCarStopSpeed, ahead);
        // The car must always be able to stop kStandstillGap short of the
        // obstacle. A gap shorter than that gives a stop distance below
        // zero: the driver then stops as fast as it can.
        const float stopDistance = ahead ? ahead->gap - kStandstillGap : kNoStop;
        const DriveInput input = stepAgent(*slot.agent, routes_, now, position, stopDistance);
        drivers.push_back({.car = slot.car, .input = input});
    }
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
