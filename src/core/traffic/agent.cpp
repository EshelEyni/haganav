#include "core/traffic/agent.hpp"

#include "core/art/mulberry32.hpp"
#include "core/car.hpp"
#include "core/input.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/math.hpp"
#include "core/traffic/driver.hpp"
#include "core/traffic/path.hpp"
#include "core/traffic/routes.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInfinity = std::numeric_limits<float>::infinity();

// kStrandedHeadingDegrees in radians, the unit std::atan2 works in.
constexpr float kStrandedHeading = kStrandedHeadingDegrees * std::numbers::pi_v<float> / 180.0F;

// The path's direction at a point is measured over this far on each side.
constexpr float kDirectionReach = 0.5F; // meters

// A turn and a lane that together add less than this to the window add
// nothing real. That never happens on a proper map. If it did, the window
// could grow forever without getting longer, so the path ends there.
constexpr float kMinGrowth = 0.01F; // meters

// Adds `piece` to the end of the path. Its first point is the path's last
// point (routes.hpp joins its paths that way), so that point is not added
// twice. It keeps the lower of its two caps: then the car slows down before
// a turn, not in it.
void join(std::vector<PathPoint>& path, std::span<const PathPoint> piece) {
    if (piece.empty()) {
        return;
    }
    if (path.empty()) {
        path.assign(piece.begin(), piece.end());
        return;
    }
    path.back().maxSpeed = std::min(path.back().maxSpeed, piece.front().maxSpeed);
    path.insert(path.end(), std::next(piece.begin()), piece.end());
}

// Adds the turn into the next edge and that edge's lane to the end of the
// window. It gives false when there is no way on.
bool addNextLane(TrafficAgent& agent, const Routes& routes) {
    const std::size_t last = agent.lanesAhead.empty() ? agent.edge : agent.lanesAhead.back().edge;
    const std::optional<WayOn> way = pickWayOn(routes, last, agent.rng);
    if (!way) {
        return false;
    }
    const std::vector<PathPoint> turn = turnPath(routes, last, way->to, way->through);
    const std::vector<PathPoint> lane = lanePath(routes, way->to);
    if (turn.empty() || lane.empty()) {
        return false; // not reached: a picked way always has both
    }
    // The one-point lanes on the way have no path of their own. Each one
    // starts at the turn's point closest to the lane's middle point. The
    // search for each one starts where the one before it starts, so they
    // come in driving order.
    std::vector<std::size_t> starts; // an index into `turn` for each one-point lane
    std::size_t from = 0;
    for (const std::size_t onePoint : way->through) {
        const std::vector<PathPoint> middle = lanePath(routes, onePoint); // just one point
        if (middle.empty()) {
            return false; // not reached: turnPath() checked every lane on the way
        }
        const auto gap = [&](std::size_t j) {
            return lengthOf(sub(turn[j].point, middle.front().point));
        };
        std::size_t closest = from;
        for (std::size_t j = from + 1; j < turn.size(); ++j) {
            if (gap(j) < gap(closest)) {
                closest = j;
            }
        }
        starts.push_back(closest);
        from = closest;
    }
    // The turn starts at the path's last point. join() does not add that
    // point again, so turn[j] lands at agent.path[turnStart + j].
    const std::size_t turnStart = agent.path.empty() ? 0 : agent.path.size() - 1;
    join(agent.path, turn);
    for (std::size_t k = 0; k < starts.size(); ++k) {
        agent.lanesAhead.push_back({.edge = way->through[k], .firstPoint = turnStart + starts[k]});
    }
    // The turn's last point is the lane's first point.
    agent.lanesAhead.push_back({.edge = way->to, .firstPoint = agent.path.size() - 1});
    join(agent.path, lane);
    return true;
}

// Adds turns and lanes until the window reaches `wanted` meters past
// `along`, or the path ends.
void extendWindow(TrafficAgent& agent, const Routes& routes, float along, float wanted) {
    float length = pathLength(agent.path);
    while (!agent.pathEnds && length - along < wanted) {
        const float before = length;
        agent.pathEnds = !addNextLane(agent, routes);
        length = pathLength(agent.path);
        if (length - before < kMinGrowth) {
            agent.pathEnds = true;
        }
    }
}

// Drops the points more than kWindowBehind behind `along`. `stations` are
// the path's stations from pathStations(). It gives how far the path's start
// moved, so the caller can shift its own distances by that much.
float dropBehind(TrafficAgent& agent, std::span<const float> stations, float along) {
    // The first point to keep. The last two points always stay, so the path
    // keeps a direction even when the car is far past its end.
    const auto firstKept = std::ranges::lower_bound(stations, along - kWindowBehind);
    const std::size_t keepTwo = agent.path.size() >= 2 ? agent.path.size() - 2 : 0;
    const std::size_t dropped =
        std::min(static_cast<std::size_t>(std::distance(stations.begin(), firstKept)), keepTwo);
    if (dropped == 0) {
        return 0.0F;
    }
    agent.path.erase(agent.path.begin(),
                     std::next(agent.path.begin(), static_cast<std::ptrdiff_t>(dropped)));
    // The lane under a detour drops the same points (see TrafficAgent::lane).
    const std::size_t droppedLane = std::min(dropped, agent.lane.size());
    agent.lane.erase(agent.lane.begin(),
                     std::next(agent.lane.begin(), static_cast<std::ptrdiff_t>(droppedLane)));
    for (WindowLane& lane : agent.lanesAhead) {
        // A lane ahead starts ahead of the car, so its first point is never
        // dropped. The min() keeps the index from wrapping all the same.
        lane.firstPoint = lane.firstPoint - std::min(lane.firstPoint, dropped);
    }
    return stations[dropped];
}

// The stretch of the path where the car can be, a step after it was at
// `along`. See kSearchAhead.
PathRange searchAround(float along) {
    return {.from = along - kSearchBehind, .to = along + kSearchAhead};
}

// How far from its old spot leaveDetour() looks for the car on its lane. The
// lane under a detour is as long as the moved path, give or take a few
// meters in a bend.
constexpr float kLeaveSearch = 5.0F; // meters

// Gives up. It gives the input a stranded car holds from now on. A detour
// the car was on is over too. Only a new detour (detour.hpp) can bring it
// back onto its lane.
DriveInput strand(TrafficAgent& agent, StrandCause cause) {
    agent.stranded = true;
    agent.strandCause = cause;
    agent.detourEnd.reset();
    agent.lane.clear();
    return kHoldStop;
}

} // namespace

TrafficAgent startAgent(const Routes& routes, std::size_t edge, float station, std::uint32_t seed) {
    TrafficAgent agent;
    agent.edge = edge;
    agent.rng = Mulberry32(seed);
    agent.path = lanePath(routes, edge);
    const std::optional<LaneTrim> trim = routes.trim(edge);
    if (agent.path.empty() || !trim) {
        (void)strand(agent, StrandCause::BadInput); // no lane to follow
        return agent;
    }
    // The lane path starts trim->start meters along the lane.
    const float laneLength = pathLength(agent.path);
    const float along =
        std::isfinite(station) ? std::clamp(station - trim->start, 0.0F, laneLength) : 0.0F;
    const float moved = dropBehind(agent, pathStations(agent.path), along);
    agent.along = along - moved;
    extendWindow(agent, routes, agent.along, kMinWindowAhead);
    return agent;
}

void growWindow(TrafficAgent& agent, const Routes& routes, float ahead) {
    if (!agent.stranded) {
        extendWindow(agent, routes, agent.along, ahead);
    }
}

DriveInput stepAgent(TrafficAgent& agent, const Routes& routes, const CarMotion& now, Vec2 position,
                     float stopDistance) {
    if (agent.stranded) {
        return kHoldStop;
    }
    // Look for the car only near its last spot. closestOnPath() also gives
    // std::nullopt for a position that is not finite, and for a path with
    // no direction.
    const std::optional<PathProjection> here =
        closestOnPath(agent.path, position, searchAround(agent.along));
    if (!here || !isFinite(now.velocity) || !std::isfinite(now.heading)) {
        return strand(agent, StrandCause::BadInput); // nothing the car can follow
    }

    // 1. Move on to each lane the car has reached.
    const std::vector<float> stations = pathStations(agent.path);
    while (!agent.lanesAhead.empty() &&
           stations[agent.lanesAhead.front().firstPoint] <= here->distance) {
        agent.edge = agent.lanesAhead.front().edge;
        agent.lanesAhead.erase(agent.lanesAhead.begin());
    }

    // 2. Drop the path behind the car, and grow it ahead. A detour's end
    // moves back with the path. Once the car is past it, the detour is over.
    const float dropped = dropBehind(agent, stations, here->distance);
    const float along = here->distance - dropped;
    agent.along = along;
    if (agent.detourEnd) {
        *agent.detourEnd -= dropped;
        if (along >= *agent.detourEnd) {
            agent.detourEnd.reset();
            agent.lane.clear();
        }
    }
    const float speed = std::max(forwardSpeed(now.velocity, now.heading), 0.0F);
    const float wanted =
        std::max(kMinWindowAhead, kWindowAheadBase + (kWindowAheadPerSpeed * speed));
    extendWindow(agent, routes, along, wanted);

    // 3. Drive. When the path ends, the car stops at its end too.
    float stop = stopDistance;
    float endGap = kInfinity; // from the front bumper to the path's end
    if (agent.pathEnds) {
        endGap = pathLength(agent.path) - along - kCarHalfSize.x;
        // std::min(a, b) gives b only when b < a, and any test with a NaN
        // is false. So with `stop` first, a NaN stopDistance stays NaN, and
        // the driver then holds the car still.
        stop = std::min(stop, endGap);
    }
    // The driver looks for the car near the same spot, so it follows the
    // same part of the path.
    const DriverCommand command = drivePath(now, position, agent.path, stop, searchAround(along));
    agent.lateralError = command.lateralError;

    // 4. Give up when the car is off its lane, or stuck at the end of it.
    // The distance to the car's spot is its sideways error. Or it is more,
    // when the car moved past the search: then the spot is the search's end.
    const bool offLane = lengthOf(sub(position, here->point)) > kStrandedOffset;
    const bool turnedAway = headingError(agent.path, along, now.heading) > kStrandedHeading;
    const bool stoppedAtEnd = endGap <= stopDistance && endGap < kStrandedEndGap &&
                              lengthOf(now.velocity) <= kCarStopSpeed;
    if (offLane) {
        return strand(agent, StrandCause::OffPath);
    }
    if (turnedAway) {
        return strand(agent, StrandCause::TurnedAway);
    }
    if (stoppedAtEnd) {
        return strand(agent, StrandCause::DeadEnd);
    }
    return command.input;
}

float headingError(std::span<const PathPoint> path, float along, float heading) {
    const Vec2 direction = sub(pointAlongPath(path, along + kDirectionReach),
                               pointAlongPath(path, along - kDirectionReach));
    const Vec2 nose{std::cos(heading), std::sin(heading)};
    const float cross = (direction.x * nose.y) - (direction.y * nose.x);
    return std::abs(std::atan2(cross, dot(direction, nose)));
}

void takeDetour(TrafficAgent& agent, std::vector<PathPoint> moved, float end) {
    // std::exchange() puts `moved` into agent.path and gives back the path
    // that was there. No point is copied.
    agent.lane = std::exchange(agent.path, std::move(moved));
    agent.detourEnd = end;
    agent.lateralError = 0.0F;
}

void leaveDetour(TrafficAgent& agent, Vec2 position) {
    if (!agent.detourEnd || agent.lane.empty() || agent.lane.size() > agent.path.size()) {
        return;
    }
    // The path's point just past the car. The same index in the lane's path
    // tells where the car is there: the points match one to one, but the
    // stations do not. In a bend, the moved path is longer or shorter.
    const std::vector<float> stations = pathStations(agent.path);
    const auto next = std::ranges::lower_bound(stations, agent.along);
    const auto index = static_cast<std::size_t>(std::distance(stations.begin(), next));

    // The lane's own points, and after them the ones the path added since.
    // A turn that was added may have lowered the speed cap where it joins.
    std::vector<PathPoint> path = std::move(agent.lane);
    const std::size_t joint = path.size() - 1;
    path[joint].maxSpeed = std::min(path[joint].maxSpeed, agent.path[joint].maxSpeed);
    path.insert(path.end(), std::next(agent.path.begin(), static_cast<std::ptrdiff_t>(joint) + 1),
                agent.path.end());
    agent.path = std::move(path);

    const std::vector<float> laneStations = pathStations(agent.path);
    agent.along = laneStations[std::min(index, laneStations.size() - 1)];
    const std::optional<PathProjection> here =
        closestOnPath(agent.path, position,
                      {.from = agent.along - kLeaveSearch, .to = agent.along + kLeaveSearch});
    if (here) {
        agent.along = here->distance;
        agent.lateralError = here->lateralError;
    }
    (void)strand(agent, StrandCause::GaveUp);
}

void trackBackward(TrafficAgent& agent, Vec2 position) {
    // The search of stepAgent(), turned around: a car that backs up moves
    // back along the path, not on.
    const std::optional<PathProjection> here =
        closestOnPath(agent.path, position,
                      {.from = agent.along - kSearchAhead, .to = agent.along + kSearchBehind});
    if (here) {
        agent.along = here->distance;
        agent.lateralError = here->lateralError;
    }
}

} // namespace haganav::core
