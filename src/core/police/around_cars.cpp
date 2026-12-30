#include "core/police/around_cars.hpp"

#include "core/map/mesh_helpers.hpp" // sub, lengthOf
#include "core/police/trail.hpp"     // stripBetween(), stripIsFree()

#include <algorithm>
#include <limits>

namespace haganav::core {

namespace {

constexpr float kFar = std::numeric_limits<float>::infinity();

// Somebody who leans on a car may sink a little into it. The strip of their way is
// this much narrower on each side, so the car they lean on does not block it.
// It is the same 3 cm as for walls (kOfficerStripWidth).
constexpr float kLeanSlack = 0.03F; // meters

// A turn lies this much farther from its own car than the way has to. In a gap
// that is just wide enough, it may be this much closer to the other car.
constexpr float kTurnSlack = kCarTurnDistance - kCarPassDistance; // meters

float distanceBetween(Vec2 a, Vec2 b) {
    return lengthOf(sub(b, a));
}

// A car that may be in the way.
struct Obstacle {
    TurnedBox box;
    // The center of the officer must stay this far away from it.
    float room = kCarPassDistance;
};

// `car` as an obstacle on a way from `from` to `to`, or std::nullopt if it does
// not matter there.
std::optional<Obstacle> obstacleFor(const TurnedBox& car, Vec2 from, Vec2 to) {
    if (!(distanceBetween(car.center, from) <= kCarsInWayReach)) {
        return std::nullopt;
    }
    const float closest = std::min(distanceToBox(from, car), distanceToBox(to, car));
    // Written this way, a distance that is NaN skips the car too.
    if (!(closest > 0.0F)) {
        return std::nullopt;
    }
    return Obstacle{.box = car, .room = std::clamp(closest - kLeanSlack, 0.0F, kCarPassDistance)};
}

// The cars that matter for a way from `from` to `to`.
std::vector<Obstacle> obstaclesFor(std::span<const TurnedBox> cars, Vec2 from, Vec2 to) {
    std::vector<Obstacle> obstacles;
    for (const TurnedBox& car : cars) {
        if (const std::optional<Obstacle> obstacle = obstacleFor(car, from, to)) {
            obstacles.push_back(*obstacle);
        }
    }
    return obstacles;
}

bool blocks(const Obstacle& car, Vec2 from, Vec2 to) {
    // A cheap first test with two circles. Most cars are nowhere near.
    const float carReach = car.box.halfSize.x + car.box.halfSize.y + car.room;
    if (distanceBetween(lerp(from, to, 0.5F), car.box.center) >
        (distanceBetween(from, to) / 2.0F) + carReach) {
        return false;
    }
    // The strip has no round end. So a turn at the corner of one car could lie
    // too close to another car that the strip just misses.
    if (distanceToBox(to, car.box) < car.room - kTurnSlack) {
        return true;
    }
    return boxTouchesBox(stripBetween(from, to, 2.0F * car.room), car.box);
}

bool blocked(std::span<const Obstacle> cars, Vec2 from, Vec2 to) {
    return std::ranges::any_of(cars,
                               [from, to](const Obstacle& car) { return blocks(car, from, to); });
}

// A place where the way may turn, and the shortest way there so far.
struct Spot {
    Vec2 at;
    float length = kFar;
    std::size_t before = 0; // the spot before this one on that way
    bool done = false;      // no shorter way can come
};

// The shortest way around `cars`, with the A* algorithm ("A star"). It always
// goes on from the spot where the way so far, plus the straight line to the
// goal, is shortest. So it looks at few spots that lead the wrong way.
std::optional<WayAround> shortestWay(const CollisionMap& solids, std::span<const Obstacle> cars,
                                     Vec2 from, Vec2 goal) {
    constexpr std::size_t kGoal = 1; // its place in the list. The start is at 0.
    std::vector<Spot> spots{{.at = from, .length = 0.0F}, {.at = goal}};
    for (const Obstacle& car : cars) {
        TurnedBox around = car.box;
        around.halfSize.x += kCarTurnDistance;
        around.halfSize.y += kCarTurnDistance;
        for (const Vec2 corner : boxCorners(around)) {
            spots.push_back({.at = corner});
        }
    }
    const auto wholeWay = [goal](const Spot& spot) {
        return spot.done ? kFar : spot.length + distanceBetween(spot.at, goal);
    };
    while (!spots[kGoal].done) {
        const auto next = std::ranges::min_element(spots, {}, wholeWay);
        if (wholeWay(*next) == kFar) {
            return std::nullopt; // no other spot can be reached
        }
        next->done = true;
        for (Spot& spot : spots) {
            const float length = next->length + distanceBetween(next->at, spot.at);
            // The free way comes last, because that test takes the most time.
            if (!spot.done && length < spot.length && !blocked(cars, next->at, spot.at) &&
                stripIsFree(solids, next->at, spot.at)) {
                spot.length = length;
                spot.before = static_cast<std::size_t>(next - spots.begin());
            }
        }
    }
    WayAround way{.turns = {}, .length = spots[kGoal].length};
    for (std::size_t i = spots[kGoal].before; i != 0; i = spots[i].before) {
        way.turns.push_back(spots[i].at);
    }
    std::ranges::reverse(way.turns); // it was collected from the goal back
    return way;
}

// The first car that blocks a part of the way, or null.
const Obstacle* firstOnWay(std::span<const Obstacle> cars, const WayAround& way, Vec2 from,
                           Vec2 goal) {
    for (std::size_t i = 0; i <= way.turns.size(); ++i) {
        const Vec2 to = i < way.turns.size() ? way.turns[i] : goal;
        for (const Obstacle& car : cars) {
            if (blocks(car, from, to)) {
                return &car;
            }
        }
        from = to;
    }
    return nullptr;
}

} // namespace

bool carInWay(std::span<const TurnedBox> cars, Vec2 from, Vec2 to) {
    return std::ranges::any_of(cars, [from, to](const TurnedBox& car) {
        const std::optional<Obstacle> obstacle = obstacleFor(car, from, to);
        return obstacle && blocks(*obstacle, from, to);
    });
}

bool carCovers(std::span<const TurnedBox> cars, Vec2 spot) {
    return std::ranges::any_of(cars, [spot](const TurnedBox& car) {
        return distanceToBox(spot, car) < kPedestrianRadius - kLeanSlack;
    });
}

std::optional<WayAround> wayAroundCars(const CollisionMap& solids, std::span<const TurnedBox> cars,
                                       Vec2 from, Vec2 goal) {
    if (!isFinite(from) || !isFinite(goal)) {
        return std::nullopt;
    }
    const std::vector<Obstacle> obstacles = obstaclesFor(cars, from, goal);
    // Start with the car on the straight line. Each time the way hits one more
    // car, look for the shortest way around that one too. So the cars that are
    // not in the way cost next to nothing. Once the way hits no car, it is the
    // shortest one: more cars could only make it longer.
    // With walls that is not quite true. The corner of one more car could be the
    // only place to turn at the end of a wall. That is rare, and not worth a
    // search around every car.
    std::vector<Obstacle> inWay;
    const Obstacle* hit = firstOnWay(obstacles, {}, from, goal);
    while (inWay.size() < kMaxCarsAround) {
        if (hit != nullptr) {
            inWay.push_back(*hit);
        }
        std::optional<WayAround> way = shortestWay(solids, inWay, from, goal);
        if (!way) {
            return std::nullopt;
        }
        hit = firstOnWay(obstacles, *way, from, goal);
        if (hit == nullptr) {
            return way;
        }
    }
    return std::nullopt;
}

std::optional<Vec2> nextTurnAroundCars(const CollisionMap& solids, std::span<const TurnedBox> cars,
                                       Vec2 from, Vec2 goal, std::optional<Vec2> turn) {
    const std::optional<WayAround> best = wayAroundCars(solids, cars, from, goal);
    if (!best || best->turns.empty()) {
        return std::nullopt;
    }
    const Vec2 bestTurn = best->turns.front();
    if (!turn || carCovers(cars, *turn) || carInWay(cars, from, *turn) ||
        !stripIsFree(solids, from, *turn)) {
        return bestTurn;
    }
    const std::optional<WayAround> onward = wayAroundCars(solids, cars, *turn, goal);
    if (!onward) {
        return bestTurn;
    }
    // The best way may just skip the old turn, because the officer is nearly
    // past it. That is the same side of the car, so there is nothing to keep.
    const bool sameSide = std::ranges::any_of(
        onward->turns, [bestTurn](Vec2 later) { return distanceBetween(later, bestTurn) <= 0.0F; });
    const float length = distanceBetween(from, *turn) + onward->length;
    return sameSide || length > best->length + kOtherWayGain ? bestTurn : *turn;
}

} // namespace haganav::core
