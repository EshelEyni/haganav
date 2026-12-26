#include "core/people/walker.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/mesh_helpers.hpp" // add, sub, scaled, dot, lengthOf, leftOf
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/walk_network.hpp"
#include "core/player.hpp" // turnToward()
#include "core/walk_cycle.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kTwoPi = 2.0F * std::numbers::pi_v<float>;

// A step passes this many nodes at most. Only links shorter than a step
// could pass more. Then the rest of the step is dropped, so a broken
// network can never trap the walker in an endless loop.
constexpr int kMaxNodesPerStep = 8;

// A waiting person closer than this to their place stands still.
constexpr float kStandStill = 0.01F; // meters

// A scared person looks past this many nodes at most. Many links are only a
// few centimeters long, so kFleeLookAhead alone would not be a limit.
constexpr int kMaxNodesAhead = 6;

// A way that ends less than this much farther from the danger is not worth
// the run. It also keeps the rounding of the floats out of the choice.
constexpr float kWorthTheRun = 0.5F; // meters

// A way may come this much closer to the danger at first, as at a corner. But
// it may never cut the distance to the danger by more than half. Otherwise a
// way right past a gun 1 m ahead would not be too close.
constexpr float kCloserAtFirst = 1.0F; // meters

// A person closer than this to a threat's path counts as right on it.
constexpr float kOnPath = 0.05F; // meters

// ---- small geometry ---------------------------------------------------------

Vec2 negated(Vec2 v) {
    return {-v.x, -v.y};
}

// A quarter turn clockwise: to the right of v.
Vec2 rightOf(Vec2 v) {
    return {v.y, -v.x};
}

// Positive when b points counter-clockwise from a (b is on a's left).
float crossProduct(Vec2 a, Vec2 b) {
    return (a.x * b.y) - (a.y * b.x);
}

float angleOf(Vec2 v) {
    return std::atan2(v.y, v.x);
}

// The step from the line to the person's place: kKeepRight long, at `angle`.
Vec2 sideStep(float angle) {
    return {kKeepRight * std::cos(angle), kKeepRight * std::sin(angle)};
}

// Turns angle `from` toward `to` by at most `maxTurn` radians, the short way
// round. The result is between -pi and pi.
float turnAngle(float from, float to, float maxTurn) {
    // std::remainder takes away the whole turns, so the turn left to do is
    // never more than half a circle.
    const float turn = std::remainder(to - from, kTwoPi);
    if (!(std::abs(turn) > maxTurn)) {
        return to;
    }
    return std::remainder(from + std::copysign(maxTurn, turn), kTwoPi);
}

// v made no longer than `maxLength`. A broken v (NaN) becomes zero.
Vec2 capped(Vec2 v, float maxLength) {
    const float length = lengthOf(v);
    if (!std::isfinite(length)) {
        return {};
    }
    return length > maxLength ? scaled(v, maxLength / length) : v;
}

// ---- links ------------------------------------------------------------------

// A spot on a link: the point at a station, and the way the link runs there.
struct LinkSpot {
    Vec2 point;
    Vec2 direction; // one meter long, toward the link's last point. Zero if unknown.
};

// The spot at `station` on `link`. A station past an end gives that end.
LinkSpot spotOn(const WalkLink& link, float station) {
    const std::vector<Vec2>& points = link.points;
    if (points.empty()) {
        return {};
    }
    LinkSpot spot{points.front(), {}};
    float start = 0.0F; // the station where segment i starts
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        const Vec2 along = sub(points[i + 1], points[i]);
        const float length = lengthOf(along);
        if (!(length > 0.0F)) {
            continue; // a repeated point has no direction
        }
        const float t = (station - start) / length;
        spot = {lerp(points[i], points[i + 1], std::clamp(t, 0.0F, 1.0F)),
                scaled(along, 1.0F / length)};
        if (t <= 1.0F) {
            return spot;
        }
        start += length;
    }
    return spot;
}

// How close the part of `link` between stations `low` and `high` comes to
// `target`. It is exact, because a look every few meters could miss a gun that
// stands between two looks.
float closestApproach(const WalkLink& link, float low, float high, Vec2 target) {
    // The start counts too, also when the part has no length.
    float closest = lengthOf(sub(spotOn(link, low).point, target));
    const std::vector<Vec2>& points = link.points;
    float start = 0.0F; // the station where segment i starts
    for (std::size_t i = 0; i + 1 < points.size() && start <= high; ++i) {
        const Vec2 along = sub(points[i + 1], points[i]);
        const float length = lengthOf(along);
        if (length > 0.0F && start + length >= low) {
            // The station of the point closest to the target, on this segment
            // and between `low` and `high`.
            const float first = std::max(low - start, 0.0F);
            const float last = std::max(std::min(high - start, length), first);
            const float nearest = dot(sub(target, points[i]), along) / length;
            const float t = std::clamp(nearest, first, last) / length;
            closest = std::min(closest, lengthOf(sub(lerp(points[i], points[i + 1], t), target)));
        }
        start += length;
    }
    return closest;
}

// The way the person walks at their station: along the link, or against it.
Vec2 travelOf(const Walker& walker, const WalkLink& link) {
    const Vec2 direction = spotOn(link, walker.station).direction;
    return walker.forward ? direction : negated(direction);
}

// The node at the end the person walks toward.
std::size_t nodeAhead(const Walker& walker, const WalkLink& link) {
    return walker.forward ? link.to : link.from;
}

// Picks the link to take at `node`, at random. It is never `current`,
// unless no other link meets there: then the person turns back.
std::size_t pickNext(const WalkNetwork& network, std::size_t node, std::size_t current,
                     Mulberry32& rng) {
    const std::span<const std::size_t> links = network.linksAt(node);
    const auto others = static_cast<std::size_t>(
        std::ranges::count_if(links, [current](std::size_t link) { return link != current; }));
    if (others == 0) {
        return current; // a dead end
    }
    std::size_t pick = rng.below(others);
    for (const std::size_t link : links) {
        if (link != current) {
            if (pick == 0) {
                return link;
            }
            --pick;
        }
    }
    return current; // never reached: `pick` is below the number of others
}

// One way out for a scared person: along `link` from `station`, forward or
// back, and `meters` of the look-ahead are left.
struct WayOut {
    std::size_t link = 0;
    float station = 0.0F;
    bool forward = true;
    float meters = kFleeLookAhead;
    int nodes = 0; // the nodes passed so far
};

// The way that starts at `node` and follows link `index`.
WayOut wayFrom(const WalkNetwork& network, std::size_t node, std::size_t index) {
    const WalkLink& link = network.links()[index];
    const bool forward = link.from == node;
    return {.link = index, .station = forward ? 0.0F : link.length, .forward = forward};
}

// How far from `danger` a person can get who starts with `first` and runs
// kFleeLookAhead meters, or less. It tries every sidewalk and corner past
// the first link. A crossing counts only as the first link: farther on, it
// may not be clear.
// A way that comes too close to the danger anywhere (see kCloserAtFirst) does
// not count. Without this rule, a street that leads right past the danger
// could win.
float farthestFrom(Vec2 danger, const WalkNetwork& network, const WayOut& first) {
    const std::span<const WalkLink> links = network.links();
    const auto distanceAt = [&](const WayOut& way, float ahead) {
        const float station = way.forward ? way.station + ahead : way.station - ahead;
        return lengthOf(sub(spotOn(links[way.link], station).point, danger));
    };
    const float here = distanceAt(first, 0.0F);
    const float tooClose = here - std::min(kCloserAtFirst, here / 2.0F);
    float farthest = here;
    // The ways still to try. A loop with a list does the work of a function
    // that calls itself, and it can never run out of stack.
    std::vector<WayOut> ways{first};
    while (!ways.empty()) {
        const WayOut way = ways.back();
        ways.pop_back();
        const WalkLink& link = links[way.link];
        const float left = std::max(way.forward ? link.length - way.station : way.station, 0.0F);
        const float run = std::min(left, way.meters);
        const float low = way.forward ? way.station : way.station - run;
        if (!(closestApproach(link, low, low + run, danger) >= tooClose)) {
            continue;
        }
        farthest = std::max(farthest, distanceAt(way, run));
        if (left >= way.meters || way.nodes >= kMaxNodesAhead) {
            continue; // the look-ahead ends on this link
        }
        const std::size_t node = way.forward ? link.to : link.from;
        for (const std::size_t next : network.linksAt(node)) {
            if (next != way.link && links[next].kind != WalkLinkKind::Crossing) {
                WayOut onward = wayFrom(network, node, next);
                onward.meters = way.meters - left;
                onward.nodes = way.nodes + 1;
                ways.push_back(onward);
            }
        }
    }
    return farthest;
}

// The link at `node` that leads farthest from `danger`, or nullopt if none
// leads away from it. The link the person came along counts too. It mostly
// loses, because the danger is behind them.
// `crossings` = false leaves the crossings out.
std::optional<std::size_t> pickEscape(const WalkNetwork& network, std::size_t node, Vec2 danger,
                                      bool crossings) {
    if (node >= network.nodes().size()) {
        return std::nullopt; // a broken link leads to no node
    }
    std::optional<std::size_t> best;
    float farthest = lengthOf(sub(network.nodes()[node], danger)) + kWorthTheRun;
    for (const std::size_t index : network.linksAt(node)) {
        if (!crossings && network.links()[index].kind == WalkLinkKind::Crossing) {
            continue;
        }
        const float distance = farthestFrom(danger, network, wayFrom(network, node, index));
        if (distance > farthest) {
            best = index;
            farthest = distance;
        }
    }
    return best;
}

// True while the person runs from a danger.
bool flees(const Walker& walker) {
    return walker.fleeTimer > 0.0F;
}

// Puts the person at the start of link `index`, at `node`, walking away
// from it.
void enterLink(Walker& walker, const WalkLink& link, std::size_t index, std::size_t node) {
    walker.link = index;
    walker.forward = link.from == node;
    walker.station = walker.forward ? 0.0F : link.length;
}

// The state for walking on `link`: Cross on a crossing, Walk elsewhere.
WalkerState walkStateOn(const WalkLink& link) {
    return link.kind == WalkLinkKind::Crossing ? WalkerState::Cross : WalkerState::Walk;
}

// Moves the person's station `distance` meters along the network. At each
// node it picks the next link. Before a crossing it stops and waits. A scared
// person stops at a node where every link leads toward the danger.
void walkAlong(Walker& walker, const WalkNetwork& network, float distance, Mulberry32& rng) {
    const std::span<const WalkLink> links = network.links();
    for (int node = 0; node < kMaxNodesPerStep; ++node) {
        const WalkLink& link = links[walker.link];
        const float left =
            std::max(walker.forward ? link.length - walker.station : walker.station, 0.0F);
        if (distance <= left) {
            walker.station += walker.forward ? distance : -distance;
            return;
        }
        distance -= left;
        const std::size_t at = nodeAhead(walker, link);
        const std::optional<std::size_t> next =
            flees(walker) ? pickEscape(network, at, walker.danger, true)
                          : std::optional(pickNext(network, at, walker.link, rng));
        if (!next) {
            // Cornered. They stand at the node, and look again in each step.
            // They stand on purpose, so they are not stuck.
            walker.station = walker.forward ? link.length : 0.0F;
            walker.stuckTimer = 0.0F;
            return;
        }
        enterLink(walker, links[*next], *next, at);
        walker.state = walkStateOn(links[*next]);
        if (walker.state == WalkerState::Cross) {
            walker.state = WalkerState::WaitToCross; // stop at the curb first
            walker.timer = 0.0F;
            return;
        }
    }
}

// ---- states -----------------------------------------------------------------

// The way to step away from the closest threat, or nullopt if no threat is
// close. `heading` is the way the person faces. It breaks the tie when the
// person stands right on a threat's path: they step the way they face.
std::optional<Vec2> dodgeAway(std::span<const Threat> threats, Vec2 position, Vec2 heading) {
    std::optional<Vec2> away;
    float closestGap = std::numeric_limits<float>::infinity();
    for (const Threat& threat : threats) {
        const float speed = lengthOf(threat.velocity);
        // A threat with a NaN or an endless number is skipped, so it can
        // never make the person run off for good.
        if (!isFinite(threat.position) || !std::isfinite(speed) || !std::isfinite(threat.radius) ||
            !(speed >= kMinThreatSpeed)) {
            continue;
        }
        const Vec2 path = scaled(threat.velocity, 1.0F / speed); // one meter long
        const Vec2 toPerson = sub(position, threat.position);
        // The threat's center is closest to the person after t seconds. A
        // threat that drives away is closest now (t = 0).
        const float t = std::clamp(dot(toPerson, path) / speed, 0.0F, kDodgeLookAhead);
        const float closest = lengthOf(sub(toPerson, scaled(threat.velocity, t)));
        const float gap = closest - threat.radius - kPedestrianRadius - kDodgeMargin;
        if (!(gap < 0.0F) || !(gap < closestGap)) {
            continue; // not close, or not the closest
        }
        closestGap = gap;
        // Sideways from the path, on the person's side of it.
        const Vec2 left = leftOf(path);
        const float offset = crossProduct(path, toPerson); // > 0: the person is on its left
        const bool goLeft = std::abs(offset) > kOnPath ? offset > 0.0F : dot(left, heading) >= 0.0F;
        away = goLeft ? left : negated(left);
    }
    return away;
}

// Turns a scared person round if the way back leads away from the danger
// better than the way they go. Only in the states that move along a link: in
// WaitToCross they choose a link instead (see chooseAtCrossing()).
void turnFromDanger(Walker& walker, const WalkNetwork& network) {
    const bool moves = walker.state == WalkerState::Walk || walker.state == WalkerState::Cross;
    if (!moves || walker.link >= network.links().size()) {
        return;
    }
    const WayOut ahead{.link = walker.link, .station = walker.station, .forward = walker.forward};
    WayOut back = ahead;
    back.forward = !ahead.forward;
    if (farthestFrom(walker.danger, network, back) > farthestFrom(walker.danger, network, ahead)) {
        walker.forward = !walker.forward;
    }
}

// Counts down the time a scared person still runs, and starts it again when
// they hear a new danger.
void hearDanger(Walker& walker, const WalkNetwork& network, std::optional<Vec2> danger, float dt) {
    walker.fleeTimer = std::max(walker.fleeTimer - dt, 0.0F);
    if (!danger || !isFinite(*danger)) {
        return;
    }
    const bool same = flees(walker) && lengthOf(sub(*danger, walker.danger)) <= kSameDangerDistance;
    walker.fleeTimer = kFleeSeconds;
    if (!same) {
        walker.danger = *danger;
        turnFromDanger(walker, network);
    }
}

// What a scared person who waits at a crossing does next.
enum class AtCrossing : std::uint8_t {
    Cross, // the crossing is clear and leads away: cross it, as anyone does
    Stay,  // stand at the curb
    Leave, // they turned to another link, and walk on along that one
};

// Picks it. A scared person never runs onto a crossing that is not clear, or
// that leads toward the danger. Then they take a sidewalk or a corner that
// leads away, if there is one. Another crossing does not count: nobody has
// looked yet if that one is clear.
AtCrossing chooseAtCrossing(Walker& walker, const WalkNetwork& network, bool clear) {
    const std::span<const WalkLink> links = network.links();
    if (walker.link >= links.size()) {
        return AtCrossing::Stay;
    }
    const WalkLink& crossing = links[walker.link];
    // The node they stand at is the one behind them.
    const std::size_t node = walker.forward ? crossing.from : crossing.to;
    const float here = lengthOf(sub(spotOn(crossing, walker.station).point, walker.danger));
    const WayOut across = wayFrom(network, node, walker.link);
    if (clear && farthestFrom(walker.danger, network, across) > here + kWorthTheRun) {
        return AtCrossing::Cross;
    }
    const std::optional<std::size_t> escape = pickEscape(network, node, walker.danger, false);
    if (!escape) {
        return AtCrossing::Stay;
    }
    enterLink(walker, links[*escape], *escape, node);
    walker.state = WalkerState::Walk;
    walker.timer = 0.0F;
    return AtCrossing::Leave;
}

// Return: walks straight to the nearest network point. On arrival the
// person walks on from there.
Vec2 returnToNetwork(Walker& walker, const WalkNetwork& network, Vec2 position, float dt) {
    const std::optional<NetworkPoint> point = network.nearest(position, kReturnReach);
    if (!point) {
        return {}; // lost: stand still
    }
    const std::span<const WalkLink> links = network.links();
    const WalkLink& link = links[point->link];
    const LinkSpot spot = spotOn(link, point->station);
    bool forward = walker.forward;
    if (link.kind == WalkLinkKind::Crossing) {
        // Off a crossing, go to the nearer curb. Never stop in the road.
        forward = point->station >= link.length / 2.0F;
    } else if (point->link != walker.link) {
        // A new link: go on the way the person was going before.
        const Vec2 before = walker.link < links.size()
                                ? travelOf(walker, links[walker.link])
                                : Vec2{std::cos(walker.facing), std::sin(walker.facing)};
        forward = dot(spot.direction, before) >= 0.0F;
    }
    walker.link = point->link;
    walker.station = point->station;
    walker.forward = forward;

    const float side = angleOf(rightOf(forward ? spot.direction : negated(spot.direction)));
    const Vec2 toPlace = sub(add(spot.point, sideStep(side)), position);
    const float distance = lengthOf(toPlace);
    if (distance <= walker.speed * dt) {
        walker.state = walkStateOn(link);
        walker.timer = 0.0F;
        walker.side = side;
        return scaled(toPlace, 1.0F / dt); // the last bit of the way
    }
    return scaled(toPlace, walker.speed / distance);
}

// The velocity that keeps a person on a place that moves from `before` to
// `after` in this step. It has two parts. The first follows the place. The
// second closes the gap a push left, but no faster than kCatchUpSpeed.
// Without that cap a person would ask for a run back in every step, and a
// running player could not push them aside.
Vec2 followPlace(Vec2 before, Vec2 after, Vec2 position, float dt) {
    const Vec2 follow = scaled(sub(after, before), 1.0F / dt);
    const Vec2 catchUp = capped(scaled(sub(before, position), 1.0F / dt), kCatchUpSpeed);
    return add(follow, catchUp);
}

// Walk and Cross: moves along the link, and returns the velocity that keeps
// the person on their place.
Vec2 walkOn(Walker& walker, const WalkNetwork& network, Vec2 position, Mulberry32& rng, float dt) {
    // The place before the move. moveOnFoot() already checked that it exists.
    const Vec2 before = placeOf(walker, network).value_or(position);
    float speed = walker.speed;
    if (flees(walker)) {
        speed = kFleeSpeed;
    } else if (walker.state == WalkerState::Cross) {
        speed *= kCrossSpeedFactor;
    }
    const float distance = speed * dt;
    walkAlong(walker, network, distance, rng);
    // Turn the side step toward the right of the new way, a little each
    // meter. So a person rounds a bend.
    const WalkLink& link = network.links()[walker.link];
    walker.side = turnAngle(walker.side, angleOf(rightOf(travelOf(walker, link))),
                            kSideTurnPerMeter * distance);
    const Vec2 place = add(spotOn(link, walker.station).point, sideStep(walker.side));
    return followPlace(before, place, position, dt);
}

// Every state except Down and GetUp.
Vec2 moveOnFoot(Walker& walker, const WalkNetwork& network, Vec2 position,
                const WalkerSurroundings& around, Mulberry32& rng, float dt) {
    // A person far from their place was pushed. They walk back.
    const bool onLink = walker.state == WalkerState::Walk ||
                        walker.state == WalkerState::WaitToCross ||
                        walker.state == WalkerState::Cross;
    if (onLink) {
        const std::optional<Vec2> place = placeOf(walker, network);
        if (!place || lengthOf(sub(*place, position)) > kOffPlaceDistance) {
            walker.state = WalkerState::Return;
            walker.timer = 0.0F;
        }
    }

    const Vec2 heading{std::cos(walker.facing), std::sin(walker.facing)};
    if (const std::optional<Vec2> away = dodgeAway(around.threats, position, heading)) {
        if (walker.state != WalkerState::Dodge) {
            walker.state = WalkerState::Dodge;
            walker.timer = 0.0F;
        }
        walker.dodge = *away;
    } else if (walker.state == WalkerState::Dodge && walker.timer >= kMinDodgeSeconds) {
        walker.state = WalkerState::Return;
        walker.timer = 0.0F;
    }

    switch (walker.state) {
    case WalkerState::Dodge:
        walker.timer += dt;
        return scaled(walker.dodge, kPedestrianRunSpeed);
    case WalkerState::Return: {
        const Vec2 velocity = returnToNetwork(walker, network, position, dt);
        if (flees(walker) && walker.state == WalkerState::Walk) {
            turnFromDanger(walker, network); // back on a sidewalk: which way now?
        }
        return velocity;
    }
    case WalkerState::WaitToCross: {
        walker.timer += dt;
        bool mayCross = around.crossingClear;
        if (flees(walker)) {
            const AtCrossing choice = chooseAtCrossing(walker, network, mayCross);
            if (choice == AtCrossing::Leave) {
                return walkOn(walker, network, position, rng, dt);
            }
            mayCross = choice == AtCrossing::Cross;
        }
        if (!mayCross || walker.timer < kMinWaitSeconds) {
            const Vec2 place = placeOf(walker, network).value_or(position);
            return lengthOf(sub(place, position)) < kStandStill
                       ? Vec2{}
                       : followPlace(place, place, position, dt);
        }
        walker.state = WalkerState::Cross;
        walker.timer = 0.0F;
        return walkOn(walker, network, position, rng, dt);
    }
    default:
        return walkOn(walker, network, position, rng, dt);
    }
}

// True in the states where the person means to move along the network. In
// WaitToCross they stand still on purpose. A dodge is over in a moment, and
// a knocked person lies still.
bool wantsToMove(WalkerState state) {
    return state == WalkerState::Walk || state == WalkerState::Cross ||
           state == WalkerState::Return;
}

// Turns a stuck person back (see kStuckSeconds). The clock runs while the
// person wants to move but stays near `stuckAt`. Headway, or a state where
// they stand still on purpose, starts the clock again from where they are.
//
// Why turn back, and not walk around? The brain only knows the network
// lines, not the shape of what blocks them. The way back along the line is
// the one way it knows is free: the person just came along it.
void turnBackIfStuck(Walker& walker, const WalkNetwork& network, Vec2 position, float dt) {
    const bool nearSpot = lengthOf(sub(position, walker.stuckAt)) <= kStuckDistance;
    if (!wantsToMove(walker.state) || !nearSpot) {
        walker.stuckAt = position;
        walker.stuckTimer = 0.0F;
        return;
    }
    walker.stuckTimer += dt;
    if (walker.stuckTimer < kStuckSeconds) {
        return;
    }
    walker.stuckAt = position;
    walker.stuckTimer = 0.0F;
    // The same link, the other way. The side step turns round as they walk,
    // so they keep right again.
    walker.forward = !walker.forward;
    const std::span<const WalkLink> links = network.links();
    if (walker.state == WalkerState::Return && walker.link < links.size()) {
        // Return aims at one spot beside the line, and that spot may lie
        // under the very car that holds the person. Then they would never
        // get there. So they walk on at once, with their place on the side
        // of the line where they stand now.
        // On a crossing, Return heads for the nearer curb. After the turn,
        // the person crosses on to the far curb instead, because the way
        // to the near one is blocked.
        const WalkLink& link = links[walker.link];
        const Vec2 off = sub(position, spotOn(link, walker.station).point);
        if (lengthOf(off) > 0.0F) {
            walker.side = angleOf(off);
        }
        walker.state = walkStateOn(link);
        walker.timer = 0.0F;
    }
}

// Down and GetUp: the person lies still, then stands up.
void lieStill(Walker& walker, float dt) {
    walker.timer += dt;
    if (walker.state == WalkerState::Down && walker.timer >= kDownSeconds) {
        walker.state = WalkerState::GetUp;
        walker.timer = 0.0F;
    } else if (walker.state == WalkerState::GetUp && walker.timer >= kGetUpSeconds) {
        walker.state = WalkerState::Return;
        walker.timer = 0.0F;
    }
}

} // namespace

float walkSpeedOf(std::uint32_t seed) {
    // XOR flips the bits where kSpeedSeedMix has a 1. So this generator never
    // starts from the same number as one seeded with `seed` itself.
    Mulberry32 rng(seed ^ kSpeedSeedMix);
    return kPedestrianMinWalkSpeed + (kPedestrianWalkSpeedRange * rng.nextFloat());
}

Walker makeWalker(std::uint32_t seed, const WalkNetwork& network, std::size_t link, float station,
                  bool forward) {
    Walker walker;
    walker.speed = walkSpeedOf(seed);
    walker.link = link;
    walker.forward = forward;
    const std::span<const WalkLink> links = network.links();
    if (link >= links.size()) {
        return walker; // in Return: the first step finds the network
    }
    // std::clamp needs low <= high, so a broken negative length becomes 0.
    const float length = std::max(links[link].length, 0.0F);
    walker.station = std::isfinite(station) ? std::clamp(station, 0.0F, length) : 0.0F;
    walker.state = walkStateOn(links[link]);
    const Vec2 travel = travelOf(walker, links[link]);
    walker.facing = angleOf(travel);
    walker.side = angleOf(rightOf(travel));
    return walker;
}

std::optional<Vec2> placeOf(const Walker& walker, const WalkNetwork& network) {
    const std::span<const WalkLink> links = network.links();
    if (walker.link >= links.size()) {
        return std::nullopt;
    }
    return add(spotOn(links[walker.link], walker.station).point, sideStep(walker.side));
}

Vec2 stepWalker(Walker& walker, const WalkNetwork& network, Vec2 position,
                const WalkerSurroundings& around, Mulberry32& rng, float dt) {
    if (!isFinite(position) || !(dt > 0.0F) || !std::isfinite(dt)) {
        return {};
    }
    if (around.knocked && walker.state != WalkerState::Down) {
        // From GetUp, the fall starts at the height the person has reached,
        // so the figure does not jump. A knock while lying changes nothing.
        walker.timer = downAmount(walker) * kFallSeconds;
        walker.state = WalkerState::Down;
    }
    hearDanger(walker, network, around.danger, dt);
    turnBackIfStuck(walker, network, position, dt);
    Vec2 velocity{};
    if (walker.state == WalkerState::Down || walker.state == WalkerState::GetUp) {
        lieStill(walker, dt);
    } else {
        velocity =
            capped(moveOnFoot(walker, network, position, around, rng, dt), kPedestrianRunSpeed);
    }
    walker.facing = turnToward(walker.facing, velocity, dt);
    walker.walk = advanceWalk(walker.walk, lengthOf(velocity) * dt, dt, kPedestrianGait);
    return velocity;
}

float downAmount(const Walker& walker) {
    switch (walker.state) {
    case WalkerState::Down:
        return std::min(walker.timer / kFallSeconds, 1.0F);
    case WalkerState::GetUp:
        return 1.0F - std::min(walker.timer / kGetUpSeconds, 1.0F);
    default:
        return 0.0F;
    }
}

} // namespace haganav::core
