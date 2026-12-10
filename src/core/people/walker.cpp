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
// node it picks the next link. Before a crossing it stops and waits.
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
        const std::size_t next = pickNext(network, at, walker.link, rng);
        enterLink(walker, links[next], next, at);
        walker.state = walkStateOn(links[next]);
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
    const float speed =
        walker.state == WalkerState::Cross ? walker.speed * kCrossSpeedFactor : walker.speed;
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
    case WalkerState::Return:
        return returnToNetwork(walker, network, position, dt);
    case WalkerState::WaitToCross: {
        walker.timer += dt;
        if (!around.crossingClear || walker.timer < kMinWaitSeconds) {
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
