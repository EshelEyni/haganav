#pragma once

// The way the player went on foot, and how an officer follows it.
//
// The player drops a "crumb" about every meter. An officer who has no
// free straight way to the player runs from crumb to crumb. The player really
// walked there, and an officer is thinner than the player. So the way is
// always wide enough, also around corners and through narrow gates. That is
// why the police need no path search, which would be too slow here.
//
// This is pure logic with no raylib and no Box2D.

#include "core/collision_map.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_size.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace haganav::core {

// A trail keeps this many crumbs. The oldest one makes room for a new one.
inline constexpr std::size_t kMaxCrumbs = 128;
// A new crumb lies at least this far from the last one, in meters.
inline constexpr float kCrumbStep = 1.0F;
// Nobody runs this far between two crumbs. So a longer way is a jump, such as
// waking up at the clinic, and nobody can follow it.
inline constexpr float kTrailJump = 3.0F;

// A way on foot, as a row of crumbs. Only the newest kMaxCrumbs are kept.
class Trail {
public:
    // Call it on every step with the place of the walker. It adds a crumb once
    // they are kCrumbStep away from the last one. If they are more than
    // kTrailJump away from it, the old crumbs go, and a new trail starts here.
    // A place that is not finite is ignored.
    void add(Vec2 place);

    // Forgets every crumb. The numbers still go on (see at()).
    void clear();

    // Each crumb has a number. The next crumb gets the next number, and no
    // number is ever used again, not even after clear() or a jump. So an
    // officer can remember "I run to crumb 57", and notice later that crumb 57
    // is gone.
    // std::nullopt if the crumb is gone, or if it does not exist yet.
    [[nodiscard]] std::optional<Vec2> at(std::uint64_t number) const;

    // The number of the newest crumb. std::nullopt for an empty trail.
    [[nodiscard]] std::optional<std::uint64_t> newest() const;

private:
    // A ring buffer: crumb n lies in slot n % kMaxCrumbs. So crumb 128 takes
    // the slot of crumb 0, and nothing ever has to move.
    std::array<Vec2, kMaxCrumbs> crumbs_{};
    // The crumbs from first_ up to, but without, next_ exist.
    std::uint64_t first_ = 0;
    std::uint64_t next_ = 0;
};

// The strip of ground `width` meters wide from `from` to `to`, as a box.
[[nodiscard]] TurnedBox stripBetween(Vec2 from, Vec2 to, float width);

// The strip that must be free for an officer to run straight: 0.54 m wide.
// That is 3 cm less than their body on each side. An officer who slides along a
// wall touches it, and even sinks a few millimeters into it. With a strip as
// wide as the body, their way along that wall would never be free.
inline constexpr float kOfficerStripWidth = 2.0F * (kPedestrianRadius - 0.03F);
// True if that strip is free, so an officer can run straight from `from` to `to`.
[[nodiscard]] bool stripIsFree(const CollisionMap& solids, Vec2 from, Vec2 to);

// An officer this close to a crumb has reached it, in meters.
inline constexpr float kCrumbReach = 0.5F;
// An officer without a crumb looks for a free strip to this many of the newest
// crumbs at most. The limit keeps one search cheap, also when nothing is free.
inline constexpr int kCrumbLooks = 12;

// Where an officer at `from` must run now to get to the player at `target`:
// 1. The straight strip to the player is free: straight there.
// 2. Else to the crumb they already run to. Once they are within kCrumbReach
//    of it, the next one follows. After the newest crumb comes the player.
// 3. Without a crumb, or if theirs is gone: to the newest one with a free strip.
//    It looks at the newest kCrumbLooks crumbs, and then at the closest one. An
//    officer who starts far behind the player sees none of the newest ones, but
//    often stands right on the trail.
//
// `crumb` is what the officer remembers between two calls. Start with
// std::nullopt, and hand in the same variable every time. This function
// changes it. The officer must keep the crumb: one who chooses again on every
// step can run back and forth between two of them for good.
//
// std::nullopt if there is no known way: none of those crumbs has a free strip.
// The same if a place is not finite.
[[nodiscard]] std::optional<Vec2> nextOnTrail(const Trail& trail, const CollisionMap& solids,
                                              Vec2 from, Vec2 target,
                                              std::optional<std::uint64_t>& crumb);

} // namespace haganav::core
