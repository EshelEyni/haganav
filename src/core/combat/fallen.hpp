#pragma once

// The dead people who lie on the street (#343). This is pure logic with no
// Box2D and no raylib.
//
// A dead person is only a picture on the ground: where they lie and how they
// look. They have no physics body. An AI car would treat a lying body as
// something that stands in its way for good, and wait or go around it. So
// nothing bumps into the dead, and cars drive over the spot.

#include "core/fixed_timestep.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace haganav::core {

inline constexpr std::size_t kMaxFallen = 20;
inline constexpr int kFallenSteps = 20 * kSimHz; // a dead person lies for 20 s

// What a dead person wears. An officer keeps the police clothes.
enum class Outfit : std::uint8_t { Civilian, Police };

// All that is needed to draw one dead person.
struct FallenPerson {
    Vec2 position;          // where the feet stood, in meters
    float facing = 0.0F;    // radians: 0 points east, pi/2 points north
    std::uint32_t look = 0; // picks the colors: pedestrianColors() or officerColors()
    int age = 0;            // simulation steps since the fall began
    Outfit outfit = Outfit::Civilian;
};

// How far the person has fallen: 0 standing, 1 lying flat. They fall as fast
// as a person whom a car knocks down (kFallSeconds), and never get up.
[[nodiscard]] float downAmount(const FallenPerson& person);

// The age of a fall that is `down` of the way done: the opposite of
// downAmount(). Someone who dies while they already lie on the ground starts
// at this age. So the figure does not jump up and fall again.
[[nodiscard]] int stepsFallen(float down);

// Everyone who lies on the street now.
class Fallen {
public:
    Fallen();

    // Lays one more person on the ground. When kMaxFallen lie there already,
    // the oldest one goes.
    void add(const FallenPerson& person);

    // Runs one simulation step. Everyone gets older. Those who lay there for
    // kFallenSteps steps go, and so do those more than `reach` meters from
    // `viewCenter`: nobody can see them any more.
    void step(Vec2 viewCenter, float reach);

    // Oldest first. Any change makes this view invalid.
    [[nodiscard]] std::span<const FallenPerson> all() const { return people_; }

private:
    std::vector<FallenPerson> people_;
};

// The rule that `people` breaks, or std::nullopt: there are at most
// kMaxFallen, and each one lies between `areaMin` and `areaMax`.
[[nodiscard]] std::optional<std::string_view> fallenProblem(std::span<const FallenPerson> people,
                                                            Vec2 areaMin, Vec2 areaMax);

} // namespace haganav::core
