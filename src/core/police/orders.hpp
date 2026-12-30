#pragma once

// What the police know about the player. World fills it in once a step, and
// the police cars and the officers on foot act on it in the next step.
//
// They get these orders by value, and never the player's real place. So they
// cannot follow a player who hides, not even by mistake.
//
// This is pure logic with no raylib and no Box2D.

#include "core/math.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>

namespace haganav::core {

enum class ChasePhase : std::uint8_t {
    None,   // nobody looks for the player
    Chase,  // the police know where the player is
    Search, // they only know where the player was
};

struct PoliceOrders {
    int level = 0; // the wanted level, 0 to 5
    ChasePhase phase = ChasePhase::None;
    Vec2 place;                     // the player in Chase, else the last seen place
    Vec2 velocity;                  // the player's, in meters per second. Zero unless Chase.
    Vec2 aim;                       // where the player was a moment ago: guns aim here
    std::optional<std::size_t> car; // the car the player sits in, or was last seen in
    float searchRadius = 0.0F;      // meters around `place`, for the cars in a search
    bool mayShoot = false;          // level 3 and up, in Chase, and the player is in view now
};

} // namespace haganav::core
