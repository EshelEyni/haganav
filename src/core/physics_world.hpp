#pragma once

#include "core/math.hpp"

#include <box2d/box2d.h>

namespace haganav::core {

// RAII owner of a Box2D world.
//
// Box2D is a C library. You create a world with b2CreateWorld() and must
// destroy it with b2DestroyWorld(). This class does both for you: the
// constructor creates the world and the destructor destroys it. So the
// world can never leak, even if code returns early.
//
// Copying is deleted. A copy would hold the same world id, and both copies
// would try to destroy it (a "double free"). Moving is deleted too, to keep
// this first wrapper simple.
class PhysicsWorld {
public:
    PhysicsWorld();
    ~PhysicsWorld();

    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;
    PhysicsWorld(PhysicsWorld&&) = delete;
    PhysicsWorld& operator=(PhysicsWorld&&) = delete;

    // Advances the physics by dtSeconds.
    void step(float dtSeconds);

    // Adds a box that never moves (a wall, a building).
    b2BodyId addStaticBox(Vec2 center, Vec2 halfSize);

    // Adds a box that moves and bounces. restitution 1 means a perfect bounce.
    b2BodyId addDynamicBox(Vec2 center, Vec2 halfSize, Vec2 velocity, float restitution);

    // Position and velocity of a body. A body that is not in this world
    // gives NaN values, which the world invariants report.
    [[nodiscard]] Vec2 position(b2BodyId body) const;
    [[nodiscard]] Vec2 velocity(b2BodyId body) const;

    // True if the body is alive and belongs to this world.
    [[nodiscard]] bool owns(b2BodyId body) const;
    [[nodiscard]] int bodyCount() const { return bodyCount_; }

private:
    b2WorldId id_{};
    int bodyCount_ = 0;
};

} // namespace haganav::core
