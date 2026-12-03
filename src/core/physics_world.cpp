#include "core/physics_world.hpp"

#include <limits>

namespace haganav::core {

namespace {

// Box2D does several smaller "sub-steps" inside each step for stability.
constexpr int kSubSteps = 4;

// Returned for a body that is not in this world. NaN fails every
// isFinite() check, so world invariants catch the mistake.
constexpr Vec2 kInvalidVec2{std::numeric_limits<float>::quiet_NaN(),
                            std::numeric_limits<float>::quiet_NaN()};

b2Vec2 toB2(Vec2 v) {
    return b2Vec2{v.x, v.y};
}

Vec2 fromB2(b2Vec2 v) {
    return Vec2{v.x, v.y};
}

} // namespace

PhysicsWorld::PhysicsWorld() {
    b2WorldDef def = b2DefaultWorldDef();
    def.gravity = b2Vec2{0.0F, 0.0F}; // top-down game: nothing falls
    id_ = b2CreateWorld(&def);
}

PhysicsWorld::~PhysicsWorld() {
    if (b2World_IsValid(id_)) {
        b2DestroyWorld(id_);
    }
}

void PhysicsWorld::step(float dtSeconds) {
    b2World_Step(id_, dtSeconds, kSubSteps);
}

b2BodyId PhysicsWorld::addStaticBox(Vec2 center, Vec2 halfSize) {
    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_staticBody;
    bodyDef.position = toB2(center);
    const b2BodyId body = b2CreateBody(id_, &bodyDef);

    const b2Polygon box = b2MakeBox(halfSize.x, halfSize.y);
    const b2ShapeDef shapeDef = b2DefaultShapeDef();
    b2CreatePolygonShape(body, &shapeDef, &box);
    ++bodyCount_;
    return body;
}

b2BodyId PhysicsWorld::addDynamicBox(Vec2 center, Vec2 halfSize, Vec2 velocity, float restitution) {
    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = toB2(center);
    bodyDef.linearVelocity = toB2(velocity);
    const b2BodyId body = b2CreateBody(id_, &bodyDef);

    const b2Polygon box = b2MakeBox(halfSize.x, halfSize.y);
    b2ShapeDef shapeDef = b2DefaultShapeDef();
    shapeDef.density = 1.0F;
    shapeDef.material.restitution = restitution;
    shapeDef.material.friction = 0.0F;
    b2CreatePolygonShape(body, &shapeDef, &box);
    ++bodyCount_;
    return body;
}

bool PhysicsWorld::owns(b2BodyId body) const {
    if (!b2Body_IsValid(body)) {
        return false;
    }
    const b2WorldId world = b2Body_GetWorld(body);
    return world.index1 == id_.index1 && world.generation == id_.generation;
}

Vec2 PhysicsWorld::position(b2BodyId body) const {
    if (!owns(body)) {
        return kInvalidVec2;
    }
    return fromB2(b2Body_GetPosition(body));
}

Vec2 PhysicsWorld::velocity(b2BodyId body) const {
    if (!owns(body)) {
        return kInvalidVec2;
    }
    return fromB2(b2Body_GetLinearVelocity(body));
}

} // namespace haganav::core
