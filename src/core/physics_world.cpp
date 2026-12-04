#include "core/physics_world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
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

// The settings for a shape on a static body.
b2ShapeDef staticShapeDef() {
    b2ShapeDef def = b2DefaultShapeDef();
    // By default a new shape scans the world for contacts at once. With
    // thousands of city shapes that scan is slow, and it finds nothing,
    // because the city is built before anything moves.
    def.invokeContactCreation = false;
    return def;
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
    ++shapeCount_;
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
    ++shapeCount_;
    return body;
}

b2BodyId PhysicsWorld::addStaticBody() {
    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_staticBody;
    const b2BodyId body = b2CreateBody(id_, &bodyDef);
    ++bodyCount_;
    return body;
}

bool PhysicsWorld::addPolygonShape(b2BodyId body, std::span<const Vec2> points) {
    // Box2D is a C library. It wants a plain array of its own b2Vec2 points,
    // so copy ours into a fixed-size std::array first.
    std::array<b2Vec2, B2_MAX_POLYGON_VERTICES> b2Points{};
    if (!owns(body) || points.size() > b2Points.size()) {
        return false;
    }
    std::ranges::transform(points, b2Points.begin(), toB2);

    // A "hull" is the convex outline around the points. Box2D welds points
    // that nearly touch and drops points that nearly line up. If fewer than
    // 3 points are left, the hull is empty and there is no solid shape.
    const b2Hull hull = b2ComputeHull(b2Points.data(), static_cast<int>(points.size()));
    if (hull.count == 0) {
        return false;
    }
    const b2Polygon polygon = b2MakePolygon(&hull, 0.0F);
    const b2ShapeDef shapeDef = staticShapeDef();
    b2CreatePolygonShape(body, &shapeDef, &polygon);
    ++shapeCount_;
    return true;
}

bool PhysicsWorld::addBoxShape(b2BodyId body, Vec2 center, Vec2 halfSize) {
    if (!owns(body)) {
        return false;
    }
    const b2Polygon box = b2MakeOffsetBox(halfSize.x, halfSize.y, toB2(center), b2Rot_identity);
    const b2ShapeDef shapeDef = staticShapeDef();
    b2CreatePolygonShape(body, &shapeDef, &box);
    ++shapeCount_;
    return true;
}

bool PhysicsWorld::addCircleShape(b2BodyId body, Vec2 center, float radius) {
    // "not above 0" also catches NaN, because every compare with NaN is false.
    if (!owns(body) || !(radius > 0.0F)) {
        return false;
    }
    const b2Circle circle{toB2(center), radius};
    const b2ShapeDef shapeDef = staticShapeDef();
    b2CreateCircleShape(body, &shapeDef, &circle);
    ++shapeCount_;
    return true;
}

b2BodyId PhysicsWorld::addDynamicCircle(Vec2 center, float radius, float density) {
    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = toB2(center);
    bodyDef.motionLocks.angularZ = true; // never spins (Box2D v3.2 names it "motion locks")
    const b2BodyId body = b2CreateBody(id_, &bodyDef);

    const b2Circle circle{b2Vec2{0.0F, 0.0F}, radius};
    b2ShapeDef shapeDef = b2DefaultShapeDef();
    shapeDef.density = density;
    shapeDef.material.friction = 0.0F;
    b2CreateCircleShape(body, &shapeDef, &circle);
    ++bodyCount_;
    ++shapeCount_;
    return body;
}

// clang-tidy's readability-make-member-function-const check wants this
// method to be const, because it changes no member variable. The check only
// looks at the C++ object. It cannot see that the body sits inside the Box2D
// world this object owns. A const setVelocity() would tell a reader "this
// changes nothing", which is false. So the check is turned off for this one
// method only.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::setVelocity(b2BodyId body, Vec2 velocity) {
    if (owns(body)) {
        b2Body_SetLinearVelocity(body, toB2(velocity));
    }
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
bool PhysicsWorld::setSafetyFactor(b2BodyId body, float safetyFactor) {
    // Box2D stops with an assert on a negative or NaN value in a debug
    // build. Check first, so a bad value is a plain "no" instead of a crash.
    if (!owns(body) || !std::isfinite(safetyFactor) || safetyFactor < 0.0F) {
        return false;
    }
    b2Body_SetSafetyFactor(body, safetyFactor);
    return true;
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::teleport(b2BodyId body, Vec2 position) {
    if (owns(body)) {
        // Keep the body's rotation. Only its place changes.
        b2Body_SetTransform(body, toB2(position), b2Body_GetRotation(body));
        b2Body_SetLinearVelocity(body, b2Vec2{0.0F, 0.0F});
    }
}

bool PhysicsWorld::owns(b2BodyId body) const {
    if (!b2Body_IsValid(body)) {
        return false;
    }
    const b2WorldId world = b2Body_GetWorld(body);
    return world.index1 == id_.index1 && world.generation == id_.generation;
}

int PhysicsWorld::shapesOn(b2BodyId body) const {
    return owns(body) ? b2Body_GetShapeCount(body) : 0;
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
