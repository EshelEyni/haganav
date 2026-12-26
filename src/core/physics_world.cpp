#include "core/physics_world.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

namespace {

// Box2D does several smaller "sub-steps" inside each step for stability.
constexpr int kSubSteps = 4;

// Returned for a body that is not in this world. NaN fails every
// isFinite() check, so world invariants catch the mistake.
constexpr float kInvalidFloat = std::numeric_limits<float>::quiet_NaN();
constexpr Vec2 kInvalidVec2{kInvalidFloat, kInvalidFloat};

// Friction between a car and what it touches. Box2D mixes the two bodies'
// values, so a car scraping a wall (0.6, Box2D's default) slows a little.
constexpr float kCarFriction = 0.3F;

b2Vec2 toB2(Vec2 v) {
    return b2Vec2{v.x, v.y};
}

Vec2 fromB2(b2Vec2 v) {
    return Vec2{v.x, v.y};
}

// True for a normal number above 0. Every compare with NaN is false, so the
// "> 0" part also turns NaN away. isfinite() turns away infinity.
bool isPositive(float value) {
    return std::isfinite(value) && value > 0.0F;
}

// Box2D does not store a rotation as an angle. It stores the cosine and the
// sine of the angle (a "unit vector" that points the way the body faces).
// With them, Box2D turns a point with a few multiplications and no slow
// trigonometry. Box2D's own b2MakeRot() and
// b2Rot_GetAngle() are fast guesses, off by up to about 0.001 radians.
// std::cos(), std::sin() and std::atan2() are exact to float precision, so
// heading() gives back the same number that was set.
b2Rot rotationFrom(float heading) {
    return b2Rot{.c = std::cos(heading), .s = std::sin(heading)};
}

float headingFrom(b2Rot rotation) {
    return std::atan2(rotation.s, rotation.c);
}

// Moves a body and stops it. Both teleport() forms share this code.
void moveAndStop(b2BodyId body, Vec2 position, b2Rot rotation) {
    b2Body_SetTransform(body, toB2(position), rotation);
    b2Body_SetLinearVelocity(body, b2Vec2{0.0F, 0.0F});
    // Box2D ignores this for a body that never spins, which is fine.
    b2Body_SetAngularVelocity(body, 0.0F);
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

// How deep a body reaches into the solid it is deepest in.
struct Sink {
    float depth = 0.0F;               // meters, 0 if it is in no solid
    b2Vec2 out{.x = 0.0F, .y = 0.0F}; // a unit vector: the shortest way out
};

// Finds the static polygon that `polygon`, placed at `at`, is deepest in.
// `bounds` is the box around it, and `filter` says what it collides with.
Sink deepestSink(b2WorldId world, const b2Polygon& polygon, const b2WorldTransform& at,
                 const b2Filter& filter, const b2AABB& bounds) {
    // As in PhysicsWorld::solidsNear(), Box2D hands this back to the
    // callback as a void* pointer.
    struct Search {
        const b2Polygon* polygon = nullptr; // not owned
        b2WorldTransform at{};
        Sink deepest;
    };
    Search search{.polygon = &polygon, .at = at, .deepest = {}};
    const auto visit = [](b2ShapeId shape, void* context) {
        Search& s = *static_cast<Search*>(context);
        const b2BodyId solid = b2Shape_GetBody(shape);
        if (b2Body_GetType(solid) != b2_staticBody || b2Shape_GetType(shape) != b2_polygonShape) {
            return true; // it moves, or it is round
        }
        // A "manifold" is Box2D's word for the contact points of two shapes
        // and the direction to push them apart. This one is fresh: it is for
        // where the body is now. Box2D measures it in the solid's own frame.
        const b2WorldTransform solidAt = b2Body_GetTransform(solid);
        const b2Polygon solidPolygon = b2Shape_GetPolygon(shape);
        const b2LocalManifold manifold =
            b2CollidePolygons(&solidPolygon, s.polygon, b2InvMulWorldTransforms(solidAt, s.at));
        const std::span points(manifold.points);
        for (const b2LocalManifoldPoint& point :
             points.first(static_cast<std::size_t>(manifold.pointCount))) {
            // The separation is below 0 where the two shapes overlap.
            if (-point.separation > s.deepest.depth) {
                s.deepest = {.depth = -point.separation,
                             .out = b2RotateVector(solidAt.q, manifold.normal)};
            }
        }
        return true;
    };
    const b2QueryFilter wanted{.categoryBits = filter.categoryBits, .maskBits = filter.maskBits};
    b2World_OverlapAABB(world, b2Pos_zero, bounds, wanted, visit, &search);
    return search.deepest;
}

} // namespace

PhysicsWorld::PhysicsWorld() {
    b2WorldDef def = b2DefaultWorldDef();
    def.gravity = b2Vec2{0.0F, 0.0F}; // top-down game: nothing falls
    id_ = b2CreateWorld(&def);
    // Box2D can "recycle" a contact: when two bodies barely moved since the
    // last step, it keeps the old contact points instead of finding new
    // ones. That saves time, but it has a gap. Say a car stopped 2.4 cm from
    // a wall, too far for a contact point, and the sweep (see
    // setSafetyFactor()) then moved it to 0.5 cm. The old "no points" stays,
    // so in the next step nothing stops the car, and it drives up to a whole
    // step into the wall. The tests measured 12 cm at 8 m/s. Turned off,
    // every contact is found fresh in every step. Only a few bodies are
    // awake at a time, so that costs little.
    b2World_SetContactRecycleDistance(id_, 0.0F);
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

bool PhysicsWorld::addCircleShape(b2BodyId body, Vec2 center, float radius,
                                  std::uint64_t category) {
    // "not above 0" also catches NaN, because every compare with NaN is false.
    if (!owns(body) || !(radius > 0.0F)) {
        return false;
    }
    const b2Circle circle{toB2(center), radius};
    b2ShapeDef shapeDef = staticShapeDef();
    shapeDef.filter.categoryBits = category;
    b2CreateCircleShape(body, &shapeDef, &circle);
    ++shapeCount_;
    return true;
}

b2BodyId PhysicsWorld::addDynamicCircle(Vec2 center, float radius, float density, BodyStart start) {
    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = toB2(center);
    bodyDef.motionLocks.angularZ = true; // never spins (Box2D v3.2 names it "motion locks")
    // The same start settings as addCarBody() below.
    bodyDef.isAwake = start == BodyStart::Awake;
    bodyDef.isEnabled = start != BodyStart::Off;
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

b2BodyId PhysicsWorld::addCarBody(Vec2 center, float heading, Vec2 halfSize, float density,
                                  bool awake) {
    return addCarBody(center, heading, halfSize, density,
                      awake ? BodyStart::Awake : BodyStart::Asleep);
}

b2BodyId PhysicsWorld::addCarBody(Vec2 center, float heading, Vec2 halfSize, float density,
                                  BodyStart start) {
    if (!isFinite(center) || !std::isfinite(heading) || !isPositive(halfSize.x) ||
        !isPositive(halfSize.y) || !isPositive(density)) {
        return b2_nullBodyId;
    }
    b2BodyDef bodyDef = b2DefaultBodyDef();
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = toB2(center);
    bodyDef.rotation = rotationFrom(heading);
    // A body may only sleep if sleep is on for it. It is on by default, so
    // isAwake = false really starts the car asleep.
    bodyDef.isAwake = start == BodyStart::Awake;
    // A body made turned off still gets its shape. Box2D adds the shape to
    // its search tree only when setEnabled() turns the body on.
    bodyDef.isEnabled = start != BodyStart::Off;
    const b2BodyId body = b2CreateBody(id_, &bodyDef);

    // b2MakeBox() lines the box up with the body's own x axis. That axis
    // points along the heading, so halfSize.x is half the car's length.
    const b2Polygon box = b2MakeBox(halfSize.x, halfSize.y);
    b2ShapeDef shapeDef = b2DefaultShapeDef();
    shapeDef.density = density;
    shapeDef.material.restitution = 0.0F; // a crash does not bounce the car back
    shapeDef.material.friction = kCarFriction;
    // A car hits everything except trunks and poles (see kCarMask).
    shapeDef.filter.maskBits = kCarMask;
    b2CreatePolygonShape(body, &shapeDef, &box);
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
bool PhysicsWorld::setBullet(b2BodyId body, bool on) {
    if (!owns(body)) {
        return false;
    }
    b2Body_SetBullet(body, on);
    return true;
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::setAngularVelocity(b2BodyId body, float radiansPerSecond) {
    // Box2D stops with an assert on NaN or infinity in a debug build.
    if (owns(body) && std::isfinite(radiansPerSecond)) {
        // A sleeping body wakes up when it gets a turn rate that is not 0.
        b2Body_SetAngularVelocity(body, radiansPerSecond);
    }
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::setEnabled(b2BodyId body, bool on) {
    if (!owns(body)) {
        return;
    }
    // Box2D's disable takes the body's shapes out of its search tree, so no
    // other body can find them. Enable puts them back. Both do nothing if
    // the body is already in that state. Both cost some time, so do not
    // call them in every step.
    if (on) {
        b2Body_Enable(body);
    } else {
        b2Body_Disable(body);
    }
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::teleport(b2BodyId body, Vec2 position) {
    // Box2D stops with an assert on a NaN position in a debug build.
    if (owns(body) && isFinite(position)) {
        // Keep the body's rotation. Only its place changes.
        moveAndStop(body, position, b2Body_GetRotation(body));
    }
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::teleport(b2BodyId body, Vec2 position, float heading) {
    if (owns(body) && isFinite(position) && std::isfinite(heading)) {
        moveAndStop(body, position, rotationFrom(heading));
    }
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
float PhysicsWorld::pushOutOfSolids(b2BodyId body, float allowedSink, float maxMove) {
    // Most cars drive freely and touch nothing, so they stop here. A body
    // that sank into a wall touched it: Box2D's contacts look 2 cm ahead,
    // and the sweep stops a faster body before the wall.
    if (!std::isfinite(allowedSink) || !std::isfinite(maxMove) || !touchesAnything(body)) {
        return 0.0F;
    }
    b2ShapeId shape{};
    if (b2Body_GetShapes(body, &shape, 1) != 1 || b2Shape_GetType(shape) != b2_polygonShape) {
        return 0.0F;
    }
    const b2Polygon polygon = b2Shape_GetPolygon(shape);
    const b2Filter filter = b2Shape_GetFilter(shape);

    // One round moves the body out of the solid it is deepest in. That may
    // push it into another one, where two walls meet. So look again, a few
    // times. In a gap that is too narrow it would never end, so there is a
    // last round.
    constexpr int kRounds = 4;
    float moved = 0.0F;
    for (int round = 0; round < kRounds && moved < maxMove; ++round) {
        const b2WorldTransform at = b2Body_GetTransform(body);
        const Sink sink = deepestSink(id_, polygon, at, filter, b2Body_ComputeBounds(body));
        // The last round may only use up what is left of maxMove.
        const float move = std::min(sink.depth - allowedSink, maxMove - moved);
        if (!(move > 0.0F)) {
            break;
        }
        b2Body_SetTransform(body, b2OffsetPos(at.p, b2MulSV(move, sink.out)), at.q);
        moved += move;
    }
    return moved;
}

// Not const, for the same reason as setVelocity() above.
// NOLINTNEXTLINE(readability-make-member-function-const)
void PhysicsWorld::moveKeepingSpeed(b2BodyId body, Vec2 position, float heading) {
    if (owns(body) && isFinite(position) && std::isfinite(heading)) {
        b2Body_SetTransform(body, toB2(position), rotationFrom(heading));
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

float PhysicsWorld::heading(b2BodyId body) const {
    if (!owns(body)) {
        return kInvalidFloat;
    }
    return headingFrom(b2Body_GetRotation(body));
}

float PhysicsWorld::angularVelocity(b2BodyId body) const {
    if (!owns(body)) {
        return kInvalidFloat;
    }
    return b2Body_GetAngularVelocity(body);
}

std::vector<NearSolid> PhysicsWorld::solidsNear(Vec2 center, float radius, float margin) const {
    std::vector<NearSolid> found;
    // Box2D stops with an assert on a box that is not finite.
    if (!isFinite(center) || !std::isfinite(radius) || !std::isfinite(margin)) {
        return found;
    }
    // What the search needs to know. Box2D hands it back to the callback
    // below as a plain "void*" pointer, because Box2D is a C library and
    // cannot know our types.
    struct Search {
        Vec2 center;
        float radius = 0.0F;
        float margin = 0.0F;
        std::vector<NearSolid>* found = nullptr; // not owned: the list above
    };
    Search search{.center = center, .radius = radius, .margin = margin, .found = &found};

    // Box2D calls this once for each shape whose bounding box overlaps the
    // search box. A lambda that captures nothing turns into a plain C
    // function pointer, which is what Box2D wants. Returning true asks
    // Box2D to go on to the next shape.
    const auto visit = [](b2ShapeId shape, void* context) {
        // static_cast turns the void* back into the type we passed in. It is
        // safe here, because this callback only ever gets &search.
        const Search& s = *static_cast<const Search*>(context);
        if (b2Body_GetType(b2Shape_GetBody(shape)) != b2_staticBody) {
            return true; // a car, a person or the crate: it moves
        }
        // The bounding box is only a rough first test. The exact one: the
        // point of the shape closest to the circle's center.
        const Vec2 nearest = fromB2(b2Shape_GetClosestPoint(shape, toB2(s.center)));
        const Vec2 away{s.center.x - nearest.x, s.center.y - nearest.y};
        const float distance = std::hypot(away.x, away.y);
        const float gap = distance - s.radius;
        // Every compare with NaN is false, so a NaN distance is skipped too.
        if (distance > 0.0F && gap <= s.margin) {
            s.found->push_back({.out = {away.x / distance, away.y / distance}, .gap = gap});
        }
        return true;
    };
    // The search box is the circle's square, grown by the margin. A negative
    // reach would make a box that is inside out, which Box2D does not allow.
    const float reach = std::max(radius + margin, 0.0F);
    const b2AABB box{.lowerBound = toB2({center.x - reach, center.y - reach}),
                     .upperBound = toB2({center.x + reach, center.y + reach})};
    b2World_OverlapAABB(id_, b2Pos_zero, box, b2DefaultQueryFilter(), visit, &search);
    return found;
}

std::optional<RayHit> PhysicsWorld::castRay(Vec2 from, Vec2 to) const {
    // Box2D wants a start and a way to go, not two points.
    const Vec2 way{to.x - from.x, to.y - from.y};
    // Box2D stops with an assert on a value that is not finite. If `to` is
    // not finite, then `way` is not either. Two huge numbers can also give a
    // `way` that is too big for a float.
    if (!isFinite(from) || !isFinite(way) || (way.x == 0.0F && way.y == 0.0F)) {
        return std::nullopt;
    }
    // The default filter hits every category, so also trunks and poles.
    const b2RayResult result =
        b2World_CastRayClosest(id_, toB2(from), toB2(way), b2DefaultQueryFilter());
    if (!result.hit) {
        return std::nullopt;
    }
    return RayHit{.body = b2Shape_GetBody(result.shapeId),
                  .point = fromB2(result.point),
                  .normal = fromB2(result.normal)};
}

std::vector<BodyMove> PhysicsWorld::movedBodies() const {
    const b2BodyEvents events = b2World_GetBodyEvents(id_);
    // Box2D hands over a plain C array: a pointer and a count. A std::span
    // keeps the two together, so the loop cannot run past the end.
    const std::span<const b2BodyMoveEvent> moves(events.moveEvents,
                                                 static_cast<std::size_t>(events.moveCount));
    std::vector<BodyMove> moved;
    moved.reserve(moves.size());
    for (const b2BodyMoveEvent& move : moves) {
        moved.push_back(BodyMove{.body = move.bodyId,
                                 .position = fromB2(move.transform.p),
                                 .heading = headingFrom(move.transform.q),
                                 .fellAsleep = move.fellAsleep});
    }
    return moved;
}

bool PhysicsWorld::enabled(b2BodyId body) const {
    return owns(body) && b2Body_IsEnabled(body);
}

bool PhysicsWorld::awake(b2BodyId body) const {
    return owns(body) && b2Body_IsAwake(body);
}

bool PhysicsWorld::bullet(b2BodyId body) const {
    return owns(body) && b2Body_IsBullet(body);
}

bool PhysicsWorld::touchesAnything(b2BodyId body) const {
    if (!owns(body)) {
        return false;
    }
    // Box2D copies the touching contacts into an array that the caller
    // gives it, up to the array's size. One is enough to answer the question.
    std::array<b2ContactData, 1> contacts{};
    return b2Body_GetContactData(body, contacts.data(), static_cast<int>(contacts.size())) > 0;
}

bool PhysicsWorld::pushedInLastStep(b2BodyId a, b2BodyId b) const {
    // Box2D does not work on the contacts of a sleeping body. They still hold
    // the numbers of its last step awake, and those are old news.
    if (!awake(a) || !awake(b)) {
        return false;
    }
    // This counts near contacts too, so it is an upper limit for the list.
    const int capacity = b2Body_GetContactCapacity(a);
    if (capacity <= 0) {
        return false; // nothing is near the body
    }
    std::vector<b2ContactData> contacts(static_cast<std::size_t>(capacity));
    const int count = b2Body_GetContactData(a, contacts.data(), capacity);
    contacts.resize(static_cast<std::size_t>(count));
    return std::ranges::any_of(contacts, [a, b](const b2ContactData& contact) {
        // `a` is one of the two bodies. Box2D may list it first or second.
        const b2BodyId first = b2Shape_GetBody(contact.shapeIdA);
        const b2BodyId other = B2_ID_EQUALS(first, a) ? b2Shape_GetBody(contact.shapeIdB) : first;
        const bool withB = B2_ID_EQUALS(other, b);
        if (!withB) {
            return false; // `a` touches something else here
        }
        // Box2D makes contact points for shapes up to 2 cm apart, before they
        // meet. So a point alone does not mean a touch. An impulse is a push:
        // force times time. Box2D adds up the impulses at each point over the
        // whole step. The sum is above 0 only if the shapes really met.
        const std::span points(contact.manifold.points);
        return std::ranges::any_of(
            points.first(static_cast<std::size_t>(contact.manifold.pointCount)),
            [](const b2ManifoldPoint& point) { return point.totalNormalImpulse > 0.0F; });
    });
}

} // namespace haganav::core
