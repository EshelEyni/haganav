#include "core/art/person_mesh.hpp"

#include "core/map/prop_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <span>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kTwoPi = 2.0F * std::numbers::pi_v<float>;

// How far a leg or an arm swings at stride 1 (walk speed), in radians.
// About 24 and 19 degrees. Running swings them kRunStride times as far.
constexpr float kLegSwing = 0.42F;
constexpr float kArmSwing = 0.33F;

// The hinges the limbs swing from: the hips and the shoulders.
constexpr float kHipHeight = 0.9F;       // meters
constexpr float kShoulderHeight = 1.38F; // meters
constexpr float kShoulderLeft = 0.25F;   // meters from the middle to each arm

// How the arms hold the gun, in radians. Each arm swings up in front, and
// then turns inward, so the hand meets the gun in the middle. The right hand
// is lower and closer, at the grip. The left one is out at the front.
constexpr float kRightArmRaise = 1.05F;
constexpr float kLeftArmRaise = 1.3F;
constexpr float kRightArmInward = 0.4F;
constexpr float kLeftArmInward = 0.35F;

// A side face is up to this much darker than a face that looks straight up.
// The camera looks down, so it mostly sees tops. The darker sides only show
// near the screen edge, where they give the body some depth.
constexpr float kSideDarkening = 0.25F;

// A point in the person's own space. The person faces `forward`. `left` is
// to their left, and `up` is the height above the ground. These three form
// the same right-handed axes as the ground plane (x east, y north) with up.
struct BodyPoint {
    float forward = 0.0F;
    float left = 0.0F;
    float up = 0.0F;
};

// One triangle of the body, in one color. Its corners go counter-clockwise,
// seen from outside.
struct Face {
    std::array<BodyPoint, 3> corners;
    Rgba color;
};

// All the faces of one person. The builders below add to the end of it.
//
// A person is built for each pedestrian in each frame, so the memory use
// matters. One std::vector for the whole body needs one block of memory.
// A vector per piece of the body would need 13.
using Faces = std::vector<Face>;

// An outline seen from above, counter-clockwise. In each Vec2, x is forward
// and y is left. It has at most 8 points. They live in a std::array inside
// the Ring, not in a std::vector, so a Ring needs no memory of its own.
struct Ring {
    std::array<Vec2, 8> points{};
    std::size_t size = 0;
};

// A rectangle outline around `center`.
Ring box(Vec2 center, float halfForward, float halfLeft) {
    return {.points = {{{center.x - halfForward, center.y - halfLeft},
                        {center.x + halfForward, center.y - halfLeft},
                        {center.x + halfForward, center.y + halfLeft},
                        {center.x - halfForward, center.y + halfLeft}}},
            .size = 4};
}

// An eight-sided outline that is close to an ellipse.
Ring oval(Vec2 center, float radiusForward, float radiusLeft) {
    Ring ring;
    ring.size = ring.points.size();
    for (std::size_t i = 0; i < ring.size; ++i) {
        // Half a side's turn first, so a flat side faces forward.
        const float a =
            (static_cast<float>(i) + 0.5F) * kTwoPi / static_cast<float>(ring.points.size());
        ring.points[i] = {center.x + (radiusForward * std::cos(a)),
                          center.y + (radiusLeft * std::sin(a))};
    }
    return ring;
}

// The same outline, shrunk toward `center` by `factorForward` and `factorLeft`.
Ring shrunk(const Ring& ring, Vec2 center, float factorForward, float factorLeft) {
    Ring out;
    out.size = ring.size;
    for (std::size_t i = 0; i < ring.size; ++i) {
        const Vec2 p = ring.points[i];
        out.points[i] = {center.x + ((p.x - center.x) * factorForward),
                         center.y + ((p.y - center.y) * factorLeft)};
    }
    return out;
}

// Adds a closed solid between two outlines: `bottom` at height `bottomUp`
// and `top` at `topUp`. Both have the same number of points. It gets a top,
// a bottom, and one wall between each pair of neighbor points.
//
// The winding rule: a triangle is counter-clockwise seen from its outer
// side. The top fan is counter-clockwise from above, so it faces up. The
// bottom fan goes the other way, so it faces down. Each wall goes bottom,
// next bottom, next top, top, which faces out of a counter-clockwise outline.
void addBand(Faces& faces, const Ring& bottom, float bottomUp, const Ring& top, float topUp,
             Rgba color) {
    const auto at = [](Vec2 p, float up) { return BodyPoint{p.x, p.y, up}; };
    const std::size_t n = bottom.size;
    const auto& b = bottom.points;
    const auto& t = top.points;
    for (std::size_t i = 1; i + 1 < n; ++i) {
        faces.push_back({{at(t[0], topUp), at(t[i], topUp), at(t[i + 1], topUp)}, color});
        faces.push_back({{at(b[0], bottomUp), at(b[i + 1], bottomUp), at(b[i], bottomUp)}, color});
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t next = (i + 1) % n;
        const BodyPoint b0 = at(b[i], bottomUp);
        const BodyPoint b1 = at(b[next], bottomUp);
        const BodyPoint t1 = at(t[next], topUp);
        const BodyPoint t0 = at(t[i], topUp);
        faces.push_back({{b0, b1, t1}, color});
        faces.push_back({{b0, t1, t0}, color});
    }
}

// A straight upright piece: the same outline at the bottom and the top.
void addColumn(Faces& faces, const Ring& outline, float bottomUp, float topUp, Rgba color) {
    addBand(faces, outline, bottomUp, outline, topUp, color);
}

// Swings a limb on its hinge, a line that runs left to right at height
// `hingeUp`. A positive angle moves the lower end forward. It is a turn in
// the forward-up plane, so the triangles keep their winding.
//
// A std::span is a view of some neighbor elements that live somewhere
// else, here a part of a Faces vector. Changing the span's elements changes
// the vector's.
void swing(std::span<Face> limb, float hingeUp, float angle) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    for (Face& face : limb) {
        for (BodyPoint& p : face.corners) {
            const float below = p.up - hingeUp; // negative under the hinge
            p = {(p.forward * c) - (below * s), p.left, hingeUp + (p.forward * s) + (below * c)};
        }
    }
}

// Turns the faces around the upright line through `middle` (x is forward, y
// is left). A positive angle turns them toward the person's left.
void turn(std::span<Face> faces, Vec2 middle, float angle) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    for (Face& face : faces) {
        for (BodyPoint& p : face.corners) {
            const float forward = p.forward - middle.x;
            const float left = p.left - middle.y;
            p = {middle.x + (forward * c) - (left * s), middle.y + (forward * s) + (left * c),
                 p.up};
        }
    }
}

// The lowest height of any point in the faces.
float lowestOf(std::span<const Face> faces) {
    float lowest = std::numeric_limits<float>::infinity();
    for (const Face& face : faces) {
        for (const BodyPoint& p : face.corners) {
            lowest = std::min(lowest, p.up);
        }
    }
    return lowest;
}

// Moves the faces up by `meters` (down, if it is negative).
void raise(std::span<Face> faces, float meters) {
    for (Face& face : faces) {
        for (BodyPoint& p : face.corners) {
            p.up += meters;
        }
    }
}

Vec3 toRender(BodyPoint p) {
    // Forward is +x (east) and left is north, which is -z in render space.
    return groundToRender({p.forward, p.left}, p.up);
}

// Moves one render-space point of a mesh into the world, for placeMesh().
// `c` and `s` are the cosine and sine of the facing.
Vec3 placePoint(Vec3 p, Vec2 position, float c, float s, float scale) {
    // Back to the ground plane (render z is minus north), turn, grow, move.
    const Vec2 ground{p.x, -p.z};
    const Vec2 turned{(ground.x * c) - (ground.y * s), (ground.x * s) + (ground.y * c)};
    return groundToRender({position.x + (turned.x * scale), position.y + (turned.y * scale)},
                          p.y * scale);
}

// Adds the faces to the mesh, each corner moved by `place` from the
// person's own space to where it is drawn. Each triangle's color is darker
// the more its face turns away from straight up.
//
// `place` is a template parameter, so each caller's lambda gets its own
// copy of this function, and the compiler can inline the lambda.
template <typename Place>
void addFaces(MeshData& mesh, std::span<const Face> faces, const Place& place) {
    // Make room for every corner first, then write each one in its place.
    // That is faster than push_back(), which checks for room every time.
    // A triangle with no area is left out, so the end trims what is unused.
    const std::size_t start = mesh.positions.size();
    const std::size_t corners = 3 * faces.size();
    mesh.positions.resize(start + corners);
    mesh.uvs.resize(start + corners);
    mesh.colors.resize(start + corners);
    std::size_t next = start;
    for (const Face& face : faces) {
        const auto& t = face.corners;
        // The face's normal is the cross product of two edges. Only its
        // up part and its length are needed.
        const BodyPoint u{t[1].forward - t[0].forward, t[1].left - t[0].left, t[1].up - t[0].up};
        const BodyPoint v{t[2].forward - t[0].forward, t[2].left - t[0].left, t[2].up - t[0].up};
        const float nForward = (u.left * v.up) - (u.up * v.left);
        const float nLeft = (u.up * v.forward) - (u.forward * v.up);
        const float nUp = (u.forward * v.left) - (u.left * v.forward);
        const float length = std::sqrt((nForward * nForward) + (nLeft * nLeft) + (nUp * nUp));
        if (!(length > 0.0F)) {
            continue; // a triangle with no area draws nothing
        }
        const float upness = std::max(0.0F, nUp / length);
        const Rgba color = scaled(face.color, 1.0F - (kSideDarkening * (1.0F - upness)));
        mesh.positions[next] = place(t[0]);
        mesh.positions[next + 1] = place(t[1]);
        mesh.positions[next + 2] = place(t[2]);
        mesh.colors[next] = color;
        mesh.colors[next + 1] = color;
        mesh.colors[next + 2] = color;
        next += 3;
    }
    mesh.positions.resize(next);
    mesh.uvs.resize(next);
    mesh.colors.resize(next);
}

// Adds one leg, from the hip down, with its shoe. `side` is +1 for the left
// leg and -1 for the right one.
void addLeg(Faces& faces, float side, float angle, const PersonColors& colors) {
    const float left = 0.1F * side;
    const std::size_t first = faces.size();
    addColumn(faces, box({0.0F, left}, 0.07F, 0.065F), 0.1F, kHipHeight, colors.trousers);
    // The shoe sticks out in front of the leg, as a foot does.
    addColumn(faces, box({0.05F, left}, 0.12F, 0.055F), 0.0F, 0.1F, colors.shoes);
    // The span is made after the faces are added: adding can move the
    // vector's elements to new memory, and an older span would then point
    // at the old memory.
    const std::span<Face> leg = std::span(faces).subspan(first);
    swing(leg, kHipHeight, angle);
    // A small swing tips the sole, so its heel or toe dips a few millimeters
    // into the ground. Raise the leg until that corner is on the ground.
    const float lowest = lowestOf(leg);
    if (lowest < 0.0F) {
        raise(leg, -lowest);
    }
}

// Adds one arm, from the shoulder down: a short sleeve, then the bare
// forearm and hand.
void addArm(Faces& faces, float side, float angle, const PersonColors& colors) {
    const float left = kShoulderLeft * side;
    const std::size_t first = faces.size();
    addColumn(faces, box({0.0F, left}, 0.05F, 0.045F), 1.12F, 1.44F, colors.shirt);
    addColumn(faces, box({0.0F, left}, 0.04F, 0.038F), 0.78F, 1.12F, colors.skin);
    swing(std::span(faces).subspan(first), kShoulderHeight, angle);
}

// Adds one arm that reaches out to the gun: swung up by `raise`, and turned
// toward the middle by `inward`.
void addGunArm(Faces& faces, float side, float raise, float inward, const PersonColors& colors) {
    const std::size_t first = faces.size();
    addArm(faces, side, raise, colors);
    turn(std::span(faces).subspan(first), {0.0F, kShoulderLeft * side}, -side * inward);
}

// Adds the gun. It lies along the middle, from the chest forward, at chest
// height. It is five plain boxes and no copy of a real gun: the magazine
// stands in front of the grip, and a thin stock reaches back to the chest.
void addGun(Faces& faces) {
    const auto part = [&faces](float back, float front, float halfWidth, float bottom, float top) {
        addColumn(faces, box({(back + front) / 2.0F, 0.0F}, (front - back) / 2.0F, halfWidth),
                  bottom, top, kGunColor);
    };
    part(0.18F, 0.36F, 0.03F, 1.23F, 1.3F);      // the stock
    part(0.36F, 0.62F, 0.05F, 1.21F, 1.32F);     // the body
    part(0.62F, kGunReach, 0.03F, 1.24F, 1.29F); // the barrel
    part(0.42F, 0.47F, 0.025F, 1.09F, 1.21F);    // the grip
    part(0.54F, 0.59F, 0.025F, 1.0F, 1.21F);     // the magazine
}

// Adds the body, the neck and the head. They do not swing.
void addTrunk(Faces& faces, const PersonColors& colors) {
    // The body is wider than it is deep. Its top slopes in, as shoulders do.
    // It is a little deeper than a real chest, so from above it shows as an
    // orange ring around the head, not a thin stripe. That reads better
    // when the camera zooms out and the player gets small on screen.
    const Ring body = oval({0.0F, 0.0F}, 0.16F, 0.205F);
    const Ring shoulders = shrunk(body, {0.0F, 0.0F}, 0.8F, 0.88F);
    // The head sits a little forward of the body's middle.
    constexpr Vec2 kHeadCenter{0.02F, 0.0F};
    const Ring head = oval(kHeadCenter, 0.105F, 0.09F);
    const Ring crown = shrunk(head, kHeadCenter, 0.6F, 0.6F);
    addColumn(faces, body, 0.85F, 1.36F, colors.shirt);
    addBand(faces, body, 1.36F, shoulders, 1.45F, colors.shirt);
    addColumn(faces, oval({0.01F, 0.0F}, 0.05F, 0.05F), 1.4F, 1.54F, colors.skin); // neck
    addColumn(faces, head, 1.52F, 1.66F, colors.skin);                             // the face
    addBand(faces, head, 1.66F, crown, kPersonHeight, colors.hair);
}

// Builds the faces of a person, tipped back by `tipBack`. See
// buildPersonMesh() and buildTippedPersonMesh().
Faces buildFaces(float walkPhase, float stride, const PersonColors& colors, float tipBack,
                 Hands hands) {
    // The legs swing opposite each other, and each arm swings opposite the
    // leg on its own side. A sine wave makes the swing smooth: it is 0 at
    // phase 0 and 0.5, where the legs pass each other.
    const float wave = std::sin(kTwoPi * walkPhase) * stride;
    const float legAngle = kLegSwing * wave;
    const float armAngle = kArmSwing * wave;

    Faces faces;
    faces.reserve(kPersonTriangles + (hands == Hands::Gun ? kGunTriangles : 0));
    addLeg(faces, 1.0F, legAngle, colors);
    const std::size_t leftLegEnd = faces.size();
    addLeg(faces, -1.0F, -legAngle, colors);
    // A long stride lifts both feet a little off the ground. Lower the whole
    // body until the lower foot stands on the ground again. So the body dips
    // at the widest step and rises as the legs pass, as a walking body does.
    // The span is used at once, before more faces are added.
    const std::span<const Face> legs = faces;
    const float drop =
        std::min(lowestOf(legs.first(leftLegEnd)), lowestOf(legs.subspan(leftLegEnd)));
    addTrunk(faces, colors);
    if (hands == Hands::Gun) {
        addGunArm(faces, 1.0F, kLeftArmRaise, kLeftArmInward, colors);
        addGunArm(faces, -1.0F, kRightArmRaise, kRightArmInward, colors);
        addGun(faces);
    } else {
        addArm(faces, 1.0F, -armAngle, colors);
        addArm(faces, -1.0F, armAngle, colors);
    }
    raise(faces, -drop);

    if (tipBack != 0.0F) {
        // swing() turns faces around a hinge line that runs left to right.
        // With the hinge on the ground, the whole body is above it. So a
        // positive angle moves the body backward, and the head most of all.
        swing(faces, 0.0F, tipBack);
        // The heels and the back of the body turn down below the ground.
        // Lift the body until its lowest point rests on the ground.
        raise(faces, -lowestOf(faces));
    }
    return faces;
}

} // namespace

MeshData buildPersonMesh(float walkPhase, float stride, const PersonColors& colors, Hands hands) {
    MeshData mesh;
    addFaces(mesh, buildFaces(walkPhase, stride, colors, 0.0F, hands), toRender);
    return mesh;
}

MeshData buildTippedPersonMesh(float walkPhase, float stride, const PersonColors& colors,
                               float tipBack, Hands hands) {
    // The light goes on last, so it follows the faces where they now point.
    MeshData mesh;
    addFaces(mesh, buildFaces(walkPhase, stride, colors, tipBack, hands), toRender);
    return mesh;
}

void addPlacedPerson(MeshData& mesh, const PersonShape& shape, const PersonPlacement& placement) {
    const float c = std::cos(placement.facing);
    const float s = std::sin(placement.facing);
    // Each corner goes the same two steps as in buildTippedPersonMesh() and
    // then placeMesh(), with the same math in the same order. So the result
    // is the same, down to the last bit.
    addFaces(mesh,
             buildFaces(shape.walkPhase, shape.stride, shape.colors, shape.tipBack, shape.hands),
             [&placement, c, s](BodyPoint p) {
                 return placePoint(toRender(p), placement.position, c, s, placement.scale);
             });
}

MeshData placeMesh(const MeshData& mesh, Vec2 position, float facing, float scale) {
    const float c = std::cos(facing);
    const float s = std::sin(facing);
    MeshData placed;
    placed.positions.reserve(mesh.positions.size());
    for (const Vec3 p : mesh.positions) {
        placed.positions.push_back(placePoint(p, position, c, s, scale));
    }
    placed.uvs = mesh.uvs;
    placed.colors = mesh.colors;
    return placed;
}

} // namespace haganav::core
