#include "core/art/person_mesh.hpp"

#include "core/map/prop_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <utility>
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

using Triangle = std::array<BodyPoint, 3>;

// An outline seen from above, counter-clockwise. In each Vec2, x is forward
// and y is left.
using Ring = std::vector<Vec2>;

// One solid piece of the body in one color, such as a sleeve or a shoe.
struct Piece {
    std::vector<Triangle> triangles;
    Rgba color;
};

// A rectangle outline around `center`.
Ring box(Vec2 center, float halfForward, float halfLeft) {
    return {{center.x - halfForward, center.y - halfLeft},
            {center.x + halfForward, center.y - halfLeft},
            {center.x + halfForward, center.y + halfLeft},
            {center.x - halfForward, center.y + halfLeft}};
}

// An eight-sided outline that is close to an ellipse.
Ring oval(Vec2 center, float radiusForward, float radiusLeft) {
    constexpr int kSides = 8;
    Ring ring;
    ring.reserve(kSides);
    for (int i = 0; i < kSides; ++i) {
        // Half a side's turn first, so a flat side faces forward.
        const float a = (static_cast<float>(i) + 0.5F) * kTwoPi / kSides;
        ring.push_back(
            {center.x + (radiusForward * std::cos(a)), center.y + (radiusLeft * std::sin(a))});
    }
    return ring;
}

// The same outline, shrunk toward `center` by `factorForward` and `factorLeft`.
Ring shrunk(const Ring& ring, Vec2 center, float factorForward, float factorLeft) {
    Ring out;
    out.reserve(ring.size());
    for (const Vec2 p : ring) {
        out.push_back({center.x + ((p.x - center.x) * factorForward),
                       center.y + ((p.y - center.y) * factorLeft)});
    }
    return out;
}

// A closed solid between two outlines: `bottom` at height `bottomUp` and
// `top` at `topUp`. Both have the same number of points. It gets a top, a
// bottom, and one wall between each pair of neighbor points.
//
// The winding rule: a triangle is counter-clockwise seen from its outer
// side. The top fan is counter-clockwise from above, so it faces up. The
// bottom fan goes the other way, so it faces down. Each wall goes bottom,
// next bottom, next top, top, which faces out of a counter-clockwise outline.
Piece band(const Ring& bottom, float bottomUp, const Ring& top, float topUp, Rgba color) {
    Piece piece{{}, color};
    const auto at = [](Vec2 p, float up) { return BodyPoint{p.x, p.y, up}; };
    const std::size_t n = bottom.size();
    // A person is built many times a frame, once for each pedestrian. So ask
    // for the memory once: n - 2 triangles on the top, as many on the
    // bottom, and 2 on each of the n walls.
    if (n >= 2) {
        piece.triangles.reserve((2 * (n - 2)) + (2 * n));
    }
    for (std::size_t i = 1; i + 1 < n; ++i) {
        piece.triangles.push_back({at(top[0], topUp), at(top[i], topUp), at(top[i + 1], topUp)});
        piece.triangles.push_back(
            {at(bottom[0], bottomUp), at(bottom[i + 1], bottomUp), at(bottom[i], bottomUp)});
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t next = (i + 1) % n;
        const BodyPoint b0 = at(bottom[i], bottomUp);
        const BodyPoint b1 = at(bottom[next], bottomUp);
        const BodyPoint t1 = at(top[next], topUp);
        const BodyPoint t0 = at(top[i], topUp);
        piece.triangles.push_back({b0, b1, t1});
        piece.triangles.push_back({b0, t1, t0});
    }
    return piece;
}

// A straight upright piece: the same outline at the bottom and the top.
Piece column(const Ring& outline, float bottomUp, float topUp, Rgba color) {
    return band(outline, bottomUp, outline, topUp, color);
}

// Swings a limb on its hinge, a line that runs left to right at height
// `hingeUp`. A positive angle moves the lower end forward. It is a turn in
// the forward-up plane, so the triangles keep their winding.
void swing(std::vector<Piece>& limb, float hingeUp, float angle) {
    const float c = std::cos(angle);
    const float s = std::sin(angle);
    for (Piece& piece : limb) {
        for (Triangle& triangle : piece.triangles) {
            for (BodyPoint& p : triangle) {
                const float below = p.up - hingeUp; // negative under the hinge
                p = {(p.forward * c) - (below * s), p.left,
                     hingeUp + (p.forward * s) + (below * c)};
            }
        }
    }
}

// The lowest height of any point in the pieces.
float lowestOf(const std::vector<Piece>& pieces) {
    float lowest = std::numeric_limits<float>::infinity();
    for (const Piece& piece : pieces) {
        for (const Triangle& triangle : piece.triangles) {
            for (const BodyPoint& p : triangle) {
                lowest = std::min(lowest, p.up);
            }
        }
    }
    return lowest;
}

// Moves the pieces up by `meters` (down, if it is negative).
void raise(std::vector<Piece>& pieces, float meters) {
    for (Piece& piece : pieces) {
        for (Triangle& triangle : piece.triangles) {
            for (BodyPoint& p : triangle) {
                p.up += meters;
            }
        }
    }
}

Vec3 toRender(BodyPoint p) {
    // Forward is +x (east) and left is north, which is -z in render space.
    return groundToRender({p.forward, p.left}, p.up);
}

// Adds the pieces to the mesh. Each triangle's color is darker the more its
// face turns away from straight up.
void addPieces(MeshData& mesh, const std::vector<Piece>& pieces) {
    std::size_t corners = 0;
    for (const Piece& piece : pieces) {
        corners += 3 * piece.triangles.size();
    }
    mesh.positions.reserve(mesh.positions.size() + corners);
    mesh.uvs.reserve(mesh.uvs.size() + corners);
    mesh.colors.reserve(mesh.colors.size() + corners);
    for (const Piece& piece : pieces) {
        for (const Triangle& t : piece.triangles) {
            // The face's normal is the cross product of two edges. Only its
            // up part and its length are needed.
            const BodyPoint u{t[1].forward - t[0].forward, t[1].left - t[0].left,
                              t[1].up - t[0].up};
            const BodyPoint v{t[2].forward - t[0].forward, t[2].left - t[0].left,
                              t[2].up - t[0].up};
            const float nForward = (u.left * v.up) - (u.up * v.left);
            const float nLeft = (u.up * v.forward) - (u.forward * v.up);
            const float nUp = (u.forward * v.left) - (u.left * v.forward);
            const float length = std::sqrt((nForward * nForward) + (nLeft * nLeft) + (nUp * nUp));
            if (!(length > 0.0F)) {
                continue; // a triangle with no area draws nothing
            }
            const float upness = std::max(0.0F, nUp / length);
            const Rgba color = scaled(piece.color, 1.0F - (kSideDarkening * (1.0F - upness)));
            mesh.addTriangle(toRender(t[0]), toRender(t[1]), toRender(t[2]), color);
        }
    }
}

// One leg, from the hip down, with its shoe. `side` is +1 for the left leg
// and -1 for the right one.
std::vector<Piece> leg(float side, float angle, const PersonColors& colors) {
    const float left = 0.1F * side;
    // push_back() moves each new piece in. A {...} list would copy them.
    std::vector<Piece> limb;
    limb.reserve(2);
    limb.push_back(column(box({0.0F, left}, 0.07F, 0.065F), 0.1F, kHipHeight, colors.trousers));
    // The shoe sticks out in front of the leg, as a foot does.
    limb.push_back(column(box({0.05F, left}, 0.12F, 0.055F), 0.0F, 0.1F, colors.shoes));
    swing(limb, kHipHeight, angle);
    // A small swing tips the sole, so its heel or toe dips a few millimeters
    // into the ground. Raise the leg until that corner is on the ground.
    const float lowest = lowestOf(limb);
    if (lowest < 0.0F) {
        raise(limb, -lowest);
    }
    return limb;
}

// One arm, from the shoulder down: a short sleeve, then the bare forearm
// and hand.
std::vector<Piece> arm(float side, float angle, const PersonColors& colors) {
    const float left = 0.25F * side;
    std::vector<Piece> limb;
    limb.reserve(2);
    limb.push_back(column(box({0.0F, left}, 0.05F, 0.045F), 1.12F, 1.44F, colors.shirt));
    limb.push_back(column(box({0.0F, left}, 0.04F, 0.038F), 0.78F, 1.12F, colors.skin));
    swing(limb, kShoulderHeight, angle);
    return limb;
}

// The body, the neck and the head. They do not swing.
std::vector<Piece> trunk(const PersonColors& colors) {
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
    std::vector<Piece> pieces;
    pieces.reserve(5);
    pieces.push_back(column(body, 0.85F, 1.36F, colors.shirt));
    pieces.push_back(band(body, 1.36F, shoulders, 1.45F, colors.shirt));
    pieces.push_back(column(oval({0.01F, 0.0F}, 0.05F, 0.05F), 1.4F, 1.54F, colors.skin)); // neck
    pieces.push_back(column(head, 1.52F, 1.66F, colors.skin)); // the face
    pieces.push_back(band(head, 1.66F, crown, kPersonHeight, colors.hair));
    return pieces;
}

} // namespace

MeshData buildPersonMesh(float walkPhase, float stride, const PersonColors& colors) {
    return buildTippedPersonMesh(walkPhase, stride, colors, 0.0F);
}

MeshData buildTippedPersonMesh(float walkPhase, float stride, const PersonColors& colors,
                               float tipBack) {
    // The legs swing opposite each other, and each arm swings opposite the
    // leg on its own side. A sine wave makes the swing smooth: it is 0 at
    // phase 0 and 0.5, where the legs pass each other.
    const float wave = std::sin(kTwoPi * walkPhase) * stride;
    const float legAngle = kLegSwing * wave;
    const float armAngle = kArmSwing * wave;
    std::vector<Piece> leftLeg = leg(1.0F, legAngle, colors);
    std::vector<Piece> rightLeg = leg(-1.0F, -legAngle, colors);
    // A long stride lifts both feet a little off the ground. Lower the whole
    // body until the lower foot stands on the ground again. So the body dips
    // at the widest step and rises as the legs pass, as a walking body does.
    const float drop = std::min(lowestOf(leftLeg), lowestOf(rightLeg));

    // The parts are moved into one list, not copied. std::ranges::move hands
    // over each piece's triangles, so no triangle is copied. The legs are
    // not used after this.
    std::vector<Piece> body;
    body.reserve(13); // 2 pieces per leg and arm, and 5 in the trunk
    const auto take = [&body](std::vector<Piece> part) {
        std::ranges::move(part, std::back_inserter(body));
    };
    take(std::move(leftLeg));
    take(std::move(rightLeg));
    take(trunk(colors));
    take(arm(1.0F, -armAngle, colors));
    take(arm(-1.0F, armAngle, colors));
    raise(body, -drop);

    if (tipBack != 0.0F) {
        // swing() turns pieces around a hinge line that runs left to right.
        // With the hinge on the ground, the whole body is above it. So a
        // positive angle moves the body backward, and the head most of all.
        swing(body, 0.0F, tipBack);
        // The heels and the back of the body turn down below the ground.
        // Lift the body until its lowest point rests on the ground.
        raise(body, -lowestOf(body));
    }

    // The light goes on last, so it follows the faces where they now point.
    MeshData mesh;
    addPieces(mesh, body);
    return mesh;
}

MeshData placeMesh(const MeshData& mesh, Vec2 position, float facing, float scale) {
    const float c = std::cos(facing);
    const float s = std::sin(facing);
    MeshData placed;
    placed.positions.reserve(mesh.positions.size());
    for (const Vec3 p : mesh.positions) {
        // Back to the ground plane (render z is minus north), turn, grow, move.
        const Vec2 ground{p.x, -p.z};
        const Vec2 turned{(ground.x * c) - (ground.y * s), (ground.x * s) + (ground.y * c)};
        placed.positions.push_back(groundToRender(
            {position.x + (turned.x * scale), position.y + (turned.y * scale)}, p.y * scale));
    }
    placed.uvs = mesh.uvs;
    placed.colors = mesh.colors;
    return placed;
}

} // namespace haganav::core
