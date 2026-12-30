#include "core/art/car_mesh.hpp"

#include "core/map/prop_geometry.hpp"
#include "core/map/sun_shadow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kTwoPi = 2.0F * std::numbers::pi_v<float>;

// The car is designed at life size, 4.4 m long and 1.8 m wide. All the
// lengths below are for that size. buildCarMesh() then stretches the car to
// the asked size. Heights do not stretch.
constexpr Vec2 kDesignHalfSize{2.2F, 0.9F};

// The lower body is four outlines stacked from the underside to the hood.
// Heights are in meters above the ground.
constexpr float kSillHeight = 0.28F;  // the underside, tucked in a little
constexpr float kBumperHeight = 0.5F; // the sides go straight up from here
constexpr float kBeltHeight = 0.8F;   // to here, and then round in
constexpr float kHoodHeight = 0.9F;   // the top of the hood and the trunk
constexpr float kBodyHalfLength = 2.19F;
constexpr float kBodyHalfWidth = 0.84F; // the wheels stick out past this

// The cabin sits on the body, set back from the front. Its sides lean in,
// so the roof is smaller than the cabin's base.
constexpr float kCabinFront = 0.7F; // the bottom of the windshield
constexpr float kCabinBack = -1.4F; // the bottom of the rear window
constexpr float kCabinHalfWidth = 0.76F;
constexpr float kRoofFront = 0.15F;
constexpr float kRoofBack = -1.0F;
constexpr float kRoofHalfWidth = 0.64F;
// Above this height, the windshield and the rear window show a lighter
// reflection of the sky.
constexpr float kReflectionHeight = 1.22F;

// A stripe is 0.6 m wide, a third of the car's width. The player's car and
// a police car use the same one.
constexpr float kStripeHalfWidth = 0.3F;

// The light bar of a police car: two lamps side by side, in the middle of
// the roof.
constexpr float kLampBoxLength = 0.44F; // along the car
constexpr float kLampBoxWidth = 0.6F;   // across it, for one lamp
constexpr float kLampBoxHeight = 0.12F;
constexpr float kLightBarMiddle = (kRoofFront + kRoofBack) / 2.0F;
static_assert(kLampBoxWidth <= kRoofHalfWidth && kLampBoxLength <= kRoofFront - kRoofBack,
              "the light bar must fit on the roof");

// Each wheel is a six-sided tire. Its outer side is 2 cm past the half
// width of 0.9 m, so the wheels show a little beside the body from above.
constexpr float kWheelRadius = 0.34F;
constexpr float kWheelWidth = 0.22F;
constexpr float kWheelOuter = 0.92F;
constexpr float kAxleForward = 1.36F; // each axle is this far from the middle

// The lamps sit on the four corners: headlights at the front, tail lights
// at the back. Each one pokes 1 cm out of the body and 2 cm above the hood,
// so it shows from above and from the front or the back.
constexpr float kLampFront = 2.2F;
constexpr float kLampDepth = 0.16F;
constexpr float kLampInner = 0.3F;
constexpr float kLampOuter = 0.56F;
constexpr float kLampBottom = 0.62F;
constexpr float kLampTop = 0.92F;

// A point in the car's own space: `forward` along the car, `left` across
// it and `up` above the ground. These form the same right-handed axes as
// the ground plane (x east, y north) with up.
struct CarPoint {
    float forward = 0.0F;
    float left = 0.0F;
    float up = 0.0F;
};

// An outline seen from above, counter-clockwise. In each Vec2, x is
// forward and y is left.
using Ring = std::vector<Vec2>;

CarPoint at(Vec2 p, float up) {
    return {p.x, p.y, up};
}

CarPoint minus(CarPoint a, CarPoint b) {
    return {a.forward - b.forward, a.left - b.left, a.up - b.up};
}

// The cross product. For two edges of a triangle, it points out of the
// side from which the corners go counter-clockwise.
CarPoint cross(CarPoint u, CarPoint v) {
    return {(u.left * v.up) - (u.up * v.left), (u.up * v.forward) - (u.forward * v.up),
            (u.forward * v.left) - (u.left * v.forward)};
}

float dot(CarPoint a, CarPoint b) {
    return (a.forward * b.forward) + (a.left * b.left) + (a.up * b.up);
}

Vec3 toRender(CarPoint p) {
    // Forward is +x (east) and left is north, which is -z in render space.
    return groundToRender({p.forward, p.left}, p.up);
}

// A rectangle seen from above: from `back` to `front` along the car, and
// from `right` to `left` across it. Its four walls, in order, are the right
// side, the front, the left side and the back.
Ring rectangle(float back, float front, float right, float left) {
    return {{back, right}, {front, right}, {front, left}, {back, left}};
}

// A rectangle centered across the car, with its four corners cut off at a
// slant. From above, that reads as rounded corners.
Ring chamferedBox(float halfLength, float halfWidth, float cutForward, float cutLeft) {
    return {{-halfLength, -halfWidth + cutLeft},   {-halfLength + cutForward, -halfWidth},
            {halfLength - cutForward, -halfWidth}, {halfLength, -halfWidth + cutLeft},
            {halfLength, halfWidth - cutLeft},     {halfLength - cutForward, halfWidth},
            {-halfLength + cutForward, halfWidth}, {-halfLength, halfWidth - cutLeft}};
}

// The part of a convex outline where dot(p, direction) >= offset: one side
// of a straight cut. This is one step of the Sutherland-Hodgman clipping
// method. Walk around the outline. Keep each corner on the kept side, and
// add a new corner wherever an edge crosses the cut. The result is convex
// and counter-clockwise too.
Ring cut(const Ring& ring, Vec2 direction, float offset) {
    Ring out;
    const std::size_t n = ring.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % n];
        const float da = (a.x * direction.x) + (a.y * direction.y) - offset;
        const float db = (b.x * direction.x) + (b.y * direction.y) - offset;
        if (da >= 0.0F) {
            out.push_back(a);
        }
        if ((da >= 0.0F) != (db >= 0.0F)) {
            // da and db have opposite signs, so da - db is never 0.
            const float t = da / (da - db);
            out.push_back({a.x + ((b.x - a.x) * t), a.y + ((b.y - a.y) * t)});
        }
    }
    return out;
}

// An outline cut into three lanes along the car. The middle lane is as wide
// as a stripe, so the stripe can take its own color there.
struct Lanes {
    Ring left;
    Ring middle;
    Ring right;
};

Lanes lanesOf(const Ring& ring) {
    constexpr Vec2 kTowardLeft{0.0F, 1.0F};
    constexpr Vec2 kTowardRight{0.0F, -1.0F};
    return {
        .left = cut(ring, kTowardLeft, kStripeHalfWidth),
        .middle = cut(cut(ring, kTowardLeft, -kStripeHalfWidth), kTowardRight, -kStripeHalfWidth),
        .right = cut(ring, kTowardRight, kStripeHalfWidth),
    };
}

// Collects the car's flat faces as shaded triangles. Faces are given at the
// design size. The painter stretches them to the asked size and darkens
// each one by how it faces the sun.
class CarPainter {
public:
    CarPainter(Vec2 halfSize, float heading)
        : stretch_{halfSize.x / kDesignHalfSize.x, halfSize.y / kDesignHalfSize.y},
          headingCos_{std::cos(heading)}, headingSin_{std::sin(heading)} {}

    // Adds a flat, convex polygon. Its corners go around its edge in order.
    // `outward` points out of the solid the polygon belongs to. The polygon
    // then turns its front that way, because the GPU skips the back side of
    // a triangle. So the caller never has to work out the corner order.
    void polygon(std::span<const CarPoint> corners, CarPoint outward, Rgba color) {
        if (corners.size() < 3) {
            return;
        }
        // Split the polygon into a fan of triangles around corner 0. The
        // sum of their cross products points the way the polygon faces.
        CarPoint normal;
        for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
            const CarPoint n =
                cross(minus(corners[i], corners[0]), minus(corners[i + 1], corners[0]));
            normal = {normal.forward + n.forward, normal.left + n.left, normal.up + n.up};
        }
        // If it faces in, go around the other way.
        const bool flip = dot(normal, outward) < 0.0F;
        for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
            if (flip) {
                triangle(corners[0], corners[i + 1], corners[i], color);
            } else {
                triangle(corners[0], corners[i], corners[i + 1], color);
            }
        }
    }

    // A flat top (facing up) or bottom (facing down) over a whole outline.
    void cap(const Ring& ring, float up, bool facesUp, Rgba color) {
        std::vector<CarPoint> corners;
        corners.reserve(ring.size());
        for (const Vec2 p : ring) {
            corners.push_back(at(p, up));
        }
        polygon(corners, {0.0F, 0.0F, facesUp ? 1.0F : -1.0F}, color);
    }

    // The walls between two outlines with the same number of points:
    // `bottom` at height `bottomUp` and `top` at `topUp`. Wall i runs from
    // point i to point i + 1, and takes colors[i]. With fewer colors than
    // walls, the colors repeat, so one color paints every wall.
    void walls(const Ring& bottom, float bottomUp, const Ring& top, float topUp,
               std::span<const Rgba> colors) {
        const std::size_t n = bottom.size();
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t next = (i + 1) % n;
            const std::array<CarPoint, 4> quad{at(bottom[i], bottomUp), at(bottom[next], bottomUp),
                                               at(top[next], topUp), at(top[i], topUp)};
            // The outline goes counter-clockwise, so the outside is to the
            // right of each edge.
            const Vec2 edge{bottom[next].x - bottom[i].x, bottom[next].y - bottom[i].y};
            polygon(quad, {edge.y, -edge.x, 0.0F}, colors[i % colors.size()]);
        }
    }

    // A closed upright block: the same outline at the bottom and the top.
    void column(const Ring& outline, float bottomUp, float topUp, Rgba color) {
        walls(outline, bottomUp, outline, topUp, std::array{color});
        cap(outline, bottomUp, false, color);
        cap(outline, topUp, true, color);
    }

    // Hands over the finished mesh. std::move avoids copying the vectors.
    [[nodiscard]] MeshData take() { return std::move(mesh_); }

private:
    void triangle(CarPoint a, CarPoint b, CarPoint c, Rgba color) {
        a = stretched(a);
        b = stretched(b);
        c = stretched(c);
        const CarPoint n = cross(minus(b, a), minus(c, a));
        const float length = std::sqrt(dot(n, n));
        if (!(length > 0.0F)) {
            return; // a triangle with no area draws nothing
        }
        // A face is shaded like a wall of the city: by which way it faces
        // in the world, so turn its direction by the heading. A face that
        // looks straight up is fully lit. A slanted face, such as the
        // windshield, is in between, by how much it leans.
        const float lean = std::hypot(n.forward, n.left) / length;
        const Vec2 facing{(n.forward * headingCos_) - (n.left * headingSin_),
                          (n.forward * headingSin_) + (n.left * headingCos_)};
        const float shade = 1.0F - ((1.0F - sunShade(facing)) * lean);
        mesh_.addTriangle(toRender(a), toRender(b), toRender(c), scaled(color, shade));
    }

    [[nodiscard]] CarPoint stretched(CarPoint p) const {
        return {p.forward * stretch_.x, p.left * stretch_.y, p.up};
    }

    Vec2 stretch_;
    float headingCos_;
    float headingSin_;
    MeshData mesh_;
};

// The color of the middle lane on each top of a car. Without a stripe, the
// lane simply takes the body color. So the triangles stay the same, and only
// the colors change.
struct StripeColors {
    Rgba front; // the hood and the roof
    Rgba trunk;
};

// A flat top with a stripe along its middle.
void addStripedTop(CarPainter& paint, const Ring& ring, float up, Rgba body, Rgba stripe) {
    const Lanes lanes = lanesOf(ring);
    paint.cap(lanes.left, up, true, body);
    paint.cap(lanes.middle, up, true, stripe);
    paint.cap(lanes.right, up, true, body);
}

// The lower body, from the underside up to the hood and the trunk.
void addBody(CarPainter& paint, Rgba body, StripeColors stripe) {
    const Ring underside = chamferedBox(2.12F, 0.8F, 0.42F, 0.26F);
    const Ring side = chamferedBox(kBodyHalfLength, kBodyHalfWidth, 0.42F, 0.26F);
    const Ring top = chamferedBox(2.08F, 0.78F, 0.38F, 0.22F);
    const std::array bodyColor{body};
    paint.walls(underside, kSillHeight, side, kBumperHeight, bodyColor);
    paint.walls(side, kBumperHeight, side, kBeltHeight, bodyColor);
    paint.walls(side, kBeltHeight, top, kHoodHeight, bodyColor);
    paint.cap(underside, kSillHeight, false, body);

    // The top is the hood, the floor of the cabin (hidden under it) and the
    // trunk. It is cut into lanes, so the middle can take a stripe. The hood,
    // in front of the windshield, has its own color: the player's stripe
    // does not cover the trunk, but the stripe of a police car does.
    const Lanes lanes = lanesOf(top);
    paint.cap(lanes.left, kHoodHeight, true, body);
    paint.cap(lanes.right, kHoodHeight, true, body);
    paint.cap(cut(lanes.middle, {1.0F, 0.0F}, kCabinFront), kHoodHeight, true, stripe.front);
    paint.cap(cut(lanes.middle, {-1.0F, 0.0F}, -kCabinFront), kHoodHeight, true, stripe.trunk);
}

// The cabin: dark windows all around, under a roof.
void addCabin(CarPainter& paint, Rgba body, Rgba stripe) {
    const Ring base = rectangle(kCabinBack, kCabinFront, -kCabinHalfWidth, kCabinHalfWidth);
    const Ring roof = rectangle(kRoofBack, kRoofFront, -kRoofHalfWidth, kRoofHalfWidth);
    // Where the leaning walls reach the reflection height.
    const float t = (kReflectionHeight - kHoodHeight) / (kCarBodyHeight - kHoodHeight);
    const float glassHalfWidth = lerp(kCabinHalfWidth, kRoofHalfWidth, t);
    const Ring glassLine =
        rectangle(lerp(kCabinBack, kRoofBack, t), lerp(kCabinFront, kRoofFront, t), -glassHalfWidth,
                  glassHalfWidth);
    paint.walls(base, kHoodHeight, glassLine, kReflectionHeight, std::array{kCarWindow});
    // A rectangle's walls are the right side, the front, the left side and
    // the back. So the windshield and the rear window get the reflection.
    paint.walls(glassLine, kReflectionHeight, roof, kCarBodyHeight,
                std::array{kCarWindow, kCarWindowReflection, kCarWindow, kCarWindowReflection});
    paint.cap(base, kHoodHeight, false, body);

    addStripedTop(paint, roof, kCarBodyHeight, body, stripe);
}

// The light bar of a police car, on the roof. Its two lamps are dark.
void addLightBar(CarPainter& paint) {
    constexpr float kBack = kLightBarMiddle - (kLampBoxLength / 2.0F);
    constexpr float kFront = kLightBarMiddle + (kLampBoxLength / 2.0F);
    constexpr float kTop = kCarBodyHeight + kLampBoxHeight;
    paint.column(rectangle(kBack, kFront, 0.0F, kLampBoxWidth), kCarBodyHeight, kTop,
                 kLightBarLeftDark);
    paint.column(rectangle(kBack, kFront, -kLampBoxWidth, 0.0F), kCarBodyHeight, kTop,
                 kLightBarRightDark);
}

// One wheel, centered `axle` meters forward of the middle. `side` is +1
// for a left wheel and -1 for a right one.
void addWheel(CarPainter& paint, float axle, float side) {
    constexpr std::size_t kSides = 6;
    // A hexagon's flat side is sqrt(3)/2 of the radius from its center. So
    // the hub sits that high, and the tire stands on a flat side.
    constexpr float kHubHeight = kWheelRadius * std::numbers::sqrt3_v<float> / 2.0F;
    const float outer = side * kWheelOuter;
    const float inner = side * (kWheelOuter - kWheelWidth);
    std::array<CarPoint, kSides> outerRim;
    std::array<CarPoint, kSides> innerRim;
    for (std::size_t k = 0; k < kSides; ++k) {
        const float a = static_cast<float>(k) * kTwoPi / static_cast<float>(kSides);
        const float forward = axle + (kWheelRadius * std::cos(a));
        const float up = kHubHeight + (kWheelRadius * std::sin(a));
        outerRim.at(k) = {forward, outer, up};
        innerRim.at(k) = {forward, inner, up};
    }
    paint.polygon(outerRim, {0.0F, side, 0.0F}, kCarTire);
    paint.polygon(innerRim, {0.0F, -side, 0.0F}, kCarTire);
    // The tread: one flat strip between each pair of neighbor corners.
    for (std::size_t k = 0; k < kSides; ++k) {
        const std::size_t next = (k + 1) % kSides;
        const float middle = (static_cast<float>(k) + 0.5F) * kTwoPi / static_cast<float>(kSides);
        const std::array<CarPoint, 4> tread{innerRim.at(k), outerRim.at(k), outerRim.at(next),
                                            innerRim.at(next)};
        paint.polygon(tread, {std::cos(middle), 0.0F, std::sin(middle)}, kCarTire);
    }
}

// The two headlights and the two tail lights.
void addLamps(CarPainter& paint) {
    for (const float side : {1.0F, -1.0F}) {
        const float a = side * kLampInner;
        const float b = side * kLampOuter;
        const float right = std::min(a, b);
        const float left = std::max(a, b);
        paint.column(rectangle(kLampFront - kLampDepth, kLampFront, right, left), kLampBottom,
                     kLampTop, kCarHeadlight);
        paint.column(rectangle(-kLampFront, -kLampFront + kLampDepth, right, left), kLampBottom,
                     kLampTop, kCarTailLight);
    }
}

// True if a car can be built with this size and heading. The finite tests
// come first: NaN is not <= 0, so the size tests would miss it. A NaN would
// turn into broken colors and corners.
bool canBuild(Vec2 halfSize, float heading) {
    return isFinite(halfSize) && std::isfinite(heading) && halfSize.x > 0.0F && halfSize.y > 0.0F;
}

} // namespace

CarColors carColors(std::uint32_t look) {
    return {kCarBodyColors.at(look % kCarBodyColors.size())};
}

MeshData buildCarMesh(Vec2 halfSize, float heading, const CarColors& colors, bool playerAccent) {
    if (!canBuild(halfSize, heading)) {
        return {};
    }
    CarPainter paint(halfSize, heading);
    // The car's own stripe comes first. So a police car never shows the
    // player's orange one, whatever the caller asks for.
    const StripeColors stripe{
        .front = colors.stripe.value_or(playerAccent ? kPlayerCarStripe : colors.body),
        .trunk = colors.stripe.value_or(colors.body),
    };
    addBody(paint, colors.body, stripe);
    addCabin(paint, colors.body, stripe.front);
    for (const float side : {1.0F, -1.0F}) {
        addWheel(paint, kAxleForward, side);
        addWheel(paint, -kAxleForward, side);
    }
    addLamps(paint);
    if (colors.lightBar) {
        addLightBar(paint);
    }
    return paint.take();
}

MeshData buildFarCarMesh(Vec2 halfSize, float heading, const CarColors& colors) {
    if (!canBuild(halfSize, heading)) {
        return {};
    }
    CarPainter paint(halfSize, heading);
    // Most far cars have no stripe. Then each top stays one plain face, so
    // hundreds of them cost no extra triangles.
    const auto addTop = [&](const Ring& ring, float up) {
        if (colors.stripe) {
            addStripedTop(paint, ring, up, colors.body, *colors.stripe);
        } else {
            paint.cap(ring, up, true, colors.body);
        }
    };
    // The body: one plain block from the ground to the hood.
    const Ring body =
        rectangle(-kDesignHalfSize.x, kDesignHalfSize.x, -kDesignHalfSize.y, kDesignHalfSize.y);
    paint.walls(body, 0.0F, body, kHoodHeight, std::array{colors.body});
    addTop(body, kHoodHeight);
    // The cabin has the same leaning windows as the full car. So from above
    // it still shows a dark ring of glass around the roof.
    const Ring base = rectangle(kCabinBack, kCabinFront, -kCabinHalfWidth, kCabinHalfWidth);
    const Ring roof = rectangle(kRoofBack, kRoofFront, -kRoofHalfWidth, kRoofHalfWidth);
    paint.walls(base, kHoodHeight, roof, kCarBodyHeight, std::array{kCarWindow});
    addTop(roof, kCarBodyHeight);
    return paint.take();
}

} // namespace haganav::core
