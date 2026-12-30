#include "core/art/car_mesh.hpp"
#include "core/art/person_mesh.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/sun_shadow.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr Vec2 kLifeSize{2.2F, 0.9F}; // half of 4.4 m by 1.8 m
constexpr float kPi = std::numbers::pi_v<float>;

// The colors written out from docs/art-direction.md, so the test checks the
// constants against the art direction, not against themselves.
constexpr std::array<Rgba, 10> kArtDirectionBodies{{
    {0x6e, 0x2a, 0x2a, 255},
    {0xb9, 0xb8, 0xb2, 255},
    {0x2f, 0x4d, 0x4a, 255},
    {0x33, 0x48, 0x5e, 255},
    {0x7b, 0x63, 0x34, 255},
    {0x4a, 0x42, 0x52, 255},
    {0x85, 0x89, 0x8c, 255},
    {0x28, 0x28, 0x2c, 255},
    {0x8f, 0x87, 0x5f, 255},
    {0xa7, 0xa4, 0x9b, 255},
}};
constexpr Rgba kWindow{0x27, 0x30, 0x38, 255};
constexpr Rgba kReflection{0x5c, 0x6b, 0x78, 255};
constexpr Rgba kTire{0x28, 0x28, 0x2c, 255};
constexpr Rgba kHeadlight{0xff, 0xf6, 0xc8, 255};
constexpr Rgba kTailLight{0xd2, 0x30, 0x30, 255};
constexpr Rgba kAccent{0xc8, 0x64, 0x1c, 255};
constexpr Rgba kPoliceWhite{0xf2, 0xf4, 0xf7, 255};
constexpr Rgba kPoliceBlue{0x1f, 0x4f, 0xd1, 255};
constexpr Rgba kDarkBlueLamp{0x12, 0x2b, 0x66, 255};
constexpr Rgba kDarkRedLamp{0x66, 0x18, 0x18, 255};

// The full car before M7 had 218 triangles, and the far one had 20.
constexpr std::size_t kNormalTriangles = 218;
constexpr std::size_t kNormalFarTriangles = 20;

const Rgba kOffWhite = kArtDirectionBodies[1];

// If `color` is `base` darkened by the sun, the factor it was darkened by.
// scaled() rounds each channel down, so channel c came from a factor
// between c / base and (c + 1) / base. All three channels must agree on
// one factor, and it must be in the sun's range: 1 - kMaxSunDarkening to 1.
std::optional<float> shadeOf(Rgba color, Rgba base) {
    if (color.a != base.a) {
        return std::nullopt;
    }
    float low = 0.0F;
    float high = 2.0F;
    const std::array<std::uint8_t, 3> got{color.r, color.g, color.b};
    const std::array<std::uint8_t, 3> from{base.r, base.g, base.b};
    for (std::size_t i = 0; i < 3; ++i) {
        const auto c = static_cast<float>(got.at(i));
        const auto b = static_cast<float>(from.at(i));
        if (from.at(i) == 0) {
            if (got.at(i) != 0) {
                return std::nullopt;
            }
            continue;
        }
        low = std::max(low, c / b);
        high = std::min(high, (c + 1.0F) / b);
    }
    constexpr float kSlack = 1e-3F; // for float rounding
    if (low > high + kSlack || low > 1.0F + kSlack || high < 1.0F - kMaxSunDarkening - kSlack) {
        return std::nullopt;
    }
    // The true factor lies between low and high. The middle is closest.
    return std::min((low + high) / 2.0F, 1.0F);
}

bool isShadeOf(Rgba color, Rgba base) {
    return shadeOf(color, base).has_value();
}

// The mesh's volume, counted with a sign. Each triangle and the origin make
// a small pyramid. When every triangle is counter-clockwise seen from
// outside, the pyramids add up to the volume, and it is positive.
float signedVolume(const MeshData& mesh) {
    float volume = 0.0F;
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
        const Vec3 a = mesh.positions[i];
        const Vec3 b = mesh.positions[i + 1];
        const Vec3 c = mesh.positions[i + 2];
        volume += ((a.x * ((b.y * c.z) - (b.z * c.y))) + (a.y * ((b.z * c.x) - (b.x * c.z))) +
                   (a.z * ((b.x * c.y) - (b.y * c.x)))) /
                  6.0F;
    }
    return volume;
}

Vec3 normalOf(Vec3 a, Vec3 b, Vec3 c) {
    const Vec3 u{b.x - a.x, b.y - a.y, b.z - a.z};
    const Vec3 v{c.x - a.x, c.y - a.y, c.z - a.z};
    return {(u.y * v.z) - (u.z * v.y), (u.z * v.x) - (u.x * v.z), (u.x * v.y) - (u.y * v.x)};
}

float axisOf(Vec3 p, int axis) {
    if (axis == 0) {
        return p.x;
    }
    return axis == 1 ? p.y : p.z;
}

struct Box3 {
    Vec3 min{1e9F, 1e9F, 1e9F};
    Vec3 max{-1e9F, -1e9F, -1e9F};
};

Box3 boundsOf(const MeshData& mesh) {
    Box3 box;
    for (const Vec3 p : mesh.positions) {
        box.min = {std::min(box.min.x, p.x), std::min(box.min.y, p.y), std::min(box.min.z, p.z)};
        box.max = {std::max(box.max.x, p.x), std::max(box.max.y, p.y), std::max(box.max.z, p.z)};
    }
    return box;
}

// What a viewer far away sees when looking at the mesh along one axis.
// `axis` is 0 (x), 1 (y, up) or 2 (z). `from` is +1 to look from the plus
// side and -1 from the minus side. Rays run through a grid over the mesh.
// At each ray, the nearest triangle must turn its front to the viewer:
// the GPU skips a triangle that shows its back, and a hole would appear.
struct View {
    int rays = 0;     // rays that hit the mesh
    int backSeen = 0; // rays whose nearest triangle shows its back
};

View lookAt(const MeshData& mesh, int axis, float from) {
    const int u = (axis + 1) % 3;
    const int v = (axis + 2) % 3;
    const Box3 box = boundsOf(mesh);
    constexpr float kStep = 0.07F;
    View view;
    // Small odd offsets keep the rays off the edges between triangles.
    for (float a = axisOf(box.min, u) + 0.0131F; a < axisOf(box.max, u); a += kStep) {
        for (float b = axisOf(box.min, v) + 0.0077F; b < axisOf(box.max, v); b += kStep) {
            float nearest = -std::numeric_limits<float>::infinity();
            bool front = true;
            for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
                const Vec3 p0 = mesh.positions[i];
                const Vec3 p1 = mesh.positions[i + 1];
                const Vec3 p2 = mesh.positions[i + 2];
                const float x0 = axisOf(p0, u);
                const float y0 = axisOf(p0, v);
                const float x1 = axisOf(p1, u);
                const float y1 = axisOf(p1, v);
                const float x2 = axisOf(p2, u);
                const float y2 = axisOf(p2, v);
                const float area = ((x1 - x0) * (y2 - y0)) - ((x2 - x0) * (y1 - y0));
                if (std::abs(area) < 1e-7F) {
                    continue; // seen edge-on: it covers nothing
                }
                const float w1 = (((a - x0) * (y2 - y0)) - ((x2 - x0) * (b - y0))) / area;
                const float w2 = (((x1 - x0) * (b - y0)) - ((a - x0) * (y1 - y0))) / area;
                const float w0 = 1.0F - w1 - w2;
                if (w0 < 0.0F || w1 < 0.0F || w2 < 0.0F) {
                    continue; // the ray misses this triangle
                }
                const float depth = from * ((w0 * axisOf(p0, axis)) + (w1 * axisOf(p1, axis)) +
                                            (w2 * axisOf(p2, axis)));
                if (depth > nearest) {
                    nearest = depth;
                    front = axisOf(normalOf(p0, p1, p2), axis) * from > 0.0F;
                }
            }
            if (nearest > -std::numeric_limits<float>::infinity()) {
                ++view.rays;
                view.backSeen += front ? 0 : 1;
            }
        }
    }
    return view;
}

bool samePositions(const MeshData& a, const MeshData& b) {
    if (a.positions.size() != b.positions.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.positions.size(); ++i) {
        const Vec3 p = a.positions[i];
        const Vec3 q = b.positions[i];
        if (p.x != q.x || p.y != q.y || p.z != q.z) {
            return false;
        }
    }
    return true;
}

} // namespace

TEST_CASE("the car colors are the ones in the art direction") {
    CHECK(kCarBodyColors == kArtDirectionBodies);
    CHECK(kCarWindow == kWindow);
    CHECK(kCarWindowReflection == kReflection);
    CHECK(kCarTire == kTire);
    CHECK(kCarHeadlight == kHeadlight);
    CHECK(kCarTailLight == kTailLight);
    CHECK(kPlayerCarStripe == kAccent);
    // The stripe is the player accent, the same orange as the shirt.
    CHECK(kPlayerCarStripe == kPlayerColors.shirt);
    CHECK(kPoliceCarColors.body == kPoliceWhite);
    CHECK(kPoliceCarColors.stripe == kPoliceBlue);
    CHECK(kPoliceCarColors.lightBar);
    CHECK(kLightBarLeftDark == kDarkBlueLamp);
    CHECK(kLightBarRightDark == kDarkRedLamp);
}

TEST_CASE("carColors gives every body color, the same one for the same look") {
    std::vector<Rgba> seen;
    for (std::uint32_t look = 0; look < 10; ++look) {
        const Rgba body = carColors(look).body;
        if (std::find(seen.begin(), seen.end(), body) == seen.end()) {
            seen.push_back(body);
        }
    }
    CHECK(seen.size() == kCarBodyColors.size());
    for (const std::uint32_t look : {0U, 7U, 123456789U, 4294967295U}) {
        CHECK(carColors(look).body == carColors(look).body);
        CHECK(carColors(look).body == kCarBodyColors.at(look % kCarBodyColors.size()));
    }
}

TEST_CASE("a car fits in its box and stands on the ground") {
    for (const Vec2 halfSize : {kLifeSize, Vec2{2.5F, 1.0F}, Vec2{1.8F, 0.8F}}) {
        for (const float heading : {0.0F, 1.0F, 2.5F}) {
            const MeshData mesh = buildCarMesh(halfSize, heading, carColors(3), false);
            REQUIRE(!mesh.positions.empty());
            const Box3 box = boundsOf(mesh);
            CHECK(box.min.y == doctest::Approx(0.0F)); // the wheels stand on the ground
            CHECK(box.max.y == doctest::Approx(kCarBodyHeight));
            // The car fills its box from front to back (render x).
            CHECK(box.max.x <= halfSize.x + 1e-4F);
            CHECK(box.min.x >= -halfSize.x - 1e-4F);
            CHECK(box.max.x > halfSize.x - 0.02F);
            CHECK(box.min.x < -halfSize.x + 0.02F);
            // Only the wheels poke past the sides (render z), by a few cm.
            CHECK(box.max.z > halfSize.y);
            CHECK(box.max.z < halfSize.y + 0.04F);
            CHECK(box.min.z < -halfSize.y);
            CHECK(box.min.z > -halfSize.y - 0.04F);
            for (const Vec3 p : mesh.positions) {
                if (p.y > 0.6F) { // above the wheels
                    CHECK(std::abs(p.z) <= halfSize.y + 1e-4F);
                }
            }
        }
    }
}

TEST_CASE("a car is small enough to draw many of them") {
    const MeshData mesh = buildCarMesh(kLifeSize, 0.0F, carColors(0), true);
    CHECK(mesh.triangleCount() > 100);
    CHECK(mesh.triangleCount() <= kMaxCarTriangles);
    CHECK(mesh.positions.size() == mesh.colors.size());
    CHECK(mesh.positions.size() == mesh.uvs.size());
}

TEST_CASE("every face that can be seen from outside faces outward") {
    const MeshData mesh = buildCarMesh(kLifeSize, 0.0F, carColors(1), true);
    // A real sedan's outline holds about 8 cubic meters, but this one's
    // cabin and lower body are slimmer. A piece built inside out would
    // count as minus its volume, so the total would drop a lot.
    const float volume = signedVolume(mesh);
    CHECK(volume > 4.5F);
    CHECK(volume < 7.0F);

    // Look from above, from each side, from the front and from the back.
    // (The camera never looks from below.)
    for (const auto [axis, from] : {std::pair{1, 1.0F}, std::pair{0, 1.0F}, std::pair{0, -1.0F},
                                    std::pair{2, 1.0F}, std::pair{2, -1.0F}}) {
        CAPTURE(axis);
        CAPTURE(from);
        const View view = lookAt(mesh, axis, from);
        CHECK(view.rays > 100);
        CHECK(view.backSeen == 0);
    }
}

TEST_CASE("every color comes from the art direction") {
    for (const Rgba body : kArtDirectionBodies) {
        for (const bool accent : {false, true}) {
            for (const float heading : {0.0F, 2.0F, 4.0F}) {
                const MeshData mesh = buildCarMesh(kLifeSize, heading, CarColors{body}, accent);
                std::vector<Rgba> allowed{body,  kWindow,    kReflection,
                                          kTire, kHeadlight, kTailLight};
                if (accent) {
                    allowed.push_back(kAccent);
                }
                for (const Rgba color : mesh.colors) {
                    const bool fromArt =
                        std::any_of(allowed.begin(), allowed.end(),
                                    [color](Rgba a) { return isShadeOf(color, a); });
                    CHECK(fromArt);
                }
                // Every part shows: the body, the windows and their
                // reflection, the tires and the lamps.
                for (const Rgba part : allowed) {
                    const bool shows = std::any_of(mesh.colors.begin(), mesh.colors.end(),
                                                   [part](Rgba c) { return isShadeOf(c, part); });
                    CHECK(shows);
                }
            }
        }
    }
}

TEST_CASE("the stripe shows only on the player's car, on the hood and the roof") {
    for (const Rgba body : kArtDirectionBodies) {
        const MeshData plain = buildCarMesh(kLifeSize, 0.5F, CarColors{body}, false);
        const MeshData player = buildCarMesh(kLifeSize, 0.5F, CarColors{body}, true);
        CHECK(std::none_of(plain.colors.begin(), plain.colors.end(),
                           [](Rgba c) { return isShadeOf(c, kAccent); }));
        // The stripe only changes colors. The triangles stay the same.
        CHECK(samePositions(plain, player));

        bool onHood = false;
        bool onRoof = false;
        for (std::size_t i = 0; i < player.positions.size(); ++i) {
            if (!isShadeOf(player.colors[i], kAccent)) {
                continue;
            }
            // The stripe lies flat on top, so it has the full accent color.
            const Vec3 p = player.positions[i];
            CHECK(player.colors[i] == kAccent);
            CHECK(std::abs(p.z) <= 0.3F + 1e-4F); // 0.6 m wide, in the middle
            const bool hood = std::abs(p.y - 0.9F) < 1e-4F && p.x >= 0.7F - 1e-4F;
            const bool roof = std::abs(p.y - kCarBodyHeight) < 1e-4F;
            CHECK((hood || roof));
            onHood = onHood || hood;
            onRoof = onRoof || roof;
        }
        CHECK(onHood);
        CHECK(onRoof);
    }
}

TEST_CASE("the sides are shaded by the sun, like walls") {
    for (const float heading : {0.0F, kPi / 2.0F, kPi, 4.0F}) {
        CAPTURE(heading);
        const MeshData car = buildCarMesh(kLifeSize, heading, CarColors{kOffWhite}, false);
        // In the world, the faces turn with the car, and the sun stays put.
        const MeshData placed = placeMesh(car, {3.0F, -7.0F}, heading, 1.0F);
        int upright = 0;
        int flat = 0;
        float darkest = 1.0F;
        for (std::size_t i = 0; i + 2 < placed.positions.size(); i += 3) {
            const Vec3 n =
                normalOf(placed.positions[i], placed.positions[i + 1], placed.positions[i + 2]);
            const float length = std::sqrt((n.x * n.x) + (n.y * n.y) + (n.z * n.z));
            const std::optional<float> shade = shadeOf(placed.colors[i], kOffWhite);
            if (!shade || length <= 0.0F) {
                continue;
            }
            if (std::abs(n.y) < 1e-3F * length) {
                // An upright face, like a wall. Render z is minus north.
                CHECK(*shade == doctest::Approx(sunShade({n.x, -n.z})).epsilon(0.01));
                darkest = std::min(darkest, *shade);
                ++upright;
            } else if (n.y > 0.999F * length) {
                CHECK(placed.colors[i] == kOffWhite); // a top is fully lit
                ++flat;
            }
        }
        CHECK(upright > 4);
        CHECK(flat > 4);
        // Some side always faces away from the sun, so it is clearly darker.
        CHECK(darkest < 0.8F);
    }
}

TEST_CASE("the car's shadow falls to the north-east of it") {
    for (const float heading : {0.0F, 1.2F, kPi, 5.0F}) {
        CAPTURE(heading);
        const MeshData car = placeMesh(buildCarMesh(kLifeSize, heading, carColors(5), true),
                                       {10.0F, -4.0F}, heading, 1.0F);
        const MeshData shadow = shadowOfMesh(car);
        REQUIRE(!shadow.positions.empty());
        const Box3 carBox = boundsOf(car);
        const Box3 shadowBox = boundsOf(shadow);
        CHECK(shadowBox.max.y == doctest::Approx(0.0F)); // flat on the ground
        // East is +x. North is -z.
        CHECK(shadowBox.max.x > carBox.max.x + 0.2F);
        CHECK(shadowBox.min.z < carBox.min.z - 0.2F);
        CHECK(shadowBox.min.x >= carBox.min.x - 1e-3F);
        CHECK(shadowBox.max.z <= carBox.max.z + 1e-3F);
    }
}

TEST_CASE("a bad size or heading gives no car") {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (const Vec2 halfSize :
         {Vec2{0.0F, 0.9F}, Vec2{2.2F, -1.0F}, Vec2{nan, 0.9F}, Vec2{2.2F, inf}}) {
        CHECK(buildCarMesh(halfSize, 0.0F, carColors(0), true).positions.empty());
    }
    CHECK(buildCarMesh(kLifeSize, nan, carColors(0), true).positions.empty());
    CHECK(buildCarMesh(kLifeSize, inf, carColors(0), true).positions.empty());
}

TEST_CASE("a far car is two small blocks in the car's colors") {
    for (const float heading : {0.0F, 1.2F, kPi, 5.0F}) {
        CAPTURE(heading);
        const MeshData far = buildFarCarMesh(kLifeSize, heading, CarColors{kOffWhite});
        CHECK(far.triangleCount() > 0);
        CHECK(far.triangleCount() <= 24);
        CHECK(far.positions.size() == far.colors.size());
        CHECK(far.positions.size() == far.uvs.size());

        // It fills the car's box, like the full car, but no more.
        const Box3 box = boundsOf(far);
        CHECK(box.min.x == doctest::Approx(-kLifeSize.x));
        CHECK(box.max.x == doctest::Approx(kLifeSize.x));
        CHECK(box.min.z == doctest::Approx(-kLifeSize.y));
        CHECK(box.max.z == doctest::Approx(kLifeSize.y));
        CHECK(box.min.y == doctest::Approx(0.0F));
        CHECK(box.max.y == doctest::Approx(kCarBodyHeight));

        // The body color on top, dark windows, and nothing else. No stripe.
        bool top = false;
        bool window = false;
        for (const Rgba c : far.colors) {
            CHECK((isShadeOf(c, kOffWhite) || isShadeOf(c, kWindow)));
            top = top || c == kOffWhite;
            window = window || isShadeOf(c, kWindow);
        }
        CHECK(top);
        CHECK(window);

        // Every face seen from above faces outward.
        CHECK(signedVolume(far) > 4.5F);
        const View fromAbove = lookAt(far, 1, 1.0F);
        CHECK(fromAbove.rays > 100);
        CHECK(fromAbove.backSeen == 0);
    }
    CHECK(buildFarCarMesh({0.0F, 0.9F}, 0.0F, carColors(0)).positions.empty());
    CHECK(buildFarCarMesh(kLifeSize, std::numeric_limits<float>::quiet_NaN(), carColors(0))
              .positions.empty());
}

TEST_CASE("the same inputs give the same car") {
    const MeshData a = buildCarMesh(kLifeSize, 0.7F, carColors(2), true);
    const MeshData b = buildCarMesh(kLifeSize, 0.7F, carColors(2), true);
    CHECK(samePositions(a, b));
    CHECK(a.colors == b.colors);
}

TEST_CASE("a normal car has no more triangles than before the police came") {
    for (const bool accent : {false, true}) {
        CHECK(buildCarMesh(kLifeSize, 0.4F, carColors(4), accent).triangleCount() ==
              kNormalTriangles);
    }
    CHECK(buildFarCarMesh(kLifeSize, 0.4F, carColors(4)).triangleCount() == kNormalFarTriangles);
}

TEST_CASE("a police car is a normal car with a blue stripe and a light bar") {
    for (const float heading : {0.0F, 1.2F, kPi, 5.0F}) {
        CAPTURE(heading);
        const MeshData car = buildCarMesh(kLifeSize, heading, kPoliceCarColors, false);
        const MeshData normal =
            buildCarMesh(kLifeSize, heading, CarColors{.body = kPoliceWhite}, false);
        CHECK(car.triangleCount() == kNormalTriangles + 24); // two boxes of 12
        CHECK(car.triangleCount() <= kMaxCarTriangles);
        CHECK(car.positions.size() == car.colors.size());
        CHECK(car.positions.size() == car.uvs.size());

        // Without the light bar, it has the very same triangles.
        const std::size_t bar = normal.positions.size(); // the first corner of the bar
        MeshData withoutBar = car;
        withoutBar.positions.resize(bar);
        CHECK(samePositions(withoutBar, normal));

        // Only the stripe has other colors. It is flat, so it is full blue.
        bool onHood = false;
        bool onRoof = false;
        bool onTrunk = false;
        for (std::size_t i = 0; i < bar; ++i) {
            if (car.colors[i] == normal.colors[i]) {
                continue;
            }
            const Vec3 p = car.positions[i];
            CHECK(car.colors[i] == kPoliceBlue);
            CHECK(std::abs(p.z) <= 0.3F + 1e-4F); // 0.6 m wide, in the middle
            const bool roof = std::abs(p.y - kCarBodyHeight) < 1e-4F;
            const bool hoodHeight = std::abs(p.y - 0.9F) < 1e-4F;
            CHECK((roof || hoodHeight));
            onRoof = onRoof || roof;
            onHood = onHood || (hoodHeight && p.x > 2.0F);
            onTrunk = onTrunk || (hoodHeight && p.x < -2.0F);
        }
        CHECK(onHood);
        CHECK(onRoof);
        CHECK(onTrunk);

        // Every face that can be seen from outside faces outward.
        CHECK(signedVolume(car) > signedVolume(normal));
        for (const auto [axis, from] : {std::pair{1, 1.0F}, std::pair{0, 1.0F}, std::pair{0, -1.0F},
                                        std::pair{2, 1.0F}, std::pair{2, -1.0F}}) {
            const View view = lookAt(car, axis, from);
            CHECK(view.rays > 100);
            CHECK(view.backSeen == 0);
        }
    }
}

TEST_CASE("the light bar is two dark lamps on the roof") {
    for (const Vec2 halfSize : {kLifeSize, Vec2{2.5F, 1.0F}, Vec2{1.8F, 0.8F}}) {
        const MeshData car = buildCarMesh(halfSize, 0.0F, kPoliceCarColors, false);
        // The lengths are for a car of life size. They stretch with it.
        const float alongScale = halfSize.x / kLifeSize.x;
        const float acrossScale = halfSize.y / kLifeSize.y;
        MeshData blue;
        MeshData red;
        for (std::size_t i = kNormalTriangles * 3; i < car.positions.size(); ++i) {
            const bool isBlue = isShadeOf(car.colors[i], kDarkBlueLamp);
            CHECK((isBlue || isShadeOf(car.colors[i], kDarkRedLamp)));
            (isBlue ? blue : red).positions.push_back(car.positions[i]);
        }
        CHECK(blue.positions.size() == 36);
        CHECK(red.positions.size() == 36);
        // Blue is on the driver's left. The car faces east, so that is north,
        // which is minus render z.
        const Box3 left = boundsOf(blue);
        const Box3 right = boundsOf(red);
        CHECK(left.max.z == doctest::Approx(0.0F));
        CHECK(left.min.z == doctest::Approx(-0.6F * acrossScale));
        CHECK(right.min.z == doctest::Approx(0.0F));
        CHECK(right.max.z == doctest::Approx(0.6F * acrossScale));
        for (const Box3& lamp : {left, right}) {
            CHECK(lamp.max.x - lamp.min.x == doctest::Approx(0.44F * alongScale));
            CHECK(lamp.min.y == doctest::Approx(kCarBodyHeight)); // it stands on the roof
            CHECK(lamp.max.y == doctest::Approx(kCarBodyHeight + 0.12F));
            // Inside the roof, which is 1.28 m wide and runs from 1 m behind
            // the middle to 0.15 m ahead of it. So also inside the car's box.
            CHECK(lamp.min.x >= -1.0F * alongScale);
            CHECK(lamp.max.x <= 0.15F * alongScale);
            CHECK(lamp.min.z >= -0.64F * acrossScale);
            CHECK(lamp.max.z <= 0.64F * acrossScale);
        }
    }
}

TEST_CASE("a police car never shows the player's stripe") {
    const MeshData asked = buildCarMesh(kLifeSize, 0.5F, kPoliceCarColors, true);
    const MeshData plain = buildCarMesh(kLifeSize, 0.5F, kPoliceCarColors, false);
    CHECK(samePositions(asked, plain));
    CHECK(asked.colors == plain.colors);
    CHECK(std::none_of(asked.colors.begin(), asked.colors.end(),
                       [](Rgba c) { return isShadeOf(c, kAccent); }));
}

TEST_CASE("a far police car is still white and blue") {
    for (const float heading : {0.0F, 1.2F, kPi, 5.0F}) {
        CAPTURE(heading);
        const MeshData far = buildFarCarMesh(kLifeSize, heading, kPoliceCarColors);
        // Each of its two tops is three faces, not one: 4 triangles more.
        CHECK(far.triangleCount() == kNormalFarTriangles + 8);
        const Box3 box = boundsOf(far);
        CHECK(box.max.y == doctest::Approx(kCarBodyHeight)); // no light bar
        bool white = false;
        bool window = false;
        std::vector<float> stripeHeights;
        for (std::size_t i = 0; i < far.positions.size(); ++i) {
            const Vec3 p = far.positions[i];
            if (far.colors[i] == kPoliceBlue) {
                CHECK(std::abs(p.z) <= 0.3F + 1e-4F);
                stripeHeights.push_back(p.y);
                continue;
            }
            CHECK((isShadeOf(far.colors[i], kPoliceWhite) || isShadeOf(far.colors[i], kWindow)));
            white = white || far.colors[i] == kPoliceWhite;
            window = window || isShadeOf(far.colors[i], kWindow);
        }
        CHECK(white);
        CHECK(window);
        // The stripe is on the body and on the roof: 2 triangles each.
        CHECK(stripeHeights.size() == 12);
        CHECK(std::ranges::count(stripeHeights, kCarBodyHeight) == 6);
        const View fromAbove = lookAt(far, 1, 1.0F);
        CHECK(fromAbove.rays > 100);
        CHECK(fromAbove.backSeen == 0);
    }
}
