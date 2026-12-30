#include "core/art/car_mesh.hpp"
#include "core/car.hpp"
#include "core/car_figures.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;

// The parked cars of the test scene (see makeTestCars()).
constexpr std::size_t kParkedCars = 4;

// A view that holds every car of the test scene. It is less than
// kFarCarViewHeight tall, so the cars are built in full.
constexpr GroundBox kWholeScene{{-120.0F, -120.0F}, {120.0F, 120.0F}};

// The box around a mesh's points on the ground plane (x east, y north).
GroundBox groundBounds(const MeshData& mesh) {
    constexpr float kBig = std::numeric_limits<float>::max();
    GroundBox box{{kBig, kBig}, {-kBig, -kBig}};
    for (const Vec3 p : mesh.positions) {
        const Vec2 g{p.x, -p.z}; // render z is minus north
        box.min = {std::min(box.min.x, g.x), std::min(box.min.y, g.y)};
        box.max = {std::max(box.max.x, g.x), std::max(box.max.y, g.y)};
    }
    return box;
}

Vec2 middleOf(const GroundBox& box) {
    return {(box.min.x + box.max.x) / 2.0F, (box.min.y + box.max.y) / 2.0F};
}

// The middle of a mesh's points on the ground plane.
Vec2 groundCenter(const MeshData& mesh) {
    Vec2 sum;
    for (const Vec3 p : mesh.positions) {
        sum.x += p.x;
        sum.y -= p.z;
    }
    const auto n = static_cast<float>(mesh.positions.size());
    return {sum.x / n, sum.y / n};
}

bool hasColor(const MeshData& mesh, Rgba color) {
    return std::ranges::find(mesh.colors, color) != mesh.colors.end();
}

// A small view around one spot.
GroundBox viewAround(Vec2 at, float halfSize) {
    return {{at.x - halfSize, at.y - halfSize}, {at.x + halfSize, at.y + halfSize}};
}

} // namespace

TEST_CASE("a car is drawn life size where it stands, with its shadow to the north-east") {
    const Vec2 at{12.0F, -30.0F};
    const CarFigure facingEast = buildCarFigure(at, 0.0F, carColors(3), false);
    const CarFigure facingNorth = buildCarFigure(at, kPi / 2.0F, carColors(3), false);
    REQUIRE(facingEast.body.triangleCount() > 0);
    REQUIRE(facingNorth.body.triangleCount() > 0);

    // 4.4 m long and 1.8 m wide, like the physics box. The wheels add 2 cm
    // on each side.
    const GroundBox east = groundBounds(facingEast.body);
    CHECK(east.max.x - east.min.x == doctest::Approx(2.0F * kCarHalfSize.x).epsilon(0.01));
    CHECK(east.max.y - east.min.y == doctest::Approx(2.0F * kCarHalfSize.y + 0.04F).epsilon(0.01));
    const GroundBox north = groundBounds(facingNorth.body);
    CHECK(north.max.y - north.min.y == doctest::Approx(2.0F * kCarHalfSize.x).epsilon(0.01));
    CHECK(middleOf(east).x == doctest::Approx(at.x).epsilon(0.001));
    CHECK(middleOf(east).y == doctest::Approx(at.y).epsilon(0.001));

    // The wheels stand on the ground, and the car is not drawn taller.
    float bottom = 100.0F;
    float top = -100.0F;
    for (const Vec3 p : facingEast.body.positions) {
        bottom = std::min(bottom, p.y);
        top = std::max(top, p.y);
    }
    CHECK(bottom == doctest::Approx(0.0F).epsilon(0.001));
    CHECK(top == doctest::Approx(kCarHeight));

    // The shadow lies flat on the ground, as plain mask coverage, and falls
    // away from the sun in the south-west.
    REQUIRE(facingEast.shadow.triangleCount() > 0);
    for (std::size_t i = 0; i < facingEast.shadow.positions.size(); ++i) {
        CHECK(facingEast.shadow.positions[i].y == 0.0F);
        CHECK(facingEast.shadow.colors[i] == kShadowCoverage);
    }
    const Vec2 shadowMiddle = groundCenter(facingEast.shadow);
    const Vec2 bodyMiddle = groundCenter(facingEast.body);
    CHECK(shadowMiddle.x > bodyMiddle.x + 0.1F);
    CHECK(shadowMiddle.y > bodyMiddle.y + 0.1F);
}

TEST_CASE("a car's bounds hold its body and its shadow at any heading") {
    const Vec2 at{-3.0F, 7.5F};
    const GroundBox bounds = carFigureBounds(at);
    for (const float heading : {0.0F, 0.4F, kPi / 4.0F, kPi / 2.0F, 2.5F, kPi, -1.0F}) {
        CAPTURE(heading);
        const CarFigure figure = buildCarFigure(at, heading, carColors(0), false);
        for (const MeshData* mesh : {&figure.body, &figure.shadow}) {
            const GroundBox box = groundBounds(*mesh);
            CHECK(box.min.x >= bounds.min.x);
            CHECK(box.min.y >= bounds.min.y);
            CHECK(box.max.x <= bounds.max.x);
            CHECK(box.max.y <= bounds.max.y);
        }
    }
}

TEST_CASE("only the player's car gets the accent stripe") {
    const CarFigure plain = buildCarFigure({}, 0.3F, carColors(7), false);
    const CarFigure player = buildCarFigure({}, 0.3F, carColors(7), true);
    CHECK_FALSE(hasColor(plain.body, kPlayerCarStripe));
    CHECK(hasColor(player.body, kPlayerCarStripe));
    // The stripe changes only colors, so the shadow is the same.
    CHECK(player.shadow.positions.size() == plain.shadow.positions.size());

    // On foot, every car in the world is a plain parked car.
    World world;
    REQUIRE(!world.playerCar().has_value());
    CarFigureBuilder builder;
    const CarFigures& onFoot = builder.build(world, 1.0F, kWholeScene);
    CHECK(onFoot.parked.triangleCount() > 0);
    CHECK(onFoot.playerCar.positions.empty());
    CHECK_FALSE(hasColor(onFoot.parked, kPlayerCarStripe));
    // build() reuses its result, so keep the counts before the next call.
    const std::size_t bodies = onFoot.parked.triangleCount();
    const std::size_t shadows = onFoot.shadows.triangleCount();

    // E 1 m from car 0 gets the player in. Then only car 0 has the stripe.
    const Vec2 car = world.carPosition(0);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar() == std::size_t{0});
    const CarFigures& driving = builder.build(world, 1.0F, kWholeScene);
    CHECK(driving.built == 1); // only car 0, which gained the stripe
    CHECK(hasColor(driving.playerCar, kPlayerCarStripe));
    CHECK_FALSE(hasColor(driving.parked, kPlayerCarStripe));
    // Car 0 moved from the parked mesh to its own. It still casts a shadow.
    CHECK(driving.parked.triangleCount() + driving.playerCar.triangleCount() == bodies);
    CHECK(driving.shadows.triangleCount() == shadows);
}

TEST_CASE("every car in view is drawn, with its shadow") {
    const World world;
    // The four parked cars, and the traffic pool after them. The view holds
    // the pool's rest spot, but its cars are inactive, so none is drawn.
    REQUIRE(world.carCount() == kParkedCars + kMaxTrafficCars);
    REQUIRE(overlaps(carFigureBounds(world.carPosition(kParkedCars)), kWholeScene));
    CarFigureBuilder builder;
    const CarFigures& cars = builder.build(world, 1.0F, kWholeScene);
    CHECK(cars.built == kParkedCars);
    std::size_t bodyTriangles = 0;
    std::size_t shadowTriangles = 0;
    for (std::size_t i = 0; i < kParkedCars; ++i) {
        const CarFigure one =
            buildCarFigure(world.carPosition(i), world.carHeading(i), carColorsOf(world, i), false);
        bodyTriangles += one.body.triangleCount();
        shadowTriangles += one.shadow.triangleCount();
    }
    CHECK(cars.parked.triangleCount() == bodyTriangles);
    CHECK(cars.shadows.triangleCount() == shadowTriangles);
    CHECK(cars.parked.uvs.size() == cars.parked.positions.size());
    CHECK(cars.parked.colors.size() == cars.parked.positions.size());
}

TEST_CASE("a car out of view is not built, and the cap holds") {
    const World world;
    // Far from every car: nothing is built.
    CarFigureBuilder builder;
    const CarFigures& none = builder.build(world, 1.0F, viewAround({2000.0F, 2000.0F}, 50.0F));
    CHECK(none.built == 0);
    CHECK(none.parked.positions.empty());
    CHECK(none.shadows.positions.empty());

    // A small view around one car finds only that car.
    const Vec2 second = world.carPosition(1);
    CHECK(carsInView(world, 1.0F, viewAround(second, 3.0F)) == std::vector<std::size_t>{1});

    // A view that only sees the north-east tip of a car's shadow still
    // draws the car, so the shadow does not pop in late at the screen edge.
    const GroundBox bounds = carFigureBounds(second);
    const GroundBox tip{{bounds.max.x - 0.1F, bounds.max.y - 0.1F},
                        {bounds.max.x + 5.0F, bounds.max.y + 5.0F}};
    CHECK(carsInView(world, 1.0F, tip) == std::vector<std::size_t>{1});

    // With a cap of 2, only the two cars closest to the middle of the view
    // are kept. The view is centered on car 0. Car 2 is about 40 m away,
    // car 1 about 46 m and car 3 about 51 m.
    const GroundBox aroundFirst = viewAround(world.carPosition(0), 100.0F);
    CHECK(carsInView(world, 1.0F, aroundFirst).size() == 4);
    CHECK(carsInView(world, 1.0F, aroundFirst, 2) == std::vector<std::size_t>{0, 2});
    CHECK(kMaxDrawnCars == 300);

    // The builder keeps to its cap too.
    CarFigureBuilder capped(1);
    const CarFigures& one = capped.build(world, 1.0F, aroundFirst);
    CHECK(one.built == 1);
    const CarFigure first =
        buildCarFigure(world.carPosition(0), world.carHeading(0), carColorsOf(world, 0), false);
    CHECK(one.parked.triangleCount() == first.body.triangleCount());
}

TEST_CASE("at alpha 0.5 a car is drawn halfway between its last two poses") {
    World world;
    // Shove car 1 west, the way it faces. It rolls on for a step.
    const Vec2 start = world.carPosition(1);
    world.placeCar(1, start, kPi, {-3.0F, 0.0F});
    world.update(InputState{});
    const Vec2 before = world.previousCarPosition(1);
    const Vec2 now = world.carPosition(1);
    REQUIRE(before.x - now.x > 0.01F);

    const GroundBox view = viewAround(start, 3.0F);
    CarFigureBuilder builder;
    const Vec2 at0 = groundCenter(builder.build(world, 0.0F, view).parked);
    const Vec2 atHalf = groundCenter(builder.build(world, 0.5F, view).parked);
    const Vec2 at1 = groundCenter(builder.build(world, 1.0F, view).parked);
    CHECK(at1.x - at0.x == doctest::Approx(now.x - before.x).epsilon(0.01));
    CHECK(std::abs(atHalf.x - ((at0.x + at1.x) / 2.0F)) < 1e-3F);
    CHECK(std::abs(atHalf.y - ((at0.y + at1.y) / 2.0F)) < 1e-3F);
}

TEST_CASE("a car at rest is built once, and a car that moves is built again") {
    World world;
    CarFigureBuilder builder;
    const CarFigures& first = builder.build(world, 0.3F, kWholeScene);
    CHECK(first.built == 4);
    const std::size_t triangles = first.parked.triangleCount();
    world.update(InputState{});
    // Nothing moved the parked cars, so their meshes are reused, at any alpha.
    const CarFigures& still = builder.build(world, 0.8F, kWholeScene);
    CHECK(still.built == 0);
    CHECK(still.parked.triangleCount() == triangles);

    world.placeCar(2, {-45.0F, -7.0F}, 0.1F);
    CHECK(builder.build(world, 0.8F, kWholeScene).built == 1);

    // Cars that leave the view are forgotten, so they are built again when
    // they come back.
    CHECK(builder.build(world, 0.8F, viewAround({2000.0F, 0.0F}, 10.0F)).built == 0);
    CHECK(builder.build(world, 0.8F, kWholeScene).built == 4);
}

TEST_CASE("far out, parked cars are simple blocks, but the player's car keeps its stripe") {
    World world;
    const GroundBox farView = viewAround({0.0F, 0.0F}, 200.0F);
    REQUIRE(farView.max.y - farView.min.y > kFarCarViewHeight);
    REQUIRE(kWholeScene.max.y - kWholeScene.min.y < kFarCarViewHeight);

    std::size_t blocks = 0;
    std::size_t full = 0;
    for (std::size_t i = 0; i < kParkedCars; ++i) {
        const Vec2 at = world.carPosition(i);
        const float heading = world.carHeading(i);
        blocks += buildCarFigure(at, heading, carColorsOf(world, i), false, CarDetail::Far)
                      .body.triangleCount();
        full += buildCarFigure(at, heading, carColorsOf(world, i), false).body.triangleCount();
    }
    CHECK(blocks * 5 < full); // far cars are much cheaper to draw

    CarFigureBuilder builder;
    CHECK(builder.build(world, 1.0F, farView).parked.triangleCount() == blocks);
    // Zooming in builds every car again, in full.
    const CarFigures& near = builder.build(world, 1.0F, kWholeScene);
    CHECK(near.built == 4);
    CHECK(near.parked.triangleCount() == full);

    // The player's car stays in full far out, so its stripe still shows.
    const Vec2 car = world.carPosition(0);
    world.placePlayer({car.x + kCarHalfSize.y + 1.0F, car.y});
    InputState pressE;
    pressE.enterExit = true;
    world.update(pressE);
    REQUIRE(world.playerCar() == std::size_t{0});
    const CarFigures& driving = builder.build(world, 1.0F, farView);
    CHECK(hasColor(driving.playerCar, kPlayerCarStripe));
    CHECK_FALSE(hasColor(driving.parked, kPlayerCarStripe));
}

TEST_CASE("a traffic car is drawn only while it is active") {
    World world;
    const std::size_t traffic = kParkedCars; // the first slot of the pool
    REQUIRE(world.carIsTraffic(traffic));
    const Vec2 spot{5.5F, -20.0F}; // a free spot in the middle street
    const GroundBox view = viewAround(spot, 3.0F);
    CHECK(carsInView(world, 1.0F, view).empty());
    world.activateCar(traffic, spot, kPi / 2.0F, 5);
    CHECK(carsInView(world, 1.0F, view) == std::vector<std::size_t>{traffic});
    // It keeps its place when it is turned off, but it is no longer drawn.
    world.deactivateCar(traffic);
    CHECK(carsInView(world, 1.0F, view).empty());
}

// --- Police cars ------------------------------------------------------------

namespace {

// A city with no streets, no houses and no parked cars. So the only cars are
// the ones that a test turns on.
CityMap emptyCity() {
    CityMap map;
    map.city.boundsMin = {-200.0F, -200.0F};
    map.city.boundsMax = {200.0F, 200.0F};
    return map;
}

// The first police car of a city.
std::size_t firstPolice(const World& world) {
    return world.parkedCarCount() + kMaxTrafficCars;
}

} // namespace

TEST_CASE("a police car gets its colors from its role, not from its look") {
    World world(emptyCity());
    const std::size_t police = firstPolice(world);
    REQUIRE(world.carIsPolice(police));
    const Vec2 spot{20.0F, 0.0F};
    const GroundBox view = viewAround(spot, 10.0F);
    CarFigureBuilder builder;
    for (std::uint32_t look = 0; look < kCarBodyColors.size(); ++look) {
        CAPTURE(look);
        world.activateCar(police, spot, 0.0F, look);
        CHECK(carColorsOf(world, police).body == kPoliceCarBody);
        CHECK(carColorsOf(world, police).stripe == kPoliceCarStripe);
        CHECK(carColorsOf(world, police).lightBar);
        // An AI car with the same look is a normal car.
        const std::size_t traffic = world.parkedCarCount();
        world.activateCar(traffic, {-50.0F, 0.0F}, 0.0F, look);
        CHECK(carColorsOf(world, traffic).body == kCarBodyColors.at(look));
        CHECK_FALSE(carColorsOf(world, traffic).stripe.has_value());
        CHECK_FALSE(carColorsOf(world, traffic).lightBar);
        world.deactivateCar(traffic);
        world.deactivateCar(police);
    }

    world.activateCar(police, spot, 0.0F, 3);
    const CarFigures& near = builder.build(world, 1.0F, view);
    CHECK(near.built == 1);
    CHECK(near.playerCar.positions.empty());
    CHECK(near.parked.triangleCount() > 200); // in full, with its small parts
    for (const Rgba color :
         {kPoliceCarBody, kPoliceCarStripe, kLightBarLeftDark, kLightBarRightDark}) {
        CHECK(hasColor(near.parked, color));
    }
    CHECK_FALSE(hasColor(near.parked, kPlayerCarStripe));

    // Far out it is two blocks, and still white and blue.
    const CarFigures& far = builder.build(world, 1.0F, viewAround(spot, 180.0F));
    CHECK(far.built == 1);
    CHECK(far.parked.triangleCount() < 30);
    CHECK(hasColor(far.parked, kPoliceCarBody));
    CHECK(hasColor(far.parked, kPoliceCarStripe));
}

TEST_CASE("a police car that stands still is built once") {
    World world(emptyCity());
    const std::size_t police = firstPolice(world);
    const Vec2 spot{20.0F, 0.0F};
    world.activateCar(police, spot, 0.7F, 3);
    const GroundBox view = viewAround(spot, 10.0F);
    CarFigureBuilder builder;
    const CarFigures& first = builder.build(world, 0.3F, view);
    CHECK(first.built == 1);
    const std::size_t triangles = first.parked.triangleCount();
    for (int step = 0; step < 20; ++step) {
        world.update(InputState{});
        const CarFigures& still = builder.build(world, 0.8F, view);
        CHECK(still.built == 0);
        CHECK(still.parked.triangleCount() == triangles);
    }
    // Once it moves, it is built again.
    world.placeCar(police, {spot.x + 1.0F, spot.y}, 0.7F);
    CHECK(builder.build(world, 0.8F, view).built == 1);
}

TEST_CASE("a police car's bounds hold its light bar's shadow too") {
    const Vec2 at{-3.0F, 7.5F};
    const GroundBox bounds = carFigureBounds(at);
    for (int turn = 0; turn < 16; ++turn) {
        const float heading = static_cast<float>(turn) * kPi / 8.0F;
        CAPTURE(heading);
        const CarFigure figure = buildCarFigure(at, heading, kPoliceCarColors, false);
        for (const MeshData* mesh : {&figure.body, &figure.shadow}) {
            const GroundBox box = groundBounds(*mesh);
            CHECK(box.min.x >= bounds.min.x);
            CHECK(box.min.y >= bounds.min.y);
            CHECK(box.max.x <= bounds.max.x);
            CHECK(box.max.y <= bounds.max.y);
        }
    }
}
