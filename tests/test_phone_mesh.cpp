#include "core/art/phone_mesh.hpp"
#include "core/car.hpp"
#include "core/collision_map.hpp"
#include "core/combat/health.hpp"
#include "core/input.hpp"
#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/math.hpp"
#include "core/people/pedestrian_figures.hpp"
#include "core/people/pedestrian_size.hpp"
#include "core/people/pedestrians_in_view.hpp"
#include "core/police/crime.hpp"
#include "core/world.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

constexpr float kPi = std::numbers::pi_v<float>;
constexpr GroundBox kView{{-50.0F, -30.0F}, {50.0F, 30.0F}};

// An open spot in the sample city, far from every sidewalk.
constexpr Vec2 kOpenSpot{60.0F, 40.0F};

GroundBox viewAround(Vec2 at, float halfSize) {
    return {{at.x - halfSize, at.y - halfSize}, {at.x + halfSize, at.y + halfSize}};
}

MeshData phoneAt(Vec2 head, GroundBox view = kView) {
    return buildPhoneMesh(std::array{PhonePlace{.head = head, .bottom = 2.0F}}, view);
}

struct Extent {
    Vec3 min{1e9F, 1e9F, 1e9F};
    Vec3 max{-1e9F, -1e9F, -1e9F};
};
// The size of all corners in one color. In each phone, only the tops have the
// plain color, because the sides are shaded.
Extent extentOf(const MeshData& mesh, std::optional<Rgba> color = std::nullopt) {
    Extent e;
    for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
        if (color && !(mesh.colors[i] == *color)) {
            continue;
        }
        const Vec3 p = mesh.positions[i];
        e.min = {std::min(e.min.x, p.x), std::min(e.min.y, p.y), std::min(e.min.z, p.z)};
        e.max = {std::max(e.max.x, p.x), std::max(e.max.y, p.y), std::max(e.max.z, p.z)};
    }
    return e;
}

// The middle of the drawn head, on the ground plane.
Vec2 drawnHead(const PedestrianPose& pose) {
    const MeshData figure = buildPedestrianFigure(pose);
    // The same corner of a standing person tells which part of the body it is.
    const MeshData standing = buildPedestrianFigure({});
    REQUIRE(standing.positions.size() == figure.positions.size());
    MeshData head;
    for (std::size_t i = 0; i < figure.positions.size(); ++i) {
        if (standing.positions[i].y > 1.51F * kPedestrianFigureScale) {
            head.positions.push_back(figure.positions[i]);
        }
    }
    const Extent e = extentOf(head);
    return {(e.min.x + e.max.x) / 2.0F, -(e.min.z + e.max.z) / 2.0F};
}

float distance(Vec2 a, Vec2 b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

CityMap sampleMap() {
    MapLoadResult loaded =
        loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / "sample_map.json");
    REQUIRE(loaded.map.has_value());
    return std::move(*loaded.map);
}

// The sample city. The player stands at kOpenSpot, and one person 10 m east of
// them. Everybody else is far away.
struct StreetScene {
    World world{sampleMap()};
    std::size_t person = 0;

    StreetScene() {
        world.giveWeapon(kAmmoPack);
        world.placePlayer(kOpenSpot);
        world.update({}); // by now the streets are full
        while (!world.pedestrianActive(person)) {
            ++person;
        }
        for (std::size_t i = person + 1; i < world.pedestrianCount(); ++i) {
            if (world.pedestrianActive(i)) {
                world.placePedestrian(i, {-90.0F + static_cast<float>(i), -70.0F});
            }
        }
        world.placePedestrian(person, {kOpenSpot.x + 10.0F, kOpenSpot.y});
    }

    // Fires at `aim` until `done`.
    template <typename Done>
    void shootAt(Vec2 aim, Done done) {
        InputState fire;
        fire.fire = true;
        fire.aimPoint = aim;
        for (int i = 0; i < 120 && !done(); ++i) {
            world.update(fire);
        }
        REQUIRE(done());
    }
    void startCall() {
        shootAt({kOpenSpot.x, kOpenSpot.y - 30.0F}, [this] { return world.shotsFired() > 0; });
        REQUIRE(world.calls().all().size() == 1);
    }

    // What the window draws, with the whole sample city in view.
    [[nodiscard]] std::size_t phonesDrawn() const {
        const MeshData mesh = buildPhoneMesh(phonePlaces(world, 1.0F), viewAround({}, 140.0F));
        REQUIRE(mesh.triangleCount() % kPhoneTriangles == 0);
        return mesh.triangleCount() / kPhoneTriangles;
    }
};

} // namespace

// --- The mesh -----------------------------------------------------------------------------

TEST_CASE("a phone has two boxes, and its long side points north") {
    const MeshData mesh = phoneAt({10.0F, 5.0F});
    CHECK(mesh.triangleCount() == kPhoneTriangles);
    CHECK(mesh.triangleCount() == 20);
    CHECK(mesh.colors.size() == mesh.positions.size());
    CHECK(mesh.uvs.size() == mesh.positions.size());

    const Extent body = extentOf(mesh);
    CHECK(body.min.x == doctest::Approx(10.0F - (kPhoneWidth / 2.0F)));
    CHECK(body.max.x == doctest::Approx(10.0F + (kPhoneWidth / 2.0F)));
    // Render z is minus north.
    CHECK(body.min.z == doctest::Approx(-5.0F - (kPhoneHeight / 2.0F)));
    CHECK(body.max.z == doctest::Approx(-5.0F + (kPhoneHeight / 2.0F)));
    CHECK(body.min.y == 2.0F);
    CHECK(kPhoneHeight > kPhoneWidth);
}

TEST_CASE("the pale screen lies on top, inside a dark frame") {
    const MeshData mesh = phoneAt({0.0F, 0.0F});
    const Extent body = extentOf(mesh, kPhoneBody);
    const Extent screen = extentOf(mesh, kPhoneScreen);
    CHECK(screen.max.y == extentOf(mesh).max.y);
    CHECK(screen.max.y > body.max.y);
    CHECK(screen.min.x > body.min.x);
    CHECK(screen.max.x < body.max.x);
    CHECK(screen.min.z > body.min.z);
    CHECK(screen.max.z < body.max.z);
    // The screen is most of the phone. Else it would not read as one.
    const float area = (screen.max.x - screen.min.x) * (screen.max.z - screen.min.z);
    CHECK(area > 0.5F * kPhoneWidth * kPhoneHeight);
}

TEST_CASE("each place gets one phone, and a place out of view gets none") {
    const std::vector<PhonePlace> places{
        {.head = {0.0F, 0.0F}, .bottom = 2.4F},
        {.head = {50.2F, 0.0F}, .bottom = 2.4F}, // half in view
        {.head = {50.3F, 0.0F}, .bottom = 2.4F},
        {.head = {0.0F, -30.5F}, .bottom = 2.4F},
        {.head = {std::numeric_limits<float>::quiet_NaN(), 0.0F}, .bottom = 2.4F},
    };
    CHECK(buildPhoneMesh(places, kView).triangleCount() == 2 * kPhoneTriangles);
    CHECK(buildPhoneMesh({}, kView).positions.empty());
}

TEST_CASE("far out there are no phones, as there are no people") {
    CHECK(kMaxPhoneViewHeight == kMaxPedestrianViewHeight);
    CHECK_FALSE(phoneAt({}, viewAround({}, 149.9F)).positions.empty());
    CHECK(phoneAt({}, viewAround({}, 150.1F)).positions.empty());
}

// --- The place ----------------------------------------------------------------------------

TEST_CASE("the place is blended between the last two steps") {
    const Caller caller{.position = {4.0F, 2.0F}, .previousPosition = {2.0F, 1.0F}};
    for (const float alpha : {0.0F, 0.25F, 1.0F}) {
        CAPTURE(alpha);
        const PhonePlace place = phonePlace(caller, nullptr, alpha);
        CHECK(place.head.x == doctest::Approx(2.0F + (2.0F * alpha)));
        CHECK(place.head.y == doctest::Approx(1.0F + alpha));
    }
}

TEST_CASE("the phone is over the head of a person who stands, falls or lies, and above them") {
    // Without a wall, and with one right behind the person. That one makes the
    // person fall another way.
    CollisionMap wall({-100.0F, -100.0F}, {100.0F, 100.0F});
    wall.addPolygon(std::vector<Vec2>{{1.0F, -9.0F}, {2.0F, -9.0F}, {2.0F, 9.0F}, {1.0F, 9.0F}});
    for (const CollisionMap* solids :
         {static_cast<const CollisionMap*>(nullptr), static_cast<const CollisionMap*>(&wall)}) {
        CAPTURE((solids != nullptr));
        for (int i = 0; i <= 20; ++i) {
            const float down = static_cast<float>(i) / 20.0F;
            CAPTURE(down);
            const Caller caller{.position = {0.0F, 0.0F},
                                .previousPosition = {0.0F, 0.0F},
                                .facing = kPi,
                                .previousFacing = kPi,
                                .down = down};
            const PhonePlace place = phonePlace(caller, solids, 1.0F);
            PedestrianPose pose{.position = caller.position, .facing = kPi, .down = down};
            if (solids != nullptr) {
                pose = keepFallClear(pose, *solids);
            }
            CHECK(distance(place.head, drawnHead(pose)) < 0.12F);
            CHECK(extentOf(buildPedestrianFigure(pose)).max.y < place.bottom);
            // No car hides it either, also not one with a light bar.
            CHECK(place.bottom > kCarHeight + 0.2F);
        }
    }
}

// --- The callers of a real world ------------------------------------------------------------

TEST_CASE("one phone shows from the crime until the call lands") {
    StreetScene scene;
    CHECK(scene.phonesDrawn() == 0);
    scene.startCall();
    CHECK(scene.phonesDrawn() == 1);
    CHECK(distance(phonePlaces(scene.world, 1.0F).front().head,
                   scene.world.pedestrianPosition(scene.person)) < 0.01F);
    for (int i = 0; i < kReportSteps - 1; ++i) {
        scene.world.update({});
    }
    CHECK(scene.phonesDrawn() == 1);
    scene.world.update({});
    CHECK(scene.world.wanted().level() == 1);
    CHECK(scene.phonesDrawn() == 0);
}

TEST_CASE("three callers get three phones") {
    StreetScene scene;
    int moved = 0;
    for (std::size_t i = scene.person + 1; i < scene.world.pedestrianCount() && moved < 2; ++i) {
        if (scene.world.pedestrianActive(i)) {
            ++moved;
            scene.world.placePedestrian(
                i, {kOpenSpot.x + 10.0F, kOpenSpot.y + (3.0F * static_cast<float>(moved))});
        }
    }
    REQUIRE(moved == 2);
    scene.startCall();
    CHECK(scene.phonesDrawn() == 3);
}

TEST_CASE("a person who calls twice gets one phone") {
    StreetScene scene;
    // A shot at them is two crimes: the shot, and the hurt person.
    scene.shootAt({kOpenSpot.x + 10.0F, kOpenSpot.y},
                  [&scene] { return scene.world.peopleHit() > 0; });
    REQUIRE(scene.world.calls().all().size() == 2);
    CHECK(scene.phonesDrawn() == 1);
}

TEST_CASE("a caller who dies has no phone") {
    StreetScene scene;
    scene.startCall();
    scene.world.setPedestrianHealth(scene.person, {.points = 0.0F});
    scene.world.update({});
    REQUIRE(scene.world.fallen().size() == 1);
    CHECK(scene.phonesDrawn() == 0);
}

TEST_CASE("a person whom the player's car knocks down calls from the ground") {
    StreetScene scene;
    World& world = scene.world;
    constexpr std::size_t kCar = 0;
    world.placeCar(kCar, kOpenSpot, 0.0F);
    world.placePlayer({kOpenSpot.x, kOpenSpot.y + kCarHalfSize.y + 1.0F});
    world.update({.enterExit = true});
    REQUIRE(world.playerCar() == kCar);
    // 2 cm before the person, on its way east.
    const Vec2 person = world.pedestrianPosition(scene.person);
    const float reach = kCarHalfSize.x + kPedestrianRadius + 0.02F;
    world.placeCar(kCar, {person.x - reach, person.y}, 0.0F, {8.0F, 0.0F});
    for (int i = 0; i < 60; ++i) {
        world.update({});
    }
    REQUIRE(world.pedestrianDown(scene.person) == 1.0F);
    const std::vector<PhonePlace> places = phonePlaces(world, 0.5F);
    REQUIRE(places.size() == 1);
    // The phone is over the head that the window draws, far from the feet.
    const Vec2 feet = world.pedestrianPosition(scene.person);
    const std::vector<PedestrianPose> people =
        pedestriansInView(world, 0.5F, viewAround(feet, 1.0F));
    REQUIRE(people.size() == 1);
    CHECK(distance(places[0].head, drawnHead(people[0])) < 0.12F);
    CHECK(distance(places[0].head, feet) > 1.5F);
}
