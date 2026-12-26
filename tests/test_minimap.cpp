#include "core/hud/minimap.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

Road road(std::string kind, bool drivable, std::vector<Vec2> points = {{0, 0}, {10, 0}}) {
    Road r;
    r.kind = std::move(kind);
    r.width = 6.0F;
    r.drivable = drivable;
    r.points = std::move(points);
    return r;
}

std::vector<Vec2> square(float x0, float y0, float x1, float y1) {
    return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; // counter-clockwise
}

} // namespace

TEST_CASE("main roads are thick, other car roads thin, the rest hidden") {
    CHECK(minimapRoadClass(road("tertiary", true)) == MinimapRoadClass::Main);
    CHECK(minimapRoadClass(road("primary", true)) == MinimapRoadClass::Main);
    CHECK(minimapRoadClass(road("motorway", true)) == MinimapRoadClass::Main);
    CHECK(minimapRoadClass(road("tertiary_link", true)) == MinimapRoadClass::Minor);
    CHECK(minimapRoadClass(road("residential", true)) == MinimapRoadClass::Minor);
    CHECK(minimapRoadClass(road("service", true)) == MinimapRoadClass::Minor);
    CHECK(minimapRoadClass(road("footway", false)) == MinimapRoadClass::Hidden);
    CHECK(minimapRoadClass(road("pedestrian", false)) == MinimapRoadClass::Hidden);
}

TEST_CASE("the minimap image covers the city with north up") {
    CityMap map;
    map.city.boundsMin = {-500, -200};
    map.city.boundsMax = {500, 300};
    const MinimapImage image = fitMinimapImage(map, 0.5F, 4096);
    CHECK(image.pixelsPerMeter == doctest::Approx(0.5));
    CHECK(image.width == 500 + (2 * kMinimapImageMargin));
    CHECK(image.height == 250 + (2 * kMinimapImageMargin));

    // The north-west corner is at the top left, inside the margin.
    const Vec2 northWest = image.toPixel({-500, 300});
    CHECK(northWest.x == doctest::Approx(kMinimapImageMargin));
    CHECK(northWest.y == doctest::Approx(kMinimapImageMargin));
    // The south-east corner is at the bottom right.
    const Vec2 southEast = image.toPixel({500, -200});
    CHECK(southEast.x == doctest::Approx(500 + kMinimapImageMargin));
    CHECK(southEast.y == doctest::Approx(250 + kMinimapImageMargin));
}

TEST_CASE("a big city shrinks to fit the largest image size") {
    CityMap map;
    map.city.boundsMin = {0, 0};
    map.city.boundsMax = {10000, 5000};
    const MinimapImage image = fitMinimapImage(map, 0.5F, 1024);
    CHECK(image.width <= 1024);
    CHECK(image.height <= 1024);
    CHECK(image.width == 1024);
    CHECK(image.pixelsPerMeter == doctest::Approx((1024.0 - (2 * kMinimapImageMargin)) / 10000.0));
}

TEST_CASE("car roads outside the city bounds grow the image; footways do not") {
    CityMap map;
    map.city.boundsMin = {0, 0};
    map.city.boundsMax = {100, 100};
    map.roads.push_back(road("residential", true, {{50, 50}, {300, 50}}));
    map.roads.push_back(road("footway", false, {{50, 50}, {50, 900}}));
    const MinimapImage image = fitMinimapImage(map, 1.0F, 4096);
    CHECK(image.width == 300 + (2 * kMinimapImageMargin));
    CHECK(image.height == 100 + (2 * kMinimapImageMargin));
}

TEST_CASE("signed area is positive for counter-clockwise points") {
    const std::vector<Vec2> ccw = square(0, 0, 4, 3);
    CHECK(signedArea(ccw) == doctest::Approx(12.0));
    const std::vector<Vec2> cw(ccw.rbegin(), ccw.rend());
    CHECK(signedArea(cw) == doctest::Approx(-12.0));
    CHECK(signedArea(std::vector<Vec2>{}) == 0.0F);
}

TEST_CASE("a circle polygon is counter-clockwise, with every corner on the circle") {
    const Vec2 center{10, -5};
    const std::vector<Vec2> circle = circlePolygon(center, 3.0F, 64);
    REQUIRE(circle.size() == 64);
    for (const Vec2& p : circle) {
        CHECK(std::hypot(p.x - center.x, p.y - center.y) == doctest::Approx(3.0));
    }
    CHECK(signedArea(circle) == doctest::Approx(std::numbers::pi * 9.0).epsilon(0.01));
    CHECK(circlePolygon(center, 3.0F, 2).empty());
}

TEST_CASE("clipping keeps the part of a polygon inside the clip polygon") {
    const std::vector<Vec2> clip = square(-1, -1, 1, 1);

    SUBCASE("fully inside: unchanged") {
        const std::vector<Vec2> inside = square(-0.5F, -0.5F, 0.5F, 0.5F);
        CHECK(signedArea(clipConvexPolygon(inside, clip)) == doctest::Approx(1.0));
    }
    SUBCASE("half outside: cut in half") {
        const std::vector<Vec2> half = square(0, -1, 2, 1);
        const std::vector<Vec2> cut = clipConvexPolygon(half, clip);
        CHECK(signedArea(cut) == doctest::Approx(2.0));
        for (const Vec2& p : cut) {
            CHECK(p.x <= 1.0F);
        }
    }
    SUBCASE("covering the clip polygon: becomes the clip polygon") {
        const std::vector<Vec2> big = square(-10, -10, 10, 10);
        CHECK(signedArea(clipConvexPolygon(big, clip)) == doctest::Approx(4.0));
    }
    SUBCASE("no overlap: empty") {
        CHECK(clipConvexPolygon(square(5, 5, 6, 6), clip).empty());
    }
    SUBCASE("a clockwise polygon comes out counter-clockwise") {
        const std::vector<Vec2> ccw = square(0, 0, 3, 3);
        const std::vector<Vec2> cw(ccw.rbegin(), ccw.rend());
        CHECK(signedArea(clipConvexPolygon(cw, clip)) == doctest::Approx(1.0));
    }
}

TEST_CASE("the screen view box is cut down to the round minimap") {
    // A view box far bigger than the minimap, as when the camera zooms out.
    const std::vector<Vec2> view = square(-1000, -600, 1000, 600);
    const std::vector<Vec2> circle = circlePolygon({0, 0}, kMinimapRadiusMeters, 64);
    const std::vector<Vec2> cut = clipConvexPolygon(view, circle);
    CHECK(signedArea(cut) == doctest::Approx(signedArea(circle)));
    for (const Vec2& p : cut) {
        CHECK(std::hypot(p.x, p.y) <= kMinimapRadiusMeters + 0.01F);
    }
}

TEST_CASE("a ray that points down hits the ground; others miss") {
    // From 70 m up, straight down: lands right below. Render z = -north.
    const std::optional<Vec2> below = rayGroundHit({5, 70, -8}, {0, -1, 0});
    REQUIRE(below);
    CHECK(below->x == doctest::Approx(5.0));
    CHECK(below->y == doctest::Approx(8.0));

    // 45 degrees down and toward the north (render -z).
    const std::optional<Vec2> slanted = rayGroundHit({0, 10, 0}, {0, -1, -1});
    REQUIRE(slanted);
    CHECK(slanted->x == doctest::Approx(0.0));
    CHECK(slanted->y == doctest::Approx(10.0));

    CHECK_FALSE(rayGroundHit({0, 10, 0}, {0, 1, 0}));  // points up
    CHECK_FALSE(rayGroundHit({0, 10, 0}, {1, 0, 0}));  // flat
    CHECK_FALSE(rayGroundHit({0, -1, 0}, {0, -1, 0})); // starts below ground
}

TEST_CASE("a ray through a point 1 m up gives the ground point right under it") {
    // The camera at its closest zoom, over a spot far from the map's origin.
    const Vec3 camera = groundToRender({1200, -800}, 45.0F);
    // A chest near the corner of the view, 38 m east and 22 m north of the camera.
    const Vec2 person{1238, -778};
    const Vec3 chest = groundToRender(person, 1.0F);
    const Vec3 toChest{chest.x - camera.x, chest.y - camera.y, chest.z - camera.z};

    const std::optional<Vec2> aim = rayGroundHit(camera, toChest, 1.0F);
    REQUIRE(aim);
    CHECK(aim->x == doctest::Approx(person.x).epsilon(1e-6));
    CHECK(aim->y == doctest::Approx(person.y).epsilon(1e-6));

    // The same ray goes on past the chest. It meets the ground about 1 m
    // farther out, so aiming at the ground would miss the person.
    const std::optional<Vec2> ground = rayGroundHit(camera, toChest);
    REQUIRE(ground);
    CHECK(std::hypot(ground->x - person.x, ground->y - person.y) ==
          doctest::Approx(1.0).epsilon(0.01));

    CHECK_FALSE(rayGroundHit({0, 0.5F, 0}, {0, -1, 0}, 1.0F)); // starts below that height
    CHECK_FALSE(rayGroundHit({0, 10, 0}, {0, 1, 0}, 20.0F));   // points up
}

TEST_CASE("the minimap arrow points the way the player faces") {
    constexpr float kPi = std::numbers::pi_v<float>;
    // Screen y grows down, so north is -y on the minimap.
    const MinimapArrow north = minimapArrow(kPi / 2.0F);
    CHECK(north.tip.x == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(north.tip.y == doctest::Approx(-9.0F));
    // Facing north, the left corner is on the left (-x) and the right on the right.
    CHECK(north.left.x == doctest::Approx(-7.0F));
    CHECK(north.left.y == doctest::Approx(7.0F));
    CHECK(north.right.x == doctest::Approx(7.0F));
    CHECK(north.notch.y == doctest::Approx(3.0F));

    const MinimapArrow east = minimapArrow(0.0F);
    CHECK(east.tip.x == doctest::Approx(9.0F));
    CHECK(east.tip.y == doctest::Approx(0.0F));
    // Facing east, the player's left hand points north (up, -y).
    CHECK(east.left.y == doctest::Approx(-7.0F));
    CHECK(east.right.y == doctest::Approx(7.0F));

    const MinimapArrow southWest = minimapArrow(-3.0F * kPi / 4.0F);
    CHECK(southWest.tip.x < 0.0F); // west: left on screen
    CHECK(southWest.tip.y > 0.0F); // south: down on screen
}

TEST_CASE("the minimap arrow's triangles stay counter-clockwise at every facing") {
    // raylib skips a triangle whose corners go the wrong way round. Turning
    // the arrow must not flip its triangles. The sign of the signed area
    // tells which way the corners go, so it must match the unturned arrow.
    const MinimapArrow n = minimapArrow(std::numbers::pi_v<float> / 2.0F);
    const float northArea = signedArea(std::vector<Vec2>{n.tip, n.left, n.notch});
    for (int i = 0; i < 16; ++i) {
        const float facing = static_cast<float>(i) * std::numbers::pi_v<float> / 8.0F;
        const MinimapArrow a = minimapArrow(facing);
        const float firstArea = signedArea(std::vector<Vec2>{a.tip, a.left, a.notch});
        const float secondArea = signedArea(std::vector<Vec2>{a.tip, a.notch, a.right});
        CHECK((firstArea > 0.0F) == (northArea > 0.0F));
        CHECK((secondArea > 0.0F) == (northArea > 0.0F));
        CHECK(std::abs(firstArea) == doctest::Approx(std::abs(northArea))); // same shape
    }
}

TEST_CASE("a marker lands where its place is, with north up") {
    const Vec2 player{1000.0F, -500.0F};
    const float part = 100.0F / kMinimapRadiusMeters;
    const auto markerOf = [player](Vec2 place) {
        const std::vector<Vec2> markers = minimapMarkers(player, std::vector<Vec2>{place});
        REQUIRE(markers.size() == 1);
        return markers[0];
    };
    const Vec2 east = markerOf({1100.0F, -500.0F});
    CHECK(east.x == doctest::Approx(part));
    CHECK(east.y == doctest::Approx(0.0F));
    const Vec2 north = markerOf({1000.0F, -400.0F});
    CHECK(north.x == doctest::Approx(0.0F));
    CHECK(north.y == doctest::Approx(-part)); // screen y grows down
    const Vec2 here = markerOf(player);
    CHECK(here.x == 0.0F);
    CHECK(here.y == 0.0F);
}

TEST_CASE("of the places outside the minimap, only the closest gets a marker") {
    // The way to the closest one is a 3-4-5 triangle: 500 m to the south-west.
    const std::vector<Vec2> places{{2000.0F, 0.0F}, {-300.0F, -400.0F}, {0.0F, 900.0F}};
    const std::vector<Vec2> markers = minimapMarkers({0.0F, 0.0F}, places);
    REQUIRE(markers.size() == 1);
    CHECK(markers[0].x == doctest::Approx(-0.6F * kMinimapMarkerReach));
    CHECK(markers[0].y == doctest::Approx(0.8F * kMinimapMarkerReach));

    // One inside, so the far ones get none.
    const std::vector<Vec2> withNear{{2000.0F, 0.0F}, {0.0F, 100.0F}, {-300.0F, -400.0F}};
    const std::vector<Vec2> one = minimapMarkers({0.0F, 0.0F}, withNear);
    REQUIRE(one.size() == 1);
    CHECK(one[0].y == doctest::Approx(-100.0F / kMinimapRadiusMeters));
}

TEST_CASE("a place near the edge that is not the closest still gets a marker") {
    // The minimap shows 330 m. From 287 m on, a marker is held inside the ring.
    // So a place at 310 m is on the minimap, but its marker sits at the edge.
    // The code sees them in either order, and each order takes its own branch.
    const Vec2 near{50.0F, 0.0F};
    const Vec2 edge{0.0F, -310.0F};
    const Vec2 outside{0.0F, -331.0F};
    for (const bool nearFirst : {false, true}) {
        CAPTURE(nearFirst);
        const auto markersOf = [&](Vec2 other) {
            return minimapMarkers({0.0F, 0.0F}, nearFirst ? std::vector<Vec2>{near, other}
                                                          : std::vector<Vec2>{other, near});
        };
        const std::vector<Vec2> markers = markersOf(edge);
        REQUIRE(markers.size() == 2);
        CHECK(markers[0].x == doctest::Approx(0.0F));
        CHECK(markers[0].y == doctest::Approx(kMinimapMarkerReach)); // south is down
        CHECK(markers[1].x == doctest::Approx(50.0F / kMinimapRadiusMeters));
        // A little farther out, only the closest one is left.
        CHECK(markersOf(outside).size() == 1);
    }
}

TEST_CASE("the closest marker comes last, so it is drawn on top") {
    const Vec2 near{20.0F, 0.0F};
    const Vec2 middle{0.0F, 100.0F};
    const Vec2 far{-200.0F, 0.0F};
    for (const std::vector<Vec2>& places :
         {std::vector<Vec2>{near, middle, far}, std::vector<Vec2>{far, near, middle},
          std::vector<Vec2>{far, middle, near}}) {
        const std::vector<Vec2> markers = minimapMarkers({0.0F, 0.0F}, places);
        REQUIRE(markers.size() == 3);
        CHECK(markers.back().x == doctest::Approx(20.0F / kMinimapRadiusMeters));
    }
}

TEST_CASE("a marker never jumps while the player walks toward its place") {
    const std::vector<Vec2> clinic{{0.0F, 0.0F}};
    float before = kMinimapMarkerReach;
    for (int meters = 1000; meters >= 0; --meters) {
        const std::vector<Vec2> markers =
            minimapMarkers({0.0F, -static_cast<float>(meters)}, clinic);
        REQUIRE(markers.size() == 1); // it is always there
        const float up = -markers[0].y;
        CHECK(up <= before + 1e-5F);
        CHECK(before - up <= (1.0F / kMinimapRadiusMeters) + 1e-4F);
        before = up;
    }
    CHECK(before == 0.0F);
}

TEST_CASE("no places and broken places give no markers") {
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    CHECK(minimapMarkers({0.0F, 0.0F}, {}).empty());
    CHECK(minimapMarkers({kNaN, 0.0F}, std::vector<Vec2>{{1.0F, 1.0F}}).empty());
    CHECK(minimapMarkers({0.0F, 0.0F}, std::vector<Vec2>{{kNaN, 1.0F}, {1.0F, 1.0F}}).size() == 1);
}
