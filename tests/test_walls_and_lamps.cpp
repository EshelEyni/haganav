#include "core/map/city_map.hpp"
#include "core/map/city_mesh.hpp"
#include "core/map/plants.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/map/street_index.hpp"
#include "core/map/sun_shadow.hpp"
#include "core/map/walls_and_lamps.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iterator>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// Lets a value sit a hair past a limit, for float rounding.
constexpr float kSlack = 0.001F;
constexpr float kHalfWall = kWallThickness / 2.0F;

// A counter-clockwise box from (x0, y0) to (x1, y1).
std::vector<Vec2> box(float x0, float y0, float x1, float y1) {
    return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
}

Road road(std::string kind, float width, std::vector<Vec2> points) {
    Road r;
    r.kind = std::move(kind);
    r.width = width;
    r.drivable = true;
    r.points = std::move(points);
    return r;
}

MapBuilding building(std::string kind, float height, std::vector<Vec2> footprint) {
    MapBuilding b;
    b.kind = std::move(kind);
    b.height = height;
    b.footprint = std::move(footprint);
    return b;
}

// The houses of town(), by their x, in the row north of the street.
constexpr std::array<float, 12> kHouseColumns{-100.0F, -84.0F, -68.0F, -52.0F, -36.0F, -20.0F,
                                              20.0F,   36.0F,  52.0F,  68.0F,  84.0F,  100.0F};

// A small town. A residential street runs east-west along y = 0, and a
// tertiary road north-south along x = 0. Rows of houses stand north and
// south of the street, 6 m apart. A footway runs behind the west half of
// the south row. A shed stands in the first house's back yard, and a kiosk
// on the tertiary road's sidewalk.
//
// Building i is the north house of column i, building 12 + i the south one.
CityMap town() {
    CityMap map;
    map.roads.push_back(road("residential", 7.0F, {{-120.0F, 0.0F}, {120.0F, 0.0F}}));
    map.roads.push_back(road("tertiary", 9.0F, {{0.0F, -108.0F}, {0.0F, 108.0F}}));
    Road footway = road("footway", 2.0F, {{-120.0F, -23.0F}, {-10.0F, -23.0F}});
    footway.drivable = false;
    map.roads.push_back(footway);
    for (const float x : kHouseColumns) {
        map.buildings.push_back(building("house", 6.0F, box(x - 5.0F, 10.0F, x + 5.0F, 20.0F)));
    }
    for (const float x : kHouseColumns) {
        map.buildings.push_back(building("house", 6.0F, box(x - 5.0F, -20.0F, x + 5.0F, -10.0F)));
    }
    map.buildings.push_back(building("shed", 2.5F, box(-98.0F, 21.5F, -95.0F, 23.5F)));
    map.buildings.push_back(building("kiosk", 3.0F, box(4.6F, -52.0F, 8.0F, -44.0F)));
    for (std::size_t i = 0; i < map.buildings.size(); ++i) {
        map.buildings[i].osmId = static_cast<std::int64_t>(i) + 1;
    }
    return map;
}

// The shortest distance from a segment to the outline of a ring.
float segmentToRing(Vec2 a, Vec2 b, std::span<const Vec2> ring) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < ring.size(); ++i) {
        best = std::min(best, distanceBetweenSegments(a, b, ring[i], ring[(i + 1) % ring.size()]));
    }
    return best;
}

// The shortest distance from a segment to a road's center line.
float segmentToRoad(Vec2 a, Vec2 b, const Road& r) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < r.points.size(); ++i) {
        best = std::min(best, distanceBetweenSegments(a, b, r.points[i], r.points[i + 1]));
    }
    return best;
}

std::vector<GardenWall> wallsOf(std::span<const GardenWall> walls, std::uint32_t house) {
    std::vector<GardenWall> found;
    std::ranges::copy_if(walls, std::back_inserter(found),
                         [house](const GardenWall& w) { return w.building == house; });
    return found;
}

// A ground point back from render space (see groundToRender).
Vec2 ground(Vec3 p) {
    return {p.x, -p.z};
}

// Twice the area of triangle i of a mesh, seen from above. It is positive
// when the triangle faces up.
float upwardArea(const MeshData& mesh, std::size_t i) {
    return cross(ground(mesh.positions[3 * i]), ground(mesh.positions[(3 * i) + 1]),
                 ground(mesh.positions[(3 * i) + 2]));
}

} // namespace

TEST_CASE("segment distance is 0 where segments cross, and the gap elsewhere") {
    CHECK(distanceBetweenSegments({-1.0F, 0.0F}, {1.0F, 0.0F}, {0.0F, -1.0F}, {0.0F, 1.0F}) ==
          doctest::Approx(0.0F));
    CHECK(distanceBetweenSegments({0.0F, 0.0F}, {4.0F, 0.0F}, {0.0F, 3.0F}, {4.0F, 3.0F}) ==
          doctest::Approx(3.0F));
    // A T: the end of one segment stops short of the other.
    CHECK(distanceBetweenSegments({0.0F, 0.0F}, {4.0F, 0.0F}, {2.0F, 0.5F}, {2.0F, 5.0F}) ==
          doctest::Approx(0.5F));
    CHECK(cross({0.0F, 0.0F}, {1.0F, 0.0F}, {0.0F, 1.0F}) > 0.0F);
}

TEST_CASE("houses are low buildings with a house-sized footprint") {
    CHECK(isHousePlot(building("house", 6.0F, box(0.0F, 0.0F, 10.0F, 10.0F))));
    CHECK(isHousePlot(building("yes", 6.0F, box(0.0F, 0.0F, 12.0F, 15.0F))));
    CHECK_FALSE(isHousePlot(building("house", 3.0F, box(0.0F, 0.0F, 4.0F, 5.0F))));  // a shed
    CHECK_FALSE(isHousePlot(building("yes", 6.0F, box(0.0F, 0.0F, 30.0F, 20.0F))));  // too big
    CHECK_FALSE(isHousePlot(building("yes", 20.0F, box(0.0F, 0.0F, 12.0F, 15.0F)))); // too tall
    CHECK_FALSE(isHousePlot(building("house", 6.0F, {{0.0F, 0.0F}, {10.0F, 0.0F}})));
}

TEST_CASE("only tertiary and bigger roads get street lamps") {
    for (const char* kind : {"tertiary", "secondary", "primary", "trunk", "motorway"}) {
        CHECK(hasStreetLamps(road(kind, 9.0F, {{0.0F, 0.0F}, {10.0F, 0.0F}})));
    }
    for (const char* kind : {"residential", "service", "living_street", "tertiary_link"}) {
        CHECK_FALSE(hasStreetLamps(road(kind, 7.0F, {{0.0F, 0.0F}, {10.0F, 0.0F}})));
    }
    Road path = road("tertiary", 9.0F, {{0.0F, 0.0F}, {10.0F, 0.0F}});
    path.drivable = false;
    CHECK_FALSE(hasStreetLamps(path));
}

TEST_CASE("garden walls stay off roads, sidewalks and other buildings") {
    const CityMap map = town();
    const std::vector<GardenWall> walls = placeGardenWalls(map, 1U);
    REQUIRE(walls.size() > 40);
    for (const GardenWall& wall : walls) {
        // Only the 24 houses get walls, not the shed or the kiosk.
        REQUIRE(wall.building < 24U);
        for (const Road& r : map.roads) {
            // The wall's face stays off the road and its sidewalk.
            CHECK(segmentToRoad(wall.a, wall.b, r) >= roadClearance(r) + kHalfWall - kSlack);
        }
        for (std::size_t i = 0; i < map.buildings.size(); ++i) {
            const std::vector<Vec2>& ring = map.buildings[i].footprint;
            const float distance = segmentToRing(wall.a, wall.b, ring);
            if (i == wall.building) {
                CHECK(distance >= kMinYard - kSlack); // a yard all around its own house
            } else {
                CHECK(distance >= kHalfWall + kWallBuildingGap - kSlack);
                CHECK_FALSE(insidePolygon(ring, wall.a));
            }
        }
        CHECK(wall.height >= kMinWallHeight);
        CHECK(wall.height <= kMaxWallHeight);
        CHECK(wall.stone < kWallStones.size());
    }
}

TEST_CASE("a wall moves in toward its house to stay off the street and the footway") {
    const std::vector<GardenWall> walls = placeGardenWalls(town(), 1U);
    // A level wall of house `house` between y0 and y1.
    const auto hasLevelWall = [&](std::uint32_t house, float y0, float y1) {
        return std::ranges::any_of(wallsOf(walls, house), [&](const GardenWall& w) {
            return std::abs(w.a.y - w.b.y) < kSlack && w.a.y >= y0 && w.a.y <= y1;
        });
    };
    // The street's sidewalk ends at y = 5.9. A full yard would put the front
    // wall at y = 6, so it moves in to y = 6.5.
    CHECK(hasLevelWall(0, 5.9F + kWallRoadGap + kHalfWall, 10.0F - kMinYard));
    CHECK_FALSE(hasLevelWall(0, 5.0F, 6.4F));
    // Behind the south row, the footway's edge is at y = -21.7.
    CHECK(hasLevelWall(12, -21.75F, -21.0F));
    // East of the footway, the yard is full.
    CHECK(hasLevelWall(18, -24.0F - kSlack, -24.0F + kSlack));
}

TEST_CASE("a wall stops short of a shed in the yard") {
    const CityMap map = town();
    const std::vector<GardenWall> walls = wallsOf(placeGardenWalls(map, 1U), 0);
    const std::vector<Vec2>& shed = map.buildings[24].footprint;
    // The back wall runs on, west and east of the shed.
    const auto backWall = [&](float x) {
        return std::ranges::any_of(walls, [&](const GardenWall& w) {
            return std::abs(w.a.y - w.b.y) < kSlack && w.a.y > 20.0F &&
                   std::min(w.a.x, w.b.x) <= x && std::max(w.a.x, w.b.x) >= x;
        });
    };
    CHECK(backWall(-103.0F));
    CHECK(backWall(-93.0F));
    CHECK_FALSE(backWall(-96.5F));
    for (const GardenWall& wall : walls) {
        CHECK(segmentToRing(wall.a, wall.b, shed) >= kHalfWall + kWallBuildingGap - kSlack);
    }
}

TEST_CASE("each wall has a gate gap toward the street") {
    CityMap map;
    map.roads.push_back(road("residential", 7.0F, {{-60.0F, 0.0F}, {60.0F, 0.0F}}));
    map.buildings.push_back(building("house", 6.0F, box(-5.0F, 10.0F, 5.0F, 20.0F)));
    const std::vector<GardenWall> walls = placeGardenWalls(map, 1U);
    // Four sides: the street side is in two runs, one on each side of the gate.
    REQUIRE(walls.size() == 5);
    std::vector<GardenWall> front;
    std::ranges::copy_if(walls, std::back_inserter(front), [](const GardenWall& w) {
        return std::abs(w.a.y - w.b.y) < kSlack && w.a.y < 10.0F;
    });
    REQUIRE(front.size() == 2);
    // The gate is kGateWidth wide, in front of the house's middle. Its two
    // wall ends are open, so they get end faces.
    const Vec2 gate{0.0F, front[0].a.y};
    for (const GardenWall& wall : walls) {
        CHECK(distanceToSegment(gate, wall.a, wall.b) >= (kGateWidth / 2.0F) - kSlack);
    }
    int openEnds = 0;
    for (const GardenWall& wall : front) {
        for (const auto& [end, open] :
             {std::pair{wall.a, wall.openA}, std::pair{wall.b, wall.openB}}) {
            if (open) {
                ++openEnds;
                CHECK(std::abs(end.x) == doctest::Approx(kGateWidth / 2.0F));
            }
        }
    }
    CHECK(openEnds == 2);
    // The other three sides are whole, with closed corners.
    for (const GardenWall& wall : walls) {
        if (std::abs(wall.a.y - wall.b.y) > kSlack || wall.a.y > 10.0F) {
            CHECK_FALSE(wall.openA);
            CHECK_FALSE(wall.openB);
        }
    }

    // Every house in the town has a gate: an open end somewhere.
    const std::vector<GardenWall> townWalls = placeGardenWalls(town(), 1U);
    for (std::uint32_t house = 0; house < 24; ++house) {
        const std::vector<GardenWall> own = wallsOf(townWalls, house);
        CHECK(std::ranges::any_of(own, [](const GardenWall& w) { return w.openA || w.openB; }));
    }
}

TEST_CASE("neighbors with a narrow gap share one wall") {
    CityMap map;
    map.roads.push_back(road("residential", 7.0F, {{-60.0F, 0.0F}, {60.0F, 0.0F}}));
    map.buildings.push_back(building("house", 6.0F, box(-13.0F, 10.0F, -3.0F, 20.0F)));
    map.buildings.push_back(building("house", 6.0F, box(3.0F, 10.0F, 13.0F, 20.0F)));
    const std::vector<GardenWall> walls = placeGardenWalls(map, 1U);
    // The walls in the 6 m gap between the houses.
    std::vector<GardenWall> between;
    std::ranges::copy_if(walls, std::back_inserter(between), [](const GardenWall& w) {
        return std::abs(w.a.x) < 2.0F && std::abs(w.b.x) < 2.0F;
    });
    REQUIRE_FALSE(between.empty());
    for (const GardenWall& wall : between) {
        CHECK(wall.a.x == doctest::Approx(0.0F)); // halfway between the houses
        CHECK(wall.b.x == doctest::Approx(0.0F));
        CHECK(wall.building == between.front().building); // one wall, not two
    }
}

TEST_CASE("wall placement repeats with its seed") {
    const CityMap map = town();
    const std::vector<GardenWall> first = placeGardenWalls(map, 7U);
    const std::vector<GardenWall> again = placeGardenWalls(map, 7U);
    const std::vector<GardenWall> other = placeGardenWalls(map, 8U);
    REQUIRE(first.size() == again.size());
    REQUIRE(first.size() == other.size()); // the seed picks looks, not places
    bool looksDiffer = false;
    for (std::size_t i = 0; i < first.size(); ++i) {
        CHECK(first[i].a.x == again[i].a.x);
        CHECK(first[i].a.y == again[i].a.y);
        CHECK(first[i].b.x == again[i].b.x);
        CHECK(first[i].b.y == again[i].b.y);
        CHECK(first[i].height == again[i].height);
        CHECK(first[i].stone == again[i].stone);
        CHECK(first[i].building == again[i].building);
        CHECK(first[i].openA == again[i].openA);
        CHECK(first[i].openB == again[i].openB);
        CHECK(first[i].a.x == other[i].a.x);
        looksDiffer = looksDiffer || first[i].height != other[i].height;
    }
    CHECK(looksDiffer);
}

TEST_CASE("street lamps stand about every 24 m on both sides of a big road") {
    CityMap map;
    // Two pieces, so the spacing carries over a bend point.
    map.roads.push_back(road("tertiary", 9.0F, {{0.0F, 0.0F}, {100.0F, 0.0F}, {240.0F, 0.0F}}));
    map.roads.push_back(road("residential", 7.0F, {{0.0F, 100.0F}, {240.0F, 100.0F}}));
    const std::vector<StreetLamp> lamps = placeStreetLamps(map);
    REQUIRE(lamps.size() == 20); // none along the residential street
    const float offset = 4.5F + kLampCurbOffset;
    for (const float side : {1.0F, -1.0F}) {
        std::vector<float> xs;
        for (const StreetLamp& lamp : lamps) {
            if (lamp.foot.y * side > 0.0F) {
                xs.push_back(lamp.foot.x);
                CHECK(lamp.foot.y == doctest::Approx(side * offset));
                CHECK(lamp.toRoad.x == doctest::Approx(0.0F));
                CHECK(lamp.toRoad.y == doctest::Approx(-side)); // the arm points over the road
            }
        }
        REQUIRE(xs.size() == 10);
        std::ranges::sort(xs);
        CHECK(xs.front() == doctest::Approx(kLampSpacing / 2.0F));
        for (std::size_t i = 1; i < xs.size(); ++i) {
            CHECK(xs[i] - xs[i - 1] == doctest::Approx(kLampSpacing).epsilon(0.001));
        }
    }
}

TEST_CASE("lamps stay off roads and buildings, at the curb edge of the sidewalk") {
    const CityMap map = town();
    const std::vector<StreetLamp> lamps = placeStreetLamps(map);
    // 9 pairs along the tertiary road. The pair at the junction would stand
    // on the street, and one lamp in the kiosk.
    CHECK(lamps.size() == 15);
    const Road& tertiary = map.roads[1];
    for (const StreetLamp& lamp : lamps) {
        for (const Road& r : map.roads) {
            const float distance = segmentToRoad(lamp.foot, lamp.foot, r);
            CHECK(distance >= (r.width / 2.0F) + kCurbWidth + (kLampPoleWidth / 2.0F) - kSlack);
        }
        // On the tertiary road's sidewalk, just behind the curb: never in
        // the middle of the sidewalk, where people walk.
        const float fromCenter = segmentToRoad(lamp.foot, lamp.foot, tertiary);
        CHECK(fromCenter == doctest::Approx((tertiary.width / 2.0F) + kLampCurbOffset));
        CHECK(fromCenter < roadClearance(tertiary) - 2.0F);
        for (const MapBuilding& b : map.buildings) {
            CHECK_FALSE(insidePolygon(b.footprint, lamp.foot));
            CHECK(distanceToRing(b.footprint, lamp.foot) > kLampPoleWidth / 2.0F);
        }
    }
    CHECK(placeStreetLamps(map).size() == lamps.size()); // the same every time
}

TEST_CASE("walls and lamps build boxes, poles and flat shadows in the palette") {
    const GardenWall closed{{0.0F, 0.0F}, {10.0F, 0.0F}, 1.2F, 1, 0, false, false};
    GardenWall open = closed;
    open.openA = true;
    open.openB = true;
    const StreetLamp lamp{{0.0F, 5.1F}, {0.0F, -1.0F}};

    const WallLampMeshes wall = buildWallLampMeshes(std::array{closed}, {});
    CHECK(wall.solids.triangleCount() == 6); // a top and two long sides
    CHECK(buildWallLampMeshes(std::array{open}, {}).solids.triangleCount() == 10); // + ends
    CHECK(wall.shadows.triangleCount() == 4); // a six-sided outline
    // The top lies at the wall's height, in its stone color.
    CHECK(wall.solids.positions[0].y == doctest::Approx(1.2F));
    CHECK(wall.solids.colors[0] == kWallStones[1]);

    const WallLampMeshes post = buildWallLampMeshes({}, std::array{lamp});
    CHECK(post.solids.triangleCount() == 22); // pole, top, arm, head and glass
    CHECK(post.shadows.triangleCount() == 6); // pole, arm and head
    float top = 0.0F;
    for (const Vec3 p : post.solids.positions) {
        top = std::max(top, p.y);
    }
    CHECK(top == doctest::Approx(kLampHeight));
    const std::array palette{Rgba{0xcf, 0xc9, 0xb4, 255}, Rgba{0x2b, 0x2e, 0x36, 255}};
    for (const Rgba color : palette) {
        CHECK(std::ranges::find(post.solids.colors, color) != post.solids.colors.end());
    }

    for (const WallLampMeshes* meshes : {&wall, &post}) {
        CHECK(meshes->solids.uvs.size() == meshes->solids.positions.size());
        CHECK(meshes->solids.colors.size() == meshes->solids.positions.size());
        for (std::size_t i = 0; i < meshes->shadows.triangleCount(); ++i) {
            CHECK(upwardArea(meshes->shadows, i) > 0.0F); // faces up, or the GPU would skip it
        }
        for (const Vec3 p : meshes->shadows.positions) {
            CHECK(p.y == 0.0F); // flat on the ground
        }
        for (const Rgba c : meshes->shadows.colors) {
            CHECK(c == kShadowCoverage);
        }
    }
}

TEST_CASE("wall and lamp tiles split by place and hold all their triangles") {
    const CityMap map = town();
    const std::vector<GardenWall> walls = placeGardenWalls(map, 1U);
    const std::vector<StreetLamp> lamps = placeStreetLamps(map);
    const WallLampMeshes whole = buildWallLampMeshes(walls, lamps);
    const std::vector<WallLampTile> tiles = buildWallLampTiles(walls, lamps, 64.0F);
    CHECK(tiles.size() > 4);
    std::size_t solids = 0;
    std::size_t shadows = 0;
    for (const WallLampTile& tile : tiles) {
        solids += tile.meshes.solids.triangleCount();
        shadows += tile.meshes.shadows.triangleCount();
        for (const MeshData* mesh : {&tile.meshes.solids, &tile.meshes.shadows}) {
            for (const Vec3 p : mesh->positions) {
                const Vec2 g = ground(p);
                CHECK(g.x >= tile.bounds.min.x - kSlack);
                CHECK(g.x <= tile.bounds.max.x + kSlack);
                CHECK(g.y >= tile.bounds.min.y - kSlack);
                CHECK(g.y <= tile.bounds.max.y + kSlack);
            }
        }
    }
    CHECK(solids == whole.solids.triangleCount());
    CHECK(shadows == whole.shadows.triangleCount());
}

TEST_CASE("an empty map, or roads alone, get no walls") {
    CHECK(placeGardenWalls(CityMap{}, 1U).empty());
    CHECK(placeStreetLamps(CityMap{}).empty());
    CityMap roadsOnly;
    roadsOnly.roads.push_back(road("primary", 12.0F, {{0.0F, 0.0F}, {50.0F, 0.0F}}));
    CHECK(placeGardenWalls(roadsOnly, 1U).empty());
    CHECK(placeStreetLamps(roadsOnly).size() == 4);
    CHECK(buildWallLampTiles({}, {}).empty());
}

TEST_CASE("time wall and lamp placement for the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const auto start = std::chrono::steady_clock::now();
    const std::vector<GardenWall> walls = placeGardenWalls(*loaded.map, 1U);
    const std::vector<StreetLamp> lamps = placeStreetLamps(*loaded.map);
    const auto placed = std::chrono::steady_clock::now();
    const std::vector<WallLampTile> tiles = buildWallLampTiles(walls, lamps);
    const auto built = std::chrono::steady_clock::now();
    std::size_t triangles = 0;
    for (const WallLampTile& tile : tiles) {
        triangles += tile.meshes.solids.triangleCount() + tile.meshes.shadows.triangleCount();
    }
    const auto ms = [](auto from, auto to) {
        return std::chrono::duration<double, std::milli>(to - from).count();
    };
    MESSAGE(walls.size() << " wall runs and " << lamps.size() << " lamps placed in "
                         << ms(start, placed) << " ms, " << tiles.size() << " tiles with "
                         << triangles << " triangles built in " << ms(placed, built) << " ms");
}
