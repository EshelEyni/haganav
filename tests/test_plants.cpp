#include "core/art/canopy_textures.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/city_map.hpp"
#include "core/map/plants.hpp"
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
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace haganav::core;

namespace {

// Lets a value sit a hair past a limit, for float rounding.
constexpr float kSlack = 0.001F;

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

// A small town. A residential street runs east-west along y = 0, and a
// tertiary road north-south along x = 0. Houses stand in rows north and
// south of the street. East of the town lie a park with a pond, and a
// forest. Farmland lies to the west.
CityMap town() {
    CityMap map;
    map.roads.push_back(road("residential", 7.0F, {{-180.0F, 0.0F}, {180.0F, 0.0F}}));
    map.roads.push_back(road("tertiary", 9.0F, {{0.0F, -120.0F}, {0.0F, 120.0F}}));
    Road footway = road("footway", 2.0F, {{-150.0F, 60.0F}, {150.0F, 60.0F}});
    footway.drivable = false;
    map.roads.push_back(footway);
    std::int64_t id = 1;
    for (float x = -160.0F; x <= 160.0F; x += 40.0F) {
        for (const float y : {18.0F, -30.0F}) {
            MapBuilding house;
            house.osmId = id++;
            house.kind = "house";
            house.height = 6.0F;
            house.footprint = box(x - 6.0F, y, x + 6.0F, y + 12.0F);
            map.buildings.push_back(house);
        }
    }
    map.landuse.push_back({1, LandUseKind::Park, box(300.0F, -150.0F, 600.0F, 150.0F)});
    map.landuse.push_back({2, LandUseKind::Water, box(400.0F, -20.0F, 440.0F, 20.0F)});
    map.landuse.push_back({3, LandUseKind::Forest, box(700.0F, -150.0F, 1000.0F, 150.0F)});
    map.landuse.push_back({4, LandUseKind::Farmland, box(-600.0F, -150.0F, -300.0F, 150.0F)});
    return map;
}

// Whether p is inside a polygon, by counting edge crossings to the east.
bool inside(std::span<const Vec2> ring, Vec2 p) {
    bool in = false;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % ring.size()];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + ((p.y - a.y) / (b.y - a.y) * (b.x - a.x))) {
            in = !in;
        }
    }
    return in;
}

float distanceToRing(std::span<const Vec2> ring, Vec2 p) {
    float best = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i < ring.size(); ++i) {
        best = std::min(best, distanceToSegment(p, ring[i], ring[(i + 1) % ring.size()]));
    }
    return best;
}

// The shortest distance from p to a road's center line.
float distanceToRoad(const Road& r, Vec2 p) {
    float best = std::numeric_limits<float>::max();
    for (std::size_t i = 0; i + 1 < r.points.size(); ++i) {
        best = std::min(best, distanceToSegment(p, r.points[i], r.points[i + 1]));
    }
    return best;
}

int countInside(const std::vector<Plant>& plants, std::span<const Vec2> ring) {
    return static_cast<int>(
        std::ranges::count_if(plants, [&](const Plant& p) { return inside(ring, p.position); }));
}

Plant plant(PlantKind kind, Vec2 position, float height, float radius) {
    Plant p;
    p.kind = kind;
    p.position = position;
    p.height = height;
    p.radius = radius;
    return p;
}

// The ground point (x east, y north) under a render-space point.
Vec2 groundOf(Vec3 v) {
    return {v.x, -v.z};
}

Triangle3 triangleAt(const MeshData& mesh, std::size_t t) {
    return {mesh.positions[3 * t], mesh.positions[(3 * t) + 1], mesh.positions[(3 * t) + 2]};
}

bool sameArrays(const MeshData& mesh) {
    return mesh.uvs.size() == mesh.positions.size() && mesh.colors.size() == mesh.positions.size();
}

} // namespace

TEST_CASE("plants never stand on a road, its sidewalk, or in or against a building") {
    const CityMap map = town();
    const std::vector<Plant> plants = placePlants(map, 1U);
    REQUIRE(plants.size() > 500);
    for (const Plant& p : plants) {
        for (const Road& r : map.roads) {
            const float distance = distanceToRoad(r, p.position);
            CHECK(distance >= roadClearance(r) + kSidewalkGap - kSlack);
            if (r.drivable) {
                // The canopy keeps off the road too (rule 5, readable first).
                CHECK(distance - (r.width / 2.0F) - p.radius >= kRoadEdgeGap - kSlack);
            }
        }
        for (const MapBuilding& b : map.buildings) {
            CHECK_FALSE(inside(b.footprint, p.position));
            CHECK(distanceToRing(b.footprint, p.position) >= kWallGap - kSlack);
        }
    }
}

TEST_CASE("bigger roads keep plants farther away") {
    const float residential = roadClearance(road("residential", 7.0F, {}));
    CHECK(residential > 3.5F);
    CHECK(roadClearance(road("secondary", 7.0F, {})) > residential);
    Road path = road("path", 2.0F, {});
    path.drivable = false;
    CHECK(roadClearance(path) < 2.0F);
}

TEST_CASE("no plant stands on the sidewalk of any road kind") {
    // Every highway kind the map pipeline writes, with its default width
    // (tools/mapgen/roads.py) and whether cars may use it.
    struct Kind {
        const char* name;
        float width;
        bool drivable;
    };
    constexpr std::array kKinds{
        Kind{"motorway", 14.0F, true},      Kind{"trunk", 12.0F, true},
        Kind{"primary", 11.0F, true},       Kind{"secondary", 9.0F, true},
        Kind{"tertiary", 8.0F, true},       Kind{"motorway_link", 6.0F, true},
        Kind{"trunk_link", 6.0F, true},     Kind{"primary_link", 6.0F, true},
        Kind{"secondary_link", 6.0F, true}, Kind{"tertiary_link", 6.0F, true},
        Kind{"unclassified", 6.0F, true},   Kind{"residential", 6.5F, true},
        Kind{"living_street", 5.0F, true},  Kind{"service", 4.0F, true},
        Kind{"road", 6.0F, true},           Kind{"track", 3.0F, false},
        Kind{"pedestrian", 5.0F, false},    Kind{"footway", 2.0F, false},
        Kind{"path", 1.5F, false},          Kind{"cycleway", 2.0F, false},
    };
    // One road of each kind, 40 m apart, all inside one park. A park grows
    // plants everywhere, so they crowd up to every road.
    CityMap map;
    float y = 0.0F;
    for (const Kind& kind : kKinds) {
        Road r = road(kind.name, kind.width, {{-150.0F, y}, {150.0F, y}});
        r.drivable = kind.drivable;
        map.roads.push_back(r);
        y += 40.0F;
    }
    map.landuse.push_back({1, LandUseKind::Park, box(-170.0F, -20.0F, 170.0F, y)});
    const std::vector<Plant> plants = placePlants(map, 1U);
    for (const Road& r : map.roads) {
        CAPTURE(r.kind);
        // The outer edge of the sidewalk that street_details draws.
        const float sidewalkEdge = (r.width / 2.0F) + streetStyle(r).sidewalk;
        float nearest = std::numeric_limits<float>::max();
        for (const Plant& p : plants) {
            const float distance = distanceToRoad(r, p.position);
            CHECK(distance >= sidewalkEdge + kSidewalkGap - kSlack);
            nearest = std::min(nearest, distance);
        }
        // Some plant stands close to the sidewalk's edge, so the check above
        // really tests something.
        CHECK(nearest < sidewalkEdge + kSidewalkGap + 2.0F);
    }
}

TEST_CASE("an empty outline does not stop plants from growing") {
    // The loader skips outlines with under 3 points. But if one ever got
    // through, its empty box must not make the planted area endless.
    const std::vector<Plant> before = placePlants(town(), 1U);
    CityMap map = town();
    MapBuilding empty;
    empty.osmId = 999;
    empty.kind = "house";
    empty.height = 6.0F;
    map.buildings.push_back(empty);
    map.landuse.push_back({99, LandUseKind::Park, {}});
    const std::vector<Plant> after = placePlants(map, 1U);
    REQUIRE(before.size() > 500);
    REQUIRE(after.size() == before.size());
    for (std::size_t i = 0; i < before.size(); ++i) {
        CHECK(after[i].position.x == before[i].position.x);
        CHECK(after[i].position.y == before[i].position.y);
    }
}

TEST_CASE("nothing grows in water, on farmland, or far from buildings and parks") {
    const CityMap map = town();
    const std::vector<Plant> plants = placePlants(map, 1U);
    CHECK(countInside(plants, map.landuse[1].polygon) == 0); // the pond
    CHECK(countInside(plants, map.landuse[3].polygon) == 0); // the farmland
    for (const Plant& p : plants) {
        // In the town, the park, or the forest.
        const bool inTown = std::abs(p.position.x) <= 166.0F + kGardenReach &&
                            std::abs(p.position.y) <= 30.0F + kGardenReach;
        const bool outside = p.position.x >= 300.0F - kPlantJitter;
        CHECK((inTown || outside));
    }
}

TEST_CASE("plant density is in range for parks and forests") {
    const CityMap map = town();
    const std::vector<Plant> plants = placePlants(map, 1U);
    // One spot per 6.5 x 6.5 m. A park grows a plant on about 40% of its
    // spots, a forest on about 60%.
    constexpr float kSpot = kPlantSpacing * kPlantSpacing;
    const float parkSpots = ((300.0F * 300.0F) - (40.0F * 40.0F)) / kSpot;
    const float forestSpots = (300.0F * 300.0F) / kSpot;
    const auto park = static_cast<float>(countInside(plants, map.landuse[0].polygon));
    const auto forest = static_cast<float>(countInside(plants, map.landuse[2].polygon));
    CHECK(park / parkSpots > 0.36F);
    CHECK(park / parkSpots < 0.44F);
    CHECK(forest / forestSpots > 0.56F);
    CHECK(forest / forestSpots < 0.64F);
}

TEST_CASE("gardens get every kind, palms stand by the street, sizes stay in range") {
    const CityMap map = town();
    const std::vector<Plant> plants = placePlants(map, 1U);
    std::array<int, kPlantKindCount> counts{};
    for (const Plant& p : plants) {
        ++counts.at(static_cast<std::size_t>(p.kind));
        CHECK(p.radius > 0.5F);
        CHECK(p.radius <= 2.8F);
        CHECK(p.shade >= 0.85F);
        CHECK(p.shade <= 1.0F);
        CHECK(p.picture < kCanopyPictures);
        if (p.kind == PlantKind::Tree || p.kind == PlantKind::Palm) {
            CHECK(p.height >= 4.0F);
            CHECK(p.height <= 9.0F);
        } else {
            CHECK(p.height >= 0.8F);
            CHECK(p.height <= 2.2F);
        }
        if (p.kind == PlantKind::Palm) {
            float sidewalkGap = std::numeric_limits<float>::max();
            for (const Road& r : map.roads) {
                sidewalkGap =
                    std::min(sidewalkGap, distanceToRoad(r, p.position) - roadClearance(r));
            }
            CHECK(sidewalkGap < kStreetEdgeBand);
        }
    }
    for (const int count : counts) {
        CHECK(count > 0);
    }
}

TEST_CASE("plants keep out of garden walls") {
    const CityMap map = town();
    const std::vector<GardenWall> walls = placeGardenWalls(map, 1U);
    REQUIRE(walls.size() > 20);
    // The distance from p to the nearest wall's center line.
    const auto nearestWall = [&walls](Vec2 p) {
        float best = std::numeric_limits<float>::max();
        for (const GardenWall& wall : walls) {
            best = std::min(best, distanceToSegment(p, wall.a, wall.b));
        }
        return best;
    };
    // Without the walls, some plants would grow in them. So the town does
    // test the rule.
    const std::vector<Plant> unwalled = placePlants(map, 1U);
    CHECK(std::ranges::any_of(unwalled, [&](const Plant& plant) {
        return nearestWall(plant.position) < kGardenWallGap;
    }));
    const std::vector<Plant> plants = placePlants(map, 1U, walls);
    CHECK(plants.size() < unwalled.size());
    for (const Plant& plant : plants) {
        CHECK(nearestWall(plant.position) >= kGardenWallGap);
        if (plant.kind == PlantKind::Tree || plant.kind == PlantKind::Palm) {
            // The trunk's foot stays more than 0.3 m off the wall's face.
            CHECK(nearestWall(plant.position) - (kWallThickness / 2.0F) > 0.3F);
        }
    }
}

TEST_CASE("placement repeats with its seed and changes with another") {
    const CityMap map = town();
    const std::vector<Plant> first = placePlants(map, 7U);
    const std::vector<Plant> again = placePlants(map, 7U);
    const std::vector<Plant> other = placePlants(map, 8U);
    const auto same = [](const Plant& a, const Plant& b) {
        return a.kind == b.kind && a.position.x == b.position.x && a.position.y == b.position.y &&
               a.height == b.height && a.radius == b.radius && a.picture == b.picture &&
               a.flipped == b.flipped && a.shade == b.shade;
    };
    REQUIRE(first.size() == again.size());
    CHECK(std::ranges::equal(first, again, same));
    CHECK_FALSE(std::ranges::equal(first, other, same));
}

TEST_CASE("an empty map, or roads alone, grow nothing") {
    CHECK(placePlants(CityMap{}, 1U).empty());
    CityMap roadsOnly;
    roadsOnly.roads.push_back(road("residential", 7.0F, {{0.0F, 0.0F}, {100.0F, 0.0F}}));
    CHECK(placePlants(roadsOnly, 1U).empty());
}

TEST_CASE("each plant gets a canopy, its shadows, and a trunk if it has one") {
    const std::array plants{plant(PlantKind::Tree, {0.0F, 0.0F}, 5.0F, 2.0F),
                            plant(PlantKind::Palm, {20.0F, 0.0F}, 8.0F, 2.5F),
                            plant(PlantKind::Bush, {40.0F, 0.0F}, 1.0F, 1.0F),
                            plant(PlantKind::Bougainvillea, {60.0F, 0.0F}, 1.5F, 1.2F)};
    const PlantMeshes meshes = buildPlantMeshes(plants);
    CHECK(meshes.canopies.triangleCount() == 4 * 2); // one quad each
    CHECK(meshes.trunks.triangleCount() == 2 * 6);   // three sides for the tree and the palm
    // The tree: top and lower crown. The palm: crown and trunk. Bushes: one.
    CHECK(meshes.shadows.triangleCount() == 4 + 4 + 2 + 2);
    CHECK(sameArrays(meshes.canopies));
    CHECK(sameArrays(meshes.trunks));
    CHECK(sameArrays(meshes.shadows));
    CHECK(buildPlantMeshes({}).canopies.positions.empty());
}

TEST_CASE("canopies face up, lowest first, and shadows lie flat on the ground") {
    const std::array plants{plant(PlantKind::Tree, {0.0F, 0.0F}, 6.0F, 2.0F),
                            plant(PlantKind::Bush, {5.0F, 0.0F}, 1.0F, 1.0F),
                            plant(PlantKind::Palm, {10.0F, 0.0F}, 8.0F, 2.5F),
                            plant(PlantKind::Bougainvillea, {15.0F, 0.0F}, 2.0F, 1.2F)};
    const PlantMeshes meshes = buildPlantMeshes(plants);
    float previous = 0.0F;
    for (std::size_t t = 0; t < meshes.canopies.triangleCount(); ++t) {
        const Triangle3 tri = triangleAt(meshes.canopies, t);
        CHECK(upwardArea2(tri) > 0.0F);
        CHECK(tri.a.y >= previous);
        previous = tri.a.y;
    }
    for (std::size_t t = 0; t < meshes.shadows.triangleCount(); ++t) {
        const Triangle3 tri = triangleAt(meshes.shadows, t);
        CHECK(upwardArea2(tri) > 0.0F);
        CHECK(tri.a.y == 0.0F);
        CHECK(tri.b.y == 0.0F);
        CHECK(tri.c.y == 0.0F);
    }
    CHECK(std::ranges::all_of(meshes.shadows.colors, [](Rgba c) { return c == kShadowCoverage; }));
}

TEST_CASE("a canopy's shadow is its outline, moved by the sun") {
    const std::array bush{plant(PlantKind::Bush, {10.0F, 20.0F}, 2.0F, 1.0F)};
    const PlantMeshes meshes = buildPlantMeshes(bush);
    Vec2 sum;
    for (const Vec3 v : meshes.shadows.positions) {
        sum = {sum.x + groundOf(v).x, sum.y + groundOf(v).y};
    }
    const auto count = static_cast<float>(meshes.shadows.positions.size());
    const Vec2 expected = shadowPoint({10.0F, 20.0F}, 2.0F);
    CHECK(sum.x / count == doctest::Approx(expected.x));
    CHECK(sum.y / count == doctest::Approx(expected.y));
    REQUIRE(meshes.shadows.uvs.size() == meshes.canopies.uvs.size());
    for (std::size_t i = 0; i < meshes.shadows.uvs.size(); ++i) { // the same picture
        CHECK(meshes.shadows.uvs[i].x == meshes.canopies.uvs[i].x);
        CHECK(meshes.shadows.uvs[i].y == meshes.canopies.uvs[i].y);
    }
}

TEST_CASE("trunks rise from the ground to the canopy and face outward") {
    const Vec2 foot{3.0F, 4.0F};
    const std::array tree{plant(PlantKind::Tree, foot, 5.0F, 2.0F)};
    const PlantMeshes meshes = buildPlantMeshes(tree);
    REQUIRE(meshes.trunks.triangleCount() == 6);
    float top = 0.0F;
    for (std::size_t t = 0; t < meshes.trunks.triangleCount(); ++t) {
        const Triangle3 tri = triangleAt(meshes.trunks, t);
        // The normal (b - a) x (c - a). Its ground part points away from the foot.
        const Vec3 u{tri.b.x - tri.a.x, tri.b.y - tri.a.y, tri.b.z - tri.a.z};
        const Vec3 v{tri.c.x - tri.a.x, tri.c.y - tri.a.y, tri.c.z - tri.a.z};
        const Vec2 facing{(u.y * v.z) - (u.z * v.y), -((u.x * v.y) - (u.y * v.x))};
        const Vec2 middle = groundOf(
            {(tri.a.x + tri.b.x + tri.c.x) / 3.0F, 0.0F, (tri.a.z + tri.b.z + tri.c.z) / 3.0F});
        CHECK((facing.x * (middle.x - foot.x)) + (facing.y * (middle.y - foot.y)) > 0.0F);
        top = std::max({top, tri.a.y, tri.b.y, tri.c.y});
    }
    CHECK(top < 5.0F);
    CHECK(top > 4.5F);
}

TEST_CASE("canopy UVs stay in the plant's picture, and a flip keeps the sunny corner") {
    Plant palm = plant(PlantKind::Palm, {0.0F, 0.0F}, 7.0F, 2.0F);
    palm.picture = 1;
    const UvRect cell = canopyCell(PlantKind::Palm, 1);
    for (const bool flipped : {false, true}) {
        palm.flipped = flipped;
        const std::array plants{palm};
        const PlantMeshes meshes = buildPlantMeshes(plants);
        for (std::size_t i = 0; i < meshes.canopies.positions.size(); ++i) {
            const Vec2 uv = meshes.canopies.uvs[i];
            CHECK(uv.x >= cell.min.x);
            CHECK(uv.x <= cell.max.x);
            CHECK(uv.y >= cell.min.y);
            CHECK(uv.y <= cell.max.y);
            // The south-west corner shows the picture's bottom-left corner,
            // flipped or not: the sunlit side stays toward the sun.
            const Vec2 g = groundOf(meshes.canopies.positions[i]);
            if (g.x < 0.0F && g.y < 0.0F) {
                CHECK(uv.x == doctest::Approx(cell.min.x));
                CHECK(uv.y == doctest::Approx(cell.max.y));
            }
            if (g.x > 0.0F && g.y < 0.0F) { // the south-east corner moves when flipped
                CHECK(uv.y == doctest::Approx(flipped ? cell.min.y : cell.max.y));
            }
        }
    }
}

TEST_CASE("a palm's trunk shadow uses a solid pixel of the silhouette") {
    const std::array palm{plant(PlantKind::Palm, {0.0F, 0.0F}, 8.0F, 2.5F)};
    const PlantMeshes meshes = buildPlantMeshes(palm);
    REQUIRE(meshes.shadows.uvs.size() == 12);
    const ImageRgba white = canopySilhouette(makeCanopyAtlas(1U));
    for (std::size_t i = 6; i < 12; ++i) { // the second quad is the trunk's
        const Vec2 uv = meshes.shadows.uvs[i];
        CHECK(white
                  .at(static_cast<int>(uv.x * static_cast<float>(white.width())),
                      static_cast<int>(uv.y * static_cast<float>(white.height())))
                  .a == 255);
    }
}

TEST_CASE("plant tiles split plants by place and hold all their triangles") {
    const std::vector<Plant> plants{plant(PlantKind::Tree, {10.0F, 10.0F}, 5.0F, 2.0F),
                                    plant(PlantKind::Bush, {300.0F, 10.0F}, 1.0F, 1.0F),
                                    plant(PlantKind::Palm, {10.0F, 300.0F}, 8.0F, 2.5F),
                                    plant(PlantKind::Tree, {20.0F, 20.0F}, 6.0F, 2.0F),
                                    plant(PlantKind::Tree, {std::nanf(""), 0.0F}, 5.0F, 2.0F)};
    const std::vector<PlantTile> tiles = buildPlantTiles(plants);
    REQUIRE(tiles.size() == 3);
    // South to north, then west to east.
    CHECK(tiles[0].bounds.min.x < 100.0F);
    CHECK(tiles[0].bounds.min.y < 100.0F);
    CHECK(tiles[1].bounds.min.x > 200.0F);
    CHECK(tiles[2].bounds.min.y > 200.0F);

    const PlantMeshes all = buildPlantMeshes(std::span(plants).first(4));
    std::size_t canopies = 0;
    std::size_t shadows = 0;
    for (const PlantTile& tile : tiles) {
        canopies += tile.meshes.canopies.triangleCount();
        shadows += tile.meshes.shadows.triangleCount();
        for (const MeshData* mesh : {&tile.meshes.canopies, &tile.meshes.shadows}) {
            for (const Vec3 v : mesh->positions) {
                const Vec2 g = groundOf(v);
                CHECK(overlaps(tile.bounds, {g, g}));
            }
        }
    }
    CHECK(canopies == all.canopies.triangleCount());
    CHECK(shadows == all.shadows.triangleCount());
}

TEST_CASE("a high camera draws the far plant tiles, a low one the near tiles") {
    CHECK_FALSE(useFarPlantTiles(70.0F)); // the 70 m reference view
    CHECK_FALSE(useFarPlantTiles(kFarPlantHeight));
    CHECK(useFarPlantTiles(kFarPlantHeight + 1.0F));
    CHECK(useFarPlantTiles(1500.0F)); // the farthest zoom
    // Far tiles are bigger, so they hold the same canopies in fewer tiles.
    const std::vector<Plant> plants{plant(PlantKind::Tree, {10.0F, 10.0F}, 5.0F, 2.0F),
                                    plant(PlantKind::Bush, {300.0F, 10.0F}, 1.0F, 1.0F),
                                    plant(PlantKind::Palm, {2000.0F, 300.0F}, 8.0F, 2.5F)};
    const auto canopyTriangles = [](const std::vector<PlantTile>& tiles) {
        std::size_t count = 0;
        for (const PlantTile& tile : tiles) {
            count += tile.meshes.canopies.triangleCount();
        }
        return count;
    };
    const std::vector<PlantTile> near = buildPlantTiles(plants, kPlantTileSize);
    const std::vector<PlantTile> far = buildPlantTiles(plants, kFarPlantTileSize);
    CHECK(near.size() == 3);
    CHECK(far.size() == 2);
    CHECK(canopyTriangles(far) == canopyTriangles(near));
}

TEST_CASE("ground boxes overlap when they share area or touch") {
    const GroundBox a{{0.0F, 0.0F}, {10.0F, 10.0F}};
    CHECK(overlaps(a, {{5.0F, 5.0F}, {20.0F, 20.0F}}));
    CHECK(overlaps(a, {{10.0F, 0.0F}, {20.0F, 10.0F}})); // touching edges
    CHECK_FALSE(overlaps(a, {{10.5F, 0.0F}, {20.0F, 10.0F}}));
    CHECK_FALSE(overlaps(a, {{0.0F, -9.0F}, {10.0F, -0.5F}}));
}

// A timing check for the real city. It is skipped by default, because it
// reads a big file and its time depends on the machine. A release build
// places Rosh HaAyin's plants in about 0.12 s, a debug build in about 1.3 s.
// Run it with:
//   haganav_tests --no-skip --test-case="*whole city*"
TEST_CASE("time plant placement for the whole city" * doctest::skip()) {
    const MapLoadResult loaded = loadCityMap(std::filesystem::path(HAGANAV_TEST_DATA_DIR) / ".." /
                                             ".." / "data" / "rosh-haayin.json");
    REQUIRE(loaded.map);
    const auto start = std::chrono::steady_clock::now();
    const std::vector<Plant> plants = placePlants(*loaded.map, 1U);
    const auto placed = std::chrono::steady_clock::now();
    const std::vector<PlantTile> tiles = buildPlantTiles(plants);
    const auto built = std::chrono::steady_clock::now();
    const auto ms = [](auto from, auto to) {
        return std::chrono::duration<double, std::milli>(to - from).count();
    };
    MESSAGE(plants.size() << " plants placed in " << ms(start, placed) << " ms, " << tiles.size()
                          << " tiles built in " << ms(placed, built) << " ms");
}
