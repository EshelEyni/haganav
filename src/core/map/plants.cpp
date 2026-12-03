#include "core/map/plants.hpp"

#include "core/art/canopy_textures.hpp"
#include "core/art/mulberry32.hpp"
#include "core/map/street_details.hpp"
#include "core/map/street_index.hpp"
#include "core/map/sun_shadow.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <ranges>
#include <span>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();

// The widest canopy any plant gets. Search distances use it.
constexpr float kMaxCanopyRadius = 2.8F;
// A canopy may reach this far over a roof. A tree beside a house often does.
constexpr float kRoofOverhang = 1.0F;
// Grid cells of the search index, in meters. Big enough that a road or a
// house sits in only a few cells, small enough that a cell lists few items.
constexpr float kIndexCellSize = 40.0F;
// Caps that keep a broken map (say, with points 10,000 km apart) from
// making a huge grid. Rosh HaAyin needs about 260 cells and 1,600 spots
// across.
constexpr int kMaxCellsPerSide = 1024;
constexpr int kMaxSpotsPerSide = 16384;

// How much of each kind of ground gets a plant: the chance that one spot
// grows one.
constexpr float kGardenDensity = 0.33F;
constexpr float kIndustrialDensity = 0.1F;
constexpr float kParkDensity = 0.4F;
constexpr float kGrassDensity = 0.2F;
constexpr float kForestDensity = 0.6F;
constexpr float kMaxDensity =
    std::max({kGardenDensity, kIndustrialDensity, kParkDensity, kGrassDensity, kForestDensity});

// The trunk color: the palm trunk top from docs/art-direction.md.
constexpr Rgba kTrunk{0x5a, 0x4a, 0x32, 255};
// The margin past the road's edge when it has no sidewalk, in meters.
constexpr float kNoSidewalkMargin = 0.6F; // roads for cars
constexpr float kPathMargin = 0.3F;       // paths, tracks and footways
// A trunk side turned fully away from the sun is this much darker, like walls.
constexpr float kMaxSunDarkening = 0.28F;

struct Box {
    Vec2 min{kInf, kInf};
    Vec2 max{-kInf, -kInf};

    void add(Vec2 p) {
        min = {std::min(min.x, p.x), std::min(min.y, p.y)};
        max = {std::max(max.x, p.x), std::max(max.y, p.y)};
    }
    void add(const Box& other) {
        // An empty box has min = +inf and max = -inf. Adding those two corners
        // would make this box endless. So an empty box adds nothing.
        if (other.isEmpty()) {
            return;
        }
        add(other.min);
        add(other.max);
    }
    [[nodiscard]] Box grown(float margin) const {
        return {{min.x - margin, min.y - margin}, {max.x + margin, max.y + margin}};
    }
    [[nodiscard]] bool contains(Vec2 p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y;
    }
    // A box with no points is inside out: its min is above its max.
    [[nodiscard]] bool isEmpty() const { return min.x > max.x || min.y > max.y; }
};

Box boxOf(std::span<const Vec2> points) {
    Box box;
    for (const Vec2 p : points) {
        box.add(p);
    }
    return box;
}

// Whether p is inside a polygon. A ray from p to the east crosses the
// polygon's edges an odd number of times exactly when p is inside. This
// works for either winding.
bool insidePolygon(std::span<const Vec2> ring, Vec2 p) {
    bool inside = false;
    std::size_t j = ring.size() - 1; // the point before i, around the ring
    for (std::size_t i = 0; i < ring.size(); j = i, ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[j];
        if ((a.y > p.y) != (b.y > p.y)) {
            const float crossX = a.x + ((p.y - a.y) / (b.y - a.y) * (b.x - a.x));
            if (p.x < crossX) {
                inside = !inside;
            }
        }
    }
    return inside;
}

// The shortest distance from p to the outline of a ring.
float distanceToRing(std::span<const Vec2> ring, Vec2 p) {
    float best = kInf;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        best = std::min(best, distanceToSegment(p, ring[i], ring[(i + 1) % ring.size()]));
    }
    return best;
}

// One piece of a road's center line.
struct RoadPiece {
    Vec2 a;
    Vec2 b;
    float halfWidth = 0.0F; // the road surface ends this far from the line
    float clearance = 0.0F; // the sidewalk ends this far from the line
    bool drivable = false;  // canopies keep off drivable roads (rule 5, readable first)
};

// What one grid cell lists: the items whose search area touches the cell.
// The numbers index into the planter's road pieces, map.buildings and
// map.landuse.
struct IndexCell {
    std::vector<std::uint32_t> roads;
    std::vector<std::uint32_t> buildings;
    std::vector<std::uint32_t> areas;
};

// A uniform grid over the planted part of the city. Each item goes into
// every cell that its box, grown by its search distance, touches. So a spot
// only needs the items listed in its own cell.
class GridIndex {
public:
    explicit GridIndex(const Box& bounds) : origin_(bounds.min) {
        const float width = bounds.max.x - bounds.min.x;
        const float height = bounds.max.y - bounds.min.y;
        cellSize_ = std::max({kIndexCellSize, width / kMaxCellsPerSide, height / kMaxCellsPerSide});
        columns_ = static_cast<int>(width / cellSize_) + 1;
        rows_ = static_cast<int>(height / cellSize_) + 1;
        cells_.resize(static_cast<std::size_t>(columns_) * static_cast<std::size_t>(rows_));
    }

    // Calls add(cell) for every cell that `box` touches.
    template <class Add>
    void forCells(const Box& box, Add add) {
        const int column0 = column(box.min.x);
        const int column1 = column(box.max.x);
        const int row0 = row(box.min.y);
        const int row1 = row(box.max.y);
        for (int r = row0; r <= row1; ++r) {
            for (int c = column0; c <= column1; ++c) {
                add(cells_[index(c, r)]);
            }
        }
    }

    // The cell that holds p, or null outside the grid.
    [[nodiscard]] const IndexCell* cellAt(Vec2 p) const {
        const float x = (p.x - origin_.x) / cellSize_;
        const float y = (p.y - origin_.y) / cellSize_;
        // Every compare with NaN is false, so a NaN spot is not inside.
        const bool inside = x >= 0.0F && y >= 0.0F && x < static_cast<float>(columns_) &&
                            y < static_cast<float>(rows_);
        if (!inside) {
            return nullptr;
        }
        return &cells_[index(static_cast<int>(x), static_cast<int>(y))];
    }

private:
    // A coordinate's column or row, clamped to the grid. Casting a float
    // that is too big to int is undefined behavior, so clamp first.
    [[nodiscard]] static int clampedCell(float cell, int count) {
        if (!(cell > 0.0F)) { // also true for NaN: every compare with NaN is false
            return 0;
        }
        return static_cast<int>(std::min(cell, static_cast<float>(count - 1)));
    }
    [[nodiscard]] int column(float x) const {
        return clampedCell((x - origin_.x) / cellSize_, columns_);
    }
    [[nodiscard]] int row(float y) const { return clampedCell((y - origin_.y) / cellSize_, rows_); }
    [[nodiscard]] std::size_t index(int c, int r) const {
        return (static_cast<std::size_t>(r) * static_cast<std::size_t>(columns_)) +
               static_cast<std::size_t>(c);
    }

    Vec2 origin_;
    float cellSize_ = kIndexCellSize;
    int columns_ = 0;
    int rows_ = 0;
    std::vector<IndexCell> cells_;
};

// The kinds of planted ground.
enum class Zone : std::uint8_t { None, Garden, Park, Forest };

// What the land use and the buildings around a spot make of it.
struct Ground {
    Zone zone = Zone::None;
    float density = 0.0F;
};

Ground groundAt(std::optional<LandUseKind> area, bool nearBuilding) {
    if (area) {
        switch (*area) {
        case LandUseKind::Water:
        case LandUseKind::Farmland:
            return {}; // no trees in the water or in the middle of a field
        case LandUseKind::Forest:
            return {Zone::Forest, kForestDensity};
        case LandUseKind::Park:
            return {Zone::Park, kParkDensity};
        case LandUseKind::Grass:
            return nearBuilding ? Ground{Zone::Garden, kGardenDensity}
                                : Ground{Zone::Park, kGrassDensity};
        case LandUseKind::Industrial:
            return nearBuilding ? Ground{Zone::Garden, kIndustrialDensity} : Ground{};
        case LandUseKind::Residential:
        case LandUseKind::Commercial:
            break;
        }
    }
    return nearBuilding ? Ground{Zone::Garden, kGardenDensity} : Ground{};
}

// Picks a kind from a number in [0, 1). Palms like street edges. Gardens
// get bushes and bougainvillea. Parks and forests are mostly trees.
PlantKind pickKind(Zone zone, bool byStreet, float pick) {
    if (byStreet && zone != Zone::Forest && pick < 0.45F) {
        return PlantKind::Palm;
    }
    switch (zone) {
    case Zone::Forest:
        return pick < 0.85F ? PlantKind::Tree : PlantKind::Bush;
    case Zone::Park:
        return pick < 0.65F ? PlantKind::Tree : PlantKind::Bush;
    case Zone::Garden:
    case Zone::None:
        break;
    }
    if (pick < 0.6F) {
        return PlantKind::Tree;
    }
    return pick < 0.8F ? PlantKind::Bush : PlantKind::Bougainvillea;
}

// Size ranges of each kind, in meters.
struct KindSize {
    float minHeight = 0.0F;
    float maxHeight = 0.0F;
    float minRadius = 0.0F;
    float maxRadius = 0.0F;
    float smallestRadius = 0.0F; // a spot with less room than this grows nothing
};

KindSize sizeOf(PlantKind kind) {
    switch (kind) {
    case PlantKind::Tree:
        return {4.0F, 7.0F, 1.7F, 2.6F, 1.2F};
    case PlantKind::Palm:
        return {6.0F, 9.0F, 2.2F, kMaxCanopyRadius, 1.6F};
    case PlantKind::Bush:
        return {0.8F, 1.4F, 0.8F, 1.3F, 0.6F};
    case PlantKind::Bougainvillea:
        return {1.2F, 2.2F, 0.9F, 1.4F, 0.7F};
    }
    return {};
}

bool hasTrunk(PlantKind kind) {
    return kind == PlantKind::Tree || kind == PlantKind::Palm;
}

float trunkWidth(PlantKind kind) {
    return kind == PlantKind::Palm ? 0.4F : 0.35F;
}

// A seed for one spot, from the city seed and the spot's grid cell. Each
// multiply-and-shift mixes the bits, so neighbor spots get unrelated numbers.
std::uint32_t spotSeed(std::uint32_t seed, int column, int row) {
    std::uint32_t h = seed ^ 0x9E3779B9U;
    h = (h ^ static_cast<std::uint32_t>(column)) * 0x85EBCA6BU;
    h = (h ^ (h >> 13U) ^ static_cast<std::uint32_t>(row)) * 0xC2B2AE35U;
    return h ^ (h >> 16U);
}

// Everything placePlants needs to judge one spot.
class Planter {
public:
    // `area` is plantedArea(map). It must not be empty.
    Planter(const CityMap& map, const Box& area)
        : buildings_(map.buildings), landuse_(map.landuse), index_(area) {
        for (const Road& road : map.roads) {
            const float clearance = roadClearance(road);
            const float halfWidth = road.width / 2.0F;
            // A piece matters as far out as the palm band, or as far as a
            // canopy that it might have to shrink.
            const float reach =
                std::max(clearance + kStreetEdgeBand, halfWidth + kRoadEdgeGap + kMaxCanopyRadius);
            for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
                const auto item = static_cast<std::uint32_t>(roads_.size());
                roads_.push_back(
                    {road.points[i], road.points[i + 1], halfWidth, clearance, road.drivable});
                const std::array ends{road.points[i], road.points[i + 1]};
                index_.forCells(boxOf(ends).grown(reach),
                                [item](IndexCell& cell) { cell.roads.push_back(item); });
            }
        }
        buildingBoxes_.reserve(map.buildings.size());
        for (std::size_t i = 0; i < map.buildings.size(); ++i) {
            buildingBoxes_.push_back(boxOf(map.buildings[i].footprint));
            const auto item = static_cast<std::uint32_t>(i);
            index_.forCells(buildingBoxes_.back().grown(kGardenReach),
                            [item](IndexCell& cell) { cell.buildings.push_back(item); });
        }
        areaBoxes_.reserve(map.landuse.size());
        for (std::size_t i = 0; i < map.landuse.size(); ++i) {
            areaBoxes_.push_back(boxOf(map.landuse[i].polygon));
            const auto item = static_cast<std::uint32_t>(i);
            index_.forCells(areaBoxes_.back(),
                            [item](IndexCell& cell) { cell.areas.push_back(item); });
        }
    }

    // The box where plants may grow: around buildings, and over parks,
    // grass and forests.
    static Box plantedArea(const CityMap& map) {
        Box box;
        for (const MapBuilding& building : map.buildings) {
            box.add(boxOf(building.footprint).grown(kGardenReach));
        }
        for (const LandUse& area : map.landuse) {
            if (area.kind == LandUseKind::Park || area.kind == LandUseKind::Grass ||
                area.kind == LandUseKind::Forest) {
                box.add(boxOf(area.polygon));
            }
        }
        return box;
    }

    // The plant that grows at one spot, if any.
    [[nodiscard]] std::optional<Plant> trySpot(int column, int row, std::uint32_t seed) const {
        // Draw every random number first, always in this order. Then a
        // spot's numbers never depend on which checks it passes.
        Mulberry32 rng(spotSeed(seed, column, row));
        const float jitterX = rng.range(-kPlantJitter, kPlantJitter);
        const float jitterY = rng.range(-kPlantJitter, kPlantJitter);
        const float chance = rng.nextFloat();
        const float pick = rng.nextFloat();
        const float heightT = rng.nextFloat();
        const float radiusT = rng.nextFloat();
        const auto picture = static_cast<std::uint8_t>(rng.below(kCanopyPictures));
        const bool flipped = rng.nextFloat() < 0.5F;
        const float shade = rng.range(0.85F, 1.0F);

        const Vec2 p{(static_cast<float>(column) * kPlantSpacing) + jitterX,
                     (static_cast<float>(row) * kPlantSpacing) + jitterY};
        if (chance >= kMaxDensity) {
            return std::nullopt; // no ground grows a plant here: skip the lookups
        }
        const IndexCell* cell = index_.cellAt(p);
        if (cell == nullptr) {
            return std::nullopt;
        }
        const Ground ground = groundAt(landUseAt(*cell, p), nearBuilding(*cell, p));
        if (chance >= ground.density) {
            return std::nullopt;
        }

        // Roads: keep the trunk off the sidewalk, and the canopy off the road.
        float sidewalkGap = kInf;
        float roadEdgeGap = kInf;
        for (const std::uint32_t item : cell->roads) {
            const RoadPiece& piece = roads_[item];
            const float distance = distanceToSegment(p, piece.a, piece.b);
            sidewalkGap = std::min(sidewalkGap, distance - piece.clearance);
            if (piece.drivable) {
                roadEdgeGap = std::min(roadEdgeGap, distance - piece.halfWidth);
            }
        }
        if (sidewalkGap < kSidewalkGap) {
            return std::nullopt;
        }

        // Buildings: never inside one, and never right against a wall.
        float wallGap = kInf;
        for (const std::uint32_t item : cell->buildings) {
            if (!buildingBoxes_[item].grown(kMaxCanopyRadius).contains(p)) {
                continue; // too far away to matter
            }
            const std::vector<Vec2>& footprint = buildings_[item].footprint;
            if (footprint.size() >= 3 && insidePolygon(footprint, p)) {
                return std::nullopt;
            }
            wallGap = std::min(wallGap, distanceToRing(footprint, p));
        }
        if (wallGap < kWallGap) {
            return std::nullopt;
        }

        const PlantKind kind = pickKind(ground.zone, sidewalkGap < kStreetEdgeBand, pick);
        const KindSize size = sizeOf(kind);
        const float room = std::min(roadEdgeGap - kRoadEdgeGap, wallGap + kRoofOverhang);
        const float radius = std::min(lerp(size.minRadius, size.maxRadius, radiusT), room);
        if (radius < size.smallestRadius) {
            return std::nullopt; // not enough room here
        }
        const float height = lerp(size.minHeight, size.maxHeight, heightT);
        return Plant{kind, p, height, radius, picture, flipped, shade};
    }

private:
    // The land use under p: the last area in the file that holds it. That is
    // the one drawn on top (see landUseDrawSteps). A cell lists its areas in
    // file order, so the search runs backward and stops at the first hit.
    [[nodiscard]] std::optional<LandUseKind> landUseAt(const IndexCell& cell, Vec2 p) const {
        for (const std::uint32_t item : std::views::reverse(cell.areas)) {
            const std::vector<Vec2>& polygon = landuse_[item].polygon;
            if (areaBoxes_[item].contains(p) && polygon.size() >= 3 && insidePolygon(polygon, p)) {
                return landuse_[item].kind;
            }
        }
        return std::nullopt;
    }

    [[nodiscard]] bool nearBuilding(const IndexCell& cell, Vec2 p) const {
        return std::ranges::any_of(cell.buildings, [&](std::uint32_t item) {
            return buildingBoxes_[item].grown(kGardenReach).contains(p);
        });
    }

    // Spans only point at the map's arrays. The map must outlive the planter.
    std::span<const MapBuilding> buildings_;
    std::span<const LandUse> landuse_;
    GridIndex index_;
    std::vector<RoadPiece> roads_;
    std::vector<Box> buildingBoxes_;
    std::vector<Box> areaBoxes_;
};

// Brightness of a trunk side that faces `facing` on the ground. 1 toward
// the sun, 1 - kMaxSunDarkening away from it. (city_mesh.cpp shades walls
// the same way.)
float sunShade(Vec2 facing) {
    const Vec2 towardSun{-kShadowPerMeter.x, -kShadowPerMeter.y};
    const float length = std::hypot(facing.x, facing.y) * std::hypot(towardSun.x, towardSun.y);
    if (length <= 0.0F) {
        return 1.0F;
    }
    const float cosine = ((facing.x * towardSun.x) + (facing.y * towardSun.y)) / length;
    return 1.0F - (kMaxSunDarkening * (1.0F - cosine) / 2.0F);
}

Rgba scaled(Rgba c, float factor) {
    const auto channel = [factor](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::clamp(static_cast<float>(v) * factor, 0.0F, 255.0F));
    };
    return {channel(c.r), channel(c.g), channel(c.b), c.a};
}

// Adds a quad as two triangles. The corners go counter-clockwise, seen from
// the side the quad faces.
void addQuad(MeshData& mesh, const std::array<Vec3, 4>& corners, const std::array<Vec2, 4>& uvs,
             Rgba color) {
    constexpr std::array<std::size_t, 6> kOrder{0, 1, 2, 0, 2, 3};
    for (const std::size_t i : kOrder) {
        mesh.positions.push_back(corners.at(i));
        mesh.uvs.push_back(uvs.at(i));
        mesh.colors.push_back(color);
    }
}

// The canopy picture's UVs at the quad corners south-west, south-east,
// north-east and north-west. Flipped mirrors the picture across its
// south-west to north-east line. The sunlit side stays toward the sun.
std::array<Vec2, 4> canopyUvs(const Plant& plant) {
    const UvRect cell = canopyCell(plant.kind, plant.picture);
    const Vec2 nw = cell.min;
    const Vec2 ne{cell.max.x, cell.min.y};
    const Vec2 se = cell.max;
    const Vec2 sw{cell.min.x, cell.max.y};
    if (plant.flipped) {
        return {sw, nw, ne, se};
    }
    return {sw, se, ne, nw};
}

// The four corners of a plant's canopy quad on the ground: south-west,
// south-east, north-east, north-west. That is counter-clockwise from above.
std::array<Vec2, 4> canopyCorners(Vec2 center, float radius) {
    const float half = radius / kCanopyFill; // the picture has a clear margin
    return {Vec2{center.x - half, center.y - half}, Vec2{center.x + half, center.y - half},
            Vec2{center.x + half, center.y + half}, Vec2{center.x - half, center.y + half}};
}

// A trunk: three upright sides, from the ground to just under the canopy.
void addTrunk(MeshData& mesh, const Plant& plant) {
    const float half = trunkWidth(plant.kind) / 2.0F;
    const float top = plant.height - 0.1F;
    std::array<Vec2, 3> ring{};
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const float angle = (static_cast<float>(i) * 2.0F * std::numbers::pi_v<float> / 3.0F) +
                            (std::numbers::pi_v<float> / 2.0F);
        ring.at(i) = {plant.position.x + (half * std::cos(angle)),
                      plant.position.y + (half * std::sin(angle))};
    }
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring.at(i);
        const Vec2 c = ring.at((i + 1) % ring.size());
        // The ring is counter-clockwise, so its outside is right of a -> c.
        const Rgba color = scaled(kTrunk, sunShade({c.y - a.y, a.x - c.x}));
        addQuad(mesh,
                {groundToRender(a, 0.0F), groundToRender(c, 0.0F), groundToRender(c, top),
                 groundToRender(a, top)},
                {}, color);
    }
}

// The UV of a solid pixel in the silhouette: the middle of the first tree
// picture. Every corner of a trunk shadow uses it, so the shadow is solid.
Vec2 solidUv() {
    const UvRect cell = canopyCell(PlantKind::Tree, 0);
    return lerp(cell.min, cell.max, 0.5F);
}

// The shadow of a flat canopy `height` meters up: its own outline, moved
// by the sun.
void addCanopyShadow(MeshData& mesh, const Plant& plant, float height, float radius) {
    const Vec2 offset = shadowPoint({}, height);
    std::array<Vec3, 4> corners{};
    const std::array<Vec2, 4> ground = canopyCorners(plant.position, radius);
    for (std::size_t i = 0; i < corners.size(); ++i) {
        corners.at(i) =
            groundToRender({ground.at(i).x + offset.x, ground.at(i).y + offset.y}, 0.0F);
    }
    addQuad(mesh, corners, canopyUvs(plant), kShadowCoverage);
}

void addShadows(MeshData& mesh, const Plant& plant) {
    addCanopyShadow(mesh, plant, plant.height, plant.radius);
    if (plant.kind == PlantKind::Tree) {
        // A tree's crown is a ball of leaves, not a flat disc. A second, lower
        // outline fills its shadow in, from the trunk out to the top's
        // shadow. It also hides the trunk's shadow, so a tree needs none.
        addCanopyShadow(mesh, plant, plant.height * 0.55F, plant.radius * 0.9F);
        return;
    }
    if (plant.kind != PlantKind::Palm || plant.height <= 0.0F) {
        return; // bushes have no trunk
    }
    // A palm's bare trunk casts a thin band from its foot along the sun's
    // direction, out to the crown's shadow.
    const Vec2 foot = plant.position;
    const Vec2 tip = shadowPoint(foot, plant.height);
    const float length = std::hypot(tip.x - foot.x, tip.y - foot.y);
    const float half = trunkWidth(plant.kind) / 2.0F;
    // Left of the direction foot -> tip, so the corners go counter-clockwise.
    const Vec2 side{-(tip.y - foot.y) / length * half, (tip.x - foot.x) / length * half};
    const Vec2 uv = solidUv();
    addQuad(mesh,
            {groundToRender({foot.x - side.x, foot.y - side.y}, 0.0F),
             groundToRender({tip.x - side.x, tip.y - side.y}, 0.0F),
             groundToRender({tip.x + side.x, tip.y + side.y}, 0.0F),
             groundToRender({foot.x + side.x, foot.y + side.y}, 0.0F)},
            {uv, uv, uv, uv}, kShadowCoverage);
}

// The ground box that holds a plant's canopy, wherever it leans, and its
// shadow.
GroundBox reachOf(const Plant& plant) {
    const float half = plant.radius / kCanopyFill;
    const Vec2 tip = shadowPoint(plant.position, plant.height);
    const Vec2 low{std::min(plant.position.x, tip.x), std::min(plant.position.y, tip.y)};
    const Vec2 high{std::max(plant.position.x, tip.x), std::max(plant.position.y, tip.y)};
    return {{low.x - half, low.y - half}, {high.x + half, high.y + half}};
}

} // namespace

float roadClearance(const Road& road) {
    // streetStyle() decides how wide the drawn sidewalks are. Using it here
    // keeps one table of widths, so a plant can never stand on a sidewalk.
    const float sidewalk = streetStyle(road).sidewalk;
    // Roads with no sidewalk still keep a small margin: a little more for
    // cars (service roads, shared streets, highways) than for paths.
    const float margin = road.drivable ? kNoSidewalkMargin : kPathMargin;
    return (road.width / 2.0F) + std::max(sidewalk, margin);
}

std::vector<Plant> placePlants(const CityMap& map, std::uint32_t seed) {
    std::vector<Plant> plants;
    const Box area = Planter::plantedArea(map);
    if (area.isEmpty() || !isFinite(area.min) || !isFinite(area.max)) {
        return plants;
    }
    // Spots sit on a fixed world grid (column * kPlantSpacing), not on one
    // that starts at the map's corner. So a spot's seed and place do not
    // change when the map grows a little.
    const auto first = [](float value) {
        return static_cast<int>(std::clamp(std::floor(value / kPlantSpacing), -1e8F, 1e8F));
    };
    const int column0 = first(area.min.x);
    const int row0 = first(area.min.y);
    const int columns = std::min(first(area.max.x) - column0 + 2, kMaxSpotsPerSide);
    const int rows = std::min(first(area.max.y) - row0 + 2, kMaxSpotsPerSide);

    const Planter planter(map, area);
    for (int row = row0; row < row0 + rows; ++row) {
        for (int column = column0; column < column0 + columns; ++column) {
            if (const std::optional<Plant> plant = planter.trySpot(column, row, seed)) {
                plants.push_back(*plant);
            }
        }
    }
    return plants;
}

PlantMeshes buildPlantMeshes(std::span<const Plant> plants) {
    PlantMeshes meshes;
    // Canopies go lowest first. They are drawn without writing depth, so a
    // canopy only covers the ones before it. Straight down, a higher canopy
    // is always nearer the camera, so it must come later.
    std::vector<std::size_t> order(plants.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::ranges::stable_sort(order, {}, [&](std::size_t i) { return plants[i].height; });

    for (const std::size_t i : order) {
        const Plant& plant = plants[i];
        const auto level = static_cast<std::uint8_t>(std::clamp(plant.shade, 0.0F, 1.0F) * 255.0F);
        std::array<Vec3, 4> corners{};
        const std::array<Vec2, 4> ground = canopyCorners(plant.position, plant.radius);
        for (std::size_t c = 0; c < corners.size(); ++c) {
            corners.at(c) = groundToRender(ground.at(c), plant.height);
        }
        addQuad(meshes.canopies, corners, canopyUvs(plant), {level, level, level, 255});
    }
    for (const Plant& plant : plants) {
        if (hasTrunk(plant.kind)) {
            addTrunk(meshes.trunks, plant);
        }
        addShadows(meshes.shadows, plant);
    }
    return meshes;
}

std::vector<PlantTile> buildPlantTiles(std::span<const Plant> plants, float tileSize) {
    // The negated test also catches NaN.
    const float size = (tileSize > 0.0F) ? tileSize : kPlantTileSize;
    const auto tileOf = [size](float v) {
        return static_cast<int>(std::clamp(std::floor(v / size), -1e8F, 1e8F));
    };
    // std::map keeps its keys sorted, so the tiles always come out in the
    // same order: south to north, then west to east.
    std::map<std::pair<int, int>, std::vector<Plant>> groups;
    for (const Plant& plant : plants) {
        if (isFinite(plant.position)) {
            groups[{tileOf(plant.position.y), tileOf(plant.position.x)}].push_back(plant);
        }
    }
    std::vector<PlantTile> tiles;
    tiles.reserve(groups.size());
    for (const auto& [key, group] : groups) {
        GroundBox bounds = reachOf(group.front());
        for (const Plant& plant : group) {
            const GroundBox reach = reachOf(plant);
            bounds.min = {std::min(bounds.min.x, reach.min.x), std::min(bounds.min.y, reach.min.y)};
            bounds.max = {std::max(bounds.max.x, reach.max.x), std::max(bounds.max.y, reach.max.y)};
        }
        tiles.push_back({bounds, buildPlantMeshes(group)});
    }
    return tiles;
}

} // namespace haganav::core
