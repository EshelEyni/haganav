#include "core/map/walls_and_lamps.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/building_shape.hpp"
#include "core/map/prop_geometry.hpp"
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
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();

// Which buildings are houses, by size: a footprint area in square meters,
// and the height of the walls in meters.
constexpr float kHouseMinArea = 30.0F;  // smaller: a shed or a garage
constexpr float kHouseMaxArea = 300.0F; // bigger: a block of flats, a shop or a hall
constexpr float kHouseMaxWall = 9.0F;   // taller: a block of flats

// Grid cells of the search index, in meters, as for plants.
constexpr float kIndexCellSize = 40.0F;
constexpr float kHalfWall = kWallThickness / 2.0F;
constexpr float kYardStep = 0.25F; // a blocked side moves in by this much at a time
constexpr float kWallPiece = 1.0F; // walls are checked in pieces about this long
constexpr float kMinRun = 0.4F;    // shorter bits of wall are left out
// A stretch of side this close to a neighbor's wall is left to it, if the
// two run within 30 degrees of each other (the cosine of the angle is
// above kShareCos). A wall that meets the side at a steeper angle, at a
// corner or a T, leaves it alone.
constexpr float kShareDistance = 0.8F;
constexpr float kShareCos = 0.866F;
// A side moves onto a neighbor's wall (see snapMargins) that runs within
// about 10 degrees of it, beside it for at least kMinSnapOverlap. A short
// bit of wall is not worth moving a whole side.
constexpr float kSnapCos = 0.985F;
constexpr float kMinSnapOverlap = 1.0F;
// How far to look for a street when none is close to a plot. A gate should
// open toward a street with cars, so a path counts as this much farther.
constexpr float kGateSearch = 25.0F;
constexpr float kPathPenalty = 100.0F;

// Lamp parts, in meters.
constexpr float kArmWidth = 0.12F;
constexpr float kHeadLength = 1.0F; // along the arm
constexpr float kHeadWidth = 0.45F;
constexpr float kGlassLength = 0.6F;
constexpr float kGlassWidth = 0.24F;
constexpr float kLampBuildingGap = 0.3F; // from the pole to the nearest building

// The street lamp colors from docs/art-direction.md.
constexpr Rgba kPole{0x6b, 0x70, 0x79, 255};
constexpr Rgba kLampHead{0x2b, 0x2e, 0x36, 255};
constexpr Rgba kLampGlass{0xcf, 0xc9, 0xb4, 255};

// Small vector math. These operators live in this file only. They let the
// geometry below read like the math it does: `a + dir * t`.
Vec2 operator+(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.y + b.y};
}
Vec2 operator-(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}
Vec2 operator*(Vec2 a, float k) {
    return {a.x * k, a.y * k};
}
float dot(Vec2 a, Vec2 b) {
    return (a.x * b.x) + (a.y * b.y);
}
float length(Vec2 a) {
    return std::hypot(a.x, a.y);
}
// The direction a quarter turn counter-clockwise from `a`: to its left.
Vec2 leftOf(Vec2 a) {
    return {-a.y, a.x};
}

// Whether the lines along d and e are nearly parallel: the cosine of the
// angle between them, either way round, is at least `minCos`. dot(d, e) is
// |d| |e| cos(angle), so this needs no division. A zero vector is parallel
// to nothing.
bool nearlyParallel(Vec2 d, Vec2 e, float minCos) {
    const float lengths = length(d) * length(e);
    return lengths > 0.0F && std::abs(dot(d, e)) >= minCos * lengths;
}

// A stretch of a plot's side: from and to, in meters along the side.
using Stretch = std::pair<float, float>;

// Adds the parts of [t0, t1] that no cut touches. The cuts must be sorted
// by where they start. They may overlap.
void addUncut(float t0, float t1, std::span<const Stretch> cuts, std::vector<Stretch>& parts) {
    float from = t0;
    for (const auto& [c0, c1] : cuts) {
        if (c0 >= t1) {
            break; // this cut and all later ones start past the end
        }
        if (c0 > from) {
            parts.emplace_back(from, c0);
        }
        from = std::max(from, c1);
    }
    if (t1 > from) {
        parts.emplace_back(from, t1);
    }
}

// The area of a ring, in square meters, for either winding (the shoelace
// formula).
float ringArea(std::span<const Vec2> ring) {
    float twice = 0.0F;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % ring.size()];
        twice += (a.x * b.y) - (b.x * a.y);
    }
    return std::abs(twice) / 2.0F;
}

// A seed for one house, from the city seed and the house's OSM id. Each
// multiply-and-shift mixes the bits, so neighbors get unrelated numbers.
std::uint32_t houseSeed(std::uint32_t seed, std::int64_t osmId) {
    const auto id = static_cast<std::uint64_t>(osmId);
    std::uint32_t h = seed ^ 0x9E3779B9U;
    h = (h ^ static_cast<std::uint32_t>(id)) * 0x85EBCA6BU;
    h = (h ^ (h >> 13U) ^ static_cast<std::uint32_t>(id >> 32U)) * 0xC2B2AE35U;
    return h ^ (h >> 16U);
}

// One piece of a road's center line.
struct RoadPiece {
    Vec2 a;
    Vec2 b;
    float halfWidth = 0.0F; // the road surface ends this far from the line
    float clearance = 0.0F; // the sidewalk ends this far from the line
    bool drivable = false;
};

// What one grid cell lists: the numbers of the road pieces, buildings and
// walls near it.
struct ObstacleCell {
    std::vector<std::uint32_t> roads;
    std::vector<std::uint32_t> buildings;
    std::vector<std::uint32_t> walls;
};

// The items near one plot, each listed once.
struct Nearby {
    std::vector<std::uint32_t> roads;
    std::vector<std::uint32_t> buildings;
    std::vector<std::uint32_t> walls;
};

// Sorts a list and drops repeats. An item can sit in several cells of the
// grid, but a check should see it once.
void sortUnique(std::vector<std::uint32_t>& items) {
    std::ranges::sort(items);
    const auto repeats = std::ranges::unique(items);
    items.erase(repeats.begin(), repeats.end());
}

// The margins of a plot past its house's box, in meters, one per side.
using Margins = std::array<float, 4>;

// A house's box, seen as a plot. Its four sides go counter-clockwise from
// corner k to corner k + 1. Side 0 lies along the long axis on the -v side,
// side 1 crosses the +u end, side 2 lies on the +v side, side 3 crosses the
// -u end.
struct Plot {
    Vec2 center;
    Vec2 u; // unit vector along the house's long side
    Vec2 v; // unit vector to the left of u
    float halfLength = 0.0F;
    float halfWidth = 0.0F;

    [[nodiscard]] Vec2 corner(std::size_t k, const Margins& m) const {
        // The corner in plot coordinates: meters along u, then along v.
        const float uHigh = halfLength + m[1];
        const float uLow = -(halfLength + m[3]);
        const float vHigh = halfWidth + m[2];
        const float vLow = -(halfWidth + m[0]);
        const std::array<Vec2, 4> local{
            {{uLow, vLow}, {uHigh, vLow}, {uHigh, vHigh}, {uLow, vHigh}}};
        return center + (u * local.at(k).x) + (v * local.at(k).y);
    }
    // The direction side s faces, away from the house.
    [[nodiscard]] Vec2 outward(std::size_t s) const {
        return std::array<Vec2, 4>{v * -1.0F, u, v, u * -1.0F}.at(s);
    }
    // How far side s's line is from the center, before its margin.
    [[nodiscard]] float reach(std::size_t s) const { return s % 2 == 0 ? halfWidth : halfLength; }
    // Half the house's length along side s.
    [[nodiscard]] float span(std::size_t s) const { return s % 2 == 0 ? halfLength : halfWidth; }
    // A box around the plot with the given margins.
    [[nodiscard]] GrowingBox box(const Margins& m) const {
        GrowingBox b;
        for (std::size_t k = 0; k < 4; ++k) {
            b.add(corner(k, m));
        }
        return b;
    }
};

// The box over every road and building, with room around it. An empty or
// broken map has none.
std::optional<GrowingBox> cityArea(const CityMap& map) {
    GrowingBox area;
    for (const Road& road : map.roads) {
        area.add(boxOf(road.points));
    }
    for (const MapBuilding& building : map.buildings) {
        area.add(boxOf(building.footprint));
    }
    if (area.isEmpty() || !isFinite(area.min) || !isFinite(area.max)) {
        return std::nullopt;
    }
    return area.grown(kGateSearch + kMaxYard + kIndexCellSize);
}

// Everything the wall and lamp placement needs to judge a spot: the road
// pieces and buildings in a grid index, and the walls placed so far.
class Placer {
public:
    // `area` comes from cityArea(map). The map must outlive the placer.
    Placer(const CityMap& map, const GrowingBox& area)
        : buildings_(map.buildings), index_(area, kIndexCellSize) {
        for (const Road& road : map.roads) {
            const float clearance = roadClearance(road);
            // The farthest any check looks from a road: a wall's far face,
            // kWallRoadGap past the sidewalk.
            const float reach = clearance + kWallRoadGap + kWallThickness;
            for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
                const auto item = static_cast<std::uint32_t>(roads_.size());
                roads_.push_back({road.points[i], road.points[i + 1], road.width / 2.0F, clearance,
                                  road.drivable});
                const std::array ends{road.points[i], road.points[i + 1]};
                roadBoxes_.push_back(boxOf(ends).grown(reach));
                index_.forCells(roadBoxes_.back(),
                                [item](ObstacleCell& cell) { cell.roads.push_back(item); });
            }
        }
        for (std::size_t i = 0; i < map.buildings.size(); ++i) {
            const auto item = static_cast<std::uint32_t>(i);
            buildingBoxes_.push_back(
                boxOf(map.buildings[i].footprint).grown(kWallBuildingGap + kWallThickness));
            index_.forCells(buildingBoxes_.back(),
                            [item](ObstacleCell& cell) { cell.buildings.push_back(item); });
        }
    }

    // Builds the walls of one house's plot.
    void wallPlot(std::uint32_t house, std::uint32_t seed) {
        const MapBuilding& building = buildings_[house];
        const std::optional<OrientedBox> box = orientedBox(building.footprint);
        if (!box || !isFinite(box->center) || !isFinite(box->axis)) {
            return;
        }
        const Plot plot{box->center, box->axis, leftOf(box->axis), box->halfLength, box->halfWidth};
        const Margins widest{kMaxYard, kMaxYard, kMaxYard, kMaxYard};
        // Twice the widest yard: startMargins() looks that far for neighbors.
        const Nearby near = nearby(plot.box(widest).grown(kMaxYard));
        const Margins start = startMargins(plot, house, near);
        const Margins margins =
            snapMargins(plot, fitMargins(plot, start, house, near), house, near);
        const std::size_t gate = gateSide(plot, margins, near);

        // Draw the random numbers first, always in this order.
        Mulberry32 rng(houseSeed(seed, building.osmId));
        const float height = rng.range(kMinWallHeight, kMaxWallHeight);
        const auto stone = static_cast<std::uint8_t>(rng.below(kWallStones.size()));
        for (std::size_t s = 0; s < 4; ++s) {
            wallSide(plot, margins, s, s == gate, {house, height, stone}, near);
        }
    }

    // A lamp pair every kLampSpacing meters along one road.
    void lampRoad(const Road& road, std::vector<StreetLamp>& lamps) const {
        const float offset = (road.width / 2.0F) + kLampCurbOffset;
        // Pair n stands (n + 0.5) * kLampSpacing meters along the road. The
        // count is an integer on purpose. A float that grows by kLampSpacing
        // each time stops growing on a very long road: past about 5e8 m,
        // the sum rounds back to the same float, and the loop never ends.
        // An integer always grows by one.
        std::int64_t pair = 0;
        double walked = 0.0; // meters along the road to the start of piece i
        for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
            const Vec2 a = road.points[i];
            const Vec2 b = road.points[i + 1];
            const float pieceLength = length(b - a);
            if (!(pieceLength > 0.0F)) { // also skips NaN
                continue;
            }
            const Vec2 dir = (b - a) * (1.0F / pieceLength);
            const Vec2 left = leftOf(dir);
            for (; pair < kMaxLampPairs; ++pair) {
                const double at = (static_cast<double>(pair) + 0.5) * kLampSpacing;
                if (at > walked + pieceLength) {
                    break; // this pair stands on a later piece
                }
                const Vec2 p = a + (dir * static_cast<float>(at - walked));
                for (const float side : {1.0F, -1.0F}) {
                    const Vec2 foot = p + (left * (side * offset));
                    if (lampFits(foot)) {
                        lamps.push_back({foot, left * -side});
                    }
                }
            }
            walked += pieceLength;
        }
    }

    [[nodiscard]] std::vector<GardenWall> takeWalls() { return std::move(walls_); }

private:
    // What every run of one house's wall shares.
    struct WallStyle {
        std::uint32_t house = 0;
        float height = 0.0F;
        std::uint8_t stone = 0;
    };

    // The items whose search boxes touch `box`. A grid cell is bigger than
    // a plot, so most items in the cells are too far away. Dropping them
    // here, once per plot, saves checking them again for every piece.
    [[nodiscard]] Nearby nearby(const GrowingBox& box) const {
        Nearby found;
        index_.forCells(box, [&found](const ObstacleCell& cell) {
            found.roads.insert(found.roads.end(), cell.roads.begin(), cell.roads.end());
            found.buildings.insert(found.buildings.end(), cell.buildings.begin(),
                                   cell.buildings.end());
            found.walls.insert(found.walls.end(), cell.walls.begin(), cell.walls.end());
        });
        sortUnique(found.roads);
        sortUnique(found.buildings);
        sortUnique(found.walls);
        const auto farFrom = [&box](const std::vector<GrowingBox>& boxes) {
            return [&box, &boxes](std::uint32_t item) { return !boxes[item].overlaps(box); };
        };
        std::erase_if(found.roads, farFrom(roadBoxes_));
        std::erase_if(found.buildings, farFrom(buildingBoxes_));
        std::erase_if(found.walls, farFrom(wallBoxes_));
        return found;
    }

    // Whether a wall along a-b keeps off every road and sidewalk near it,
    // and off every building but its own house.
    [[nodiscard]] bool wallFits(Vec2 a, Vec2 b, std::uint32_t house, const Nearby& near) const {
        // An item whose search box misses the piece's box is too far away to
        // matter. That box test is much cheaper than a distance.
        const std::array ends{a, b};
        const GrowingBox pieceBox = boxOf(ends);
        for (const std::uint32_t item : near.roads) {
            const RoadPiece& piece = roads_[item];
            if (roadBoxes_[item].overlaps(pieceBox) &&
                distanceBetweenSegments(a, b, piece.a, piece.b) <
                    piece.clearance + kWallRoadGap + kHalfWall) {
                return false;
            }
        }
        for (const std::uint32_t item : near.buildings) {
            const std::vector<Vec2>& ring = buildings_[item].footprint;
            if (item == house || ring.size() < 3 || !buildingBoxes_[item].overlaps(pieceBox)) {
                continue;
            }
            if (insidePolygon(ring, a)) {
                return false;
            }
            for (std::size_t k = 0; k < ring.size(); ++k) {
                if (distanceBetweenSegments(a, b, ring[k], ring[(k + 1) % ring.size()]) <
                    kWallBuildingGap + kHalfWall) {
                    return false;
                }
            }
        }
        return true;
    }

    // The stretches of a side that neighbors' walls already cover, sorted by
    // where they start. The side runs from `start` along the unit vector
    // `dir`. A neighbor's wall covers the part of the side that lies beside
    // it, less than kShareDistance from its center line, if the two are
    // nearly parallel. The cut ends exactly where the neighbor's wall ends,
    // so this side carries on from there with no gap and no overlap.
    [[nodiscard]] std::vector<Stretch> coveredStretches(Vec2 start, Vec2 dir, std::uint32_t house,
                                                        const Nearby& near) const {
        const Vec2 left = leftOf(dir);
        std::vector<Stretch> cuts;
        for (const std::uint32_t item : near.walls) {
            const GardenWall& wall = walls_[item];
            if (wall.building == house || !nearlyParallel(wall.b - wall.a, dir, kShareCos)) {
                continue;
            }
            // The wall's ends in the side's frame: meters along the side,
            // and meters to its left. Between the ends, the offset changes
            // in a straight line: o0 + s * rise, for s from 0 at wall.a to 1
            // at wall.b. Keep the s where the offset is under
            // kShareDistance, either way.
            const float t0 = dot(wall.a - start, dir);
            const float t1 = dot(wall.b - start, dir);
            const float o0 = dot(wall.a - start, left);
            const float rise = dot(wall.b - start, left) - o0;
            float sLow = 0.0F;
            float sHigh = 1.0F;
            if (std::abs(rise) > 1e-6F) {
                const float sa = (-kShareDistance - o0) / rise;
                const float sb = (kShareDistance - o0) / rise;
                sLow = std::max(sLow, std::min(sa, sb));
                sHigh = std::min(sHigh, std::max(sa, sb));
            } else if (std::abs(o0) >= kShareDistance) {
                continue; // a parallel wall, too far to the side
            }
            if (sHigh > sLow) {
                const float a = lerp(t0, t1, sLow);
                const float b = lerp(t0, t1, sHigh);
                cuts.emplace_back(std::min(a, b), std::max(a, b));
            }
        }
        std::ranges::sort(cuts);
        return cuts;
    }

    // The margins to try first. A side that faces a neighbor less than two
    // full yards away starts halfway to it. The neighbor's wall then starts
    // on the same line, so the two can share it.
    [[nodiscard]] Margins startMargins(const Plot& plot, std::uint32_t house,
                                       const Nearby& near) const {
        Margins start{kMaxYard, kMaxYard, kMaxYard, kMaxYard};
        for (std::size_t s = 0; s < 4; ++s) {
            const Vec2 out = plot.outward(s);
            const Vec2 along = leftOf(out);
            float nearest = kInf;
            for (const std::uint32_t item : near.buildings) {
                if (item == house) {
                    continue;
                }
                for (const Vec2 q : buildings_[item].footprint) {
                    const Vec2 d = q - plot.center;
                    const float gap = dot(d, out) - plot.reach(s);
                    if (std::abs(dot(d, along)) <= plot.span(s) && gap > 0.0F) {
                        nearest = std::min(nearest, gap);
                    }
                }
            }
            if (nearest < 2.0F * kMaxYard) {
                start.at(s) = std::clamp(nearest / 2.0F, kMinYard, kMaxYard);
            }
        }
        return start;
    }

    // Moves each blocked side in, a step at a time, until it fits. The test
    // uses the other sides at their start margins. They can only move in,
    // which makes this side shorter, so a side that fits here still fits.
    // A side that never fits keeps its start margin. Later, only its pieces
    // that hit something are left out.
    [[nodiscard]] Margins fitMargins(const Plot& plot, const Margins& start, std::uint32_t house,
                                     const Nearby& near) const {
        Margins fitted = start;
        for (std::size_t s = 0; s < 4; ++s) {
            Margins trial = start;
            const auto steps = static_cast<int>(((start.at(s) - kMinYard) / kYardStep) + 0.001F);
            for (int k = 0; k <= steps; ++k) {
                trial.at(s) = start.at(s) - (static_cast<float>(k) * kYardStep);
                if (wallFits(plot.corner(s, trial), plot.corner((s + 1) % 4, trial), house, near)) {
                    fitted.at(s) = trial.at(s);
                    break;
                }
            }
        }
        return fitted;
    }

    // Moves each side onto a neighbor's wall that runs nearly parallel to
    // it, less than kSnapDistance away. Two walls that close look like one
    // wall drawn twice, with a thin alley between them. Once the side lies
    // on the neighbor's line, coveredStretches() leaves that stretch to the
    // neighbor, and this plot's corners meet the neighbor's wall.
    //
    // Only walls of houses placed earlier exist yet, so the later house
    // always does the moving. A side never comes closer than kMinYard to
    // its own house. Where it moves out, its new pieces still get the usual
    // checks in wallSide().
    [[nodiscard]] Margins snapMargins(const Plot& plot, const Margins& m, std::uint32_t house,
                                      const Nearby& near) const {
        Margins snapped = m;
        for (std::size_t s = 0; s < 4; ++s) {
            const Vec2 start = plot.corner(s, m);
            const Vec2 end = plot.corner((s + 1) % 4, m);
            const float sideLength = length(end - start);
            if (!(sideLength > 0.0F)) {
                continue;
            }
            const Vec2 dir = (end - start) * (1.0F / sideLength);
            const Vec2 out = plot.outward(s);
            float longest = 0.0F; // the longest overlap so far
            for (const std::uint32_t item : near.walls) {
                const GardenWall& wall = walls_[item];
                if (wall.building == house || !nearlyParallel(wall.b - wall.a, dir, kSnapCos)) {
                    continue;
                }
                // The wall's ends in the side's frame: meters along the side
                // from its start, and meters out from its line.
                const float t0 = dot(wall.a - start, dir);
                const float t1 = dot(wall.b - start, dir);
                const float low = std::max(0.0F, std::min(t0, t1));
                const float high = std::min(sideLength, std::max(t0, t1));
                if (high - low < kMinSnapOverlap || high - low <= longest) {
                    continue;
                }
                // How far out the wall is beside the middle of the overlap.
                // The walls are nearly parallel and overlap by at least a
                // meter, so t1 - t0 is far from 0.
                const float tMiddle = (low + high) / 2.0F;
                const float offset = lerp(dot(wall.a - start, out), dot(wall.b - start, out),
                                          (tMiddle - t0) / (t1 - t0));
                const float margin = m.at(s) + offset;
                if (std::abs(offset) <= kSnapDistance && margin >= kMinYard &&
                    margin <= kMaxYard + kSnapDistance) {
                    snapped.at(s) = margin;
                    longest = high - low;
                }
            }
        }
        return snapped;
    }

    // The side whose middle is nearest a street. Its gate faces that street.
    [[nodiscard]] std::size_t gateSide(const Plot& plot, const Margins& m,
                                       const Nearby& near) const {
        const auto nearestSide = [&](const std::vector<std::uint32_t>& roads) {
            std::size_t side = 0; // no road at all: any side will do
            float best = kInf;
            for (std::size_t s = 0; s < 4; ++s) {
                const Vec2 middle = (plot.corner(s, m) + plot.corner((s + 1) % 4, m)) * 0.5F;
                for (const std::uint32_t item : roads) {
                    const RoadPiece& piece = roads_[item];
                    const float gap = distanceToSegment(middle, piece.a, piece.b) -
                                      piece.clearance + (piece.drivable ? 0.0F : kPathPenalty);
                    if (gap < best) {
                        best = gap;
                        side = s;
                    }
                }
            }
            return side;
        };
        if (!near.roads.empty()) {
            return nearestSide(near.roads);
        }
        // No road close by: look farther out.
        return nearestSide(nearby(plot.box(m).grown(kGateSearch)).roads);
    }

    // Builds one side of a plot's wall, in pieces of about kWallPiece.
    // Stretches that a neighbor's wall already covers are cut out first.
    // Pieces that fit join into runs. A piece that hits something ends the
    // run before it.
    void wallSide(const Plot& plot, const Margins& m, std::size_t s, bool hasGate,
                  const WallStyle& style, const Nearby& near) {
        const Vec2 start = plot.corner(s, m);
        const Vec2 end = plot.corner((s + 1) % 4, m);
        const float sideLength = length(end - start);
        if (!(sideLength > 0.0F)) {
            return;
        }
        const Vec2 dir = (end - start) * (1.0F / sideLength);
        // The parts of the side to build: all of it, less the gate and the
        // stretches that neighbors' walls cover. The gate stands in front of
        // the house's middle.
        std::vector<Stretch> cuts = coveredStretches(start, dir, style.house, near);
        if (hasGate) {
            const float middle = dot(plot.center - start, dir);
            cuts.emplace_back(middle - (kGateWidth / 2.0F), middle + (kGateWidth / 2.0F));
            std::ranges::sort(cuts);
        }
        std::vector<Stretch> parts;
        addUncut(0.0F, sideLength, cuts, parts);
        for (const auto& [t0, t1] : parts) {
            if (!(t1 > t0)) {
                continue;
            }
            const int pieces = std::max(1, static_cast<int>(std::ceil((t1 - t0) / kWallPiece)));
            const float step = (t1 - t0) / static_cast<float>(pieces);
            std::optional<float> runStart;
            float runEnd = t0;
            for (int k = 0; k < pieces; ++k) {
                const float p0 = t0 + (static_cast<float>(k) * step);
                // The last piece ends exactly at t1, so a run that reaches
                // the plot corner can tell.
                const float p1 = (k + 1 == pieces) ? t1 : t0 + (static_cast<float>(k + 1) * step);
                const Vec2 a = start + (dir * p0);
                const Vec2 b = start + (dir * p1);
                if (wallFits(a, b, style.house, near)) {
                    runStart = runStart.value_or(p0);
                    runEnd = p1;
                } else if (runStart) {
                    addRun(start, dir, *runStart, runEnd, sideLength, style);
                    runStart.reset();
                }
            }
            if (runStart) {
                addRun(start, dir, *runStart, runEnd, sideLength, style);
            }
        }
    }

    // Adds the run from r0 to r1 meters along a side. At a plot corner, the
    // run goes on by half a wall's thickness, so the two sides close the
    // corner with no notch. Elsewhere its end is open and gets an end face.
    void addRun(Vec2 start, Vec2 dir, float r0, float r1, float sideLength,
                const WallStyle& style) {
        if (r1 - r0 < kMinRun) {
            return;
        }
        const bool openA = r0 > 0.0F;
        const bool openB = r1 < sideLength;
        const Vec2 a = start + (dir * (openA ? r0 : r0 - kHalfWall));
        const Vec2 b = start + (dir * (openB ? r1 : r1 + kHalfWall));
        const auto item = static_cast<std::uint32_t>(walls_.size());
        walls_.push_back({a, b, style.height, style.stone, style.house, openA, openB});
        const std::array ends{a, b};
        wallBoxes_.push_back(boxOf(ends).grown(kShareDistance));
        index_.forCells(wallBoxes_.back(),
                        [item](ObstacleCell& cell) { cell.walls.push_back(item); });
    }

    // Whether a lamp pole can stand at `foot`: off every road and its curb,
    // and off every building.
    [[nodiscard]] bool lampFits(Vec2 foot) const {
        const ObstacleCell* cell = index_.cellAt(foot);
        if (cell == nullptr) {
            return false;
        }
        const float pole = kLampPoleWidth / 2.0F;
        const auto onRoad = [&](std::uint32_t item) {
            const RoadPiece& piece = roads_[item];
            return distanceToSegment(foot, piece.a, piece.b) < piece.halfWidth + kCurbWidth + pole;
        };
        const auto atBuilding = [&](std::uint32_t item) {
            const std::vector<Vec2>& ring = buildings_[item].footprint;
            return (ring.size() >= 3 && insidePolygon(ring, foot)) ||
                   distanceToRing(ring, foot) < kLampBuildingGap + pole;
        };
        return std::ranges::none_of(cell->roads, onRoad) &&
               std::ranges::none_of(cell->buildings, atBuilding);
    }

    // The span only points at the map's buildings. The map must outlive the
    // placer.
    std::span<const MapBuilding> buildings_;
    GridIndex<ObstacleCell> index_;
    std::vector<RoadPiece> roads_;
    std::vector<GardenWall> walls_;
    // Each item's search box: the area where it can matter to a check.
    std::vector<GrowingBox> roadBoxes_;
    std::vector<GrowingBox> buildingBoxes_;
    std::vector<GrowingBox> wallBoxes_;
};

// A rectangle around `center`: from `back` to `front` meters along the unit
// vector `along`, and from `right` to `left` meters across it. The corners
// go counter-clockwise seen from above.
std::array<Vec2, 4> rectangle(Vec2 center, Vec2 along, float back, float front, float right,
                              float left) {
    const Vec2 across = leftOf(along);
    return {center + (along * back) + (across * right), center + (along * front) + (across * right),
            center + (along * front) + (across * left), center + (along * back) + (across * left)};
}

// A flat quad `height` meters up. The corners go counter-clockwise seen
// from above, so it faces up.
void addFlat(MeshData& mesh, const std::array<Vec2, 4>& corners, float height, Rgba color) {
    addQuad(mesh,
            {groundToRender(corners[0], height), groundToRender(corners[1], height),
             groundToRender(corners[2], height), groundToRender(corners[3], height)},
            {}, color);
}

// An upright face from the ground point `from` to `to`, `height` meters
// tall. It faces right of from -> to: outward, for the edge of a
// counter-clockwise outline. The sun shades it like a building wall.
void addUpright(MeshData& mesh, Vec2 from, Vec2 to, float height, Rgba color) {
    const Rgba shaded = scaled(color, sunShade({to.y - from.y, from.x - to.x}));
    addQuad(mesh,
            {groundToRender(from, 0.0F), groundToRender(to, 0.0F), groundToRender(to, height),
             groundToRender(from, height)},
            {}, shaded);
}

// The convex hull of some points, counter-clockwise, with no three points in
// a line (Andrew's monotone chain). It sorts the points from west to east,
// then walks along the bottom and back along the top. A point that makes a
// clockwise turn is not on the hull, so it is dropped.
std::vector<Vec2> convexHull(std::array<Vec2, 8> points) {
    std::ranges::sort(points,
                      [](Vec2 a, Vec2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    std::vector<Vec2> hull;
    const auto walk = [&hull](Vec2 p, std::size_t floor) {
        while (hull.size() >= floor + 2 && cross(hull[hull.size() - 2], hull.back(), p) <= 0.0F) {
            hull.pop_back();
        }
        hull.push_back(p);
    };
    for (const Vec2 p : points) {
        walk(p, 0);
    }
    const std::size_t lower = hull.size() - 1; // the top walk keeps the bottom one
    for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
        walk(*it, lower);
    }
    hull.pop_back(); // the walk ends at the first point again
    return hull;
}

// The shadow of an upright box with this outline: the outline swept along
// the sun's shadow offset. That is the convex hull of the outline and the
// outline moved by the offset.
void addBoxShadow(MeshData& mesh, const std::array<Vec2, 4>& outline, float height) {
    const Vec2 offset = shadowPoint({}, height);
    std::array<Vec2, 8> points{};
    for (std::size_t i = 0; i < outline.size(); ++i) {
        points.at(i) = outline.at(i);
        points.at(i + outline.size()) = outline.at(i) + offset;
    }
    const std::vector<Vec2> hull = convexHull(points);
    // A fan from the first corner. The hull is convex and counter-clockwise,
    // so every triangle is too, and faces up.
    for (std::size_t i = 1; i + 1 < hull.size(); ++i) {
        mesh.addTriangle(groundToRender(hull[0], 0.0F), groundToRender(hull[i], 0.0F),
                         groundToRender(hull[i + 1], 0.0F), kShadowCoverage);
    }
}

void addWall(WallLampMeshes& meshes, const GardenWall& wall) {
    if (!(length(wall.b - wall.a) > 0.0F)) {
        return;
    }
    const Rgba stone = kWallStones.at(wall.stone % kWallStones.size());
    const std::array<Vec2, 4> outline = wallOutline(wall);
    addFlat(meshes.solids, outline, wall.height, stone);
    // The outline goes a, b on the right side, then b, a on the left side.
    // Its edges 1 and 3 are the end faces at b and at a.
    addUpright(meshes.solids, outline[0], outline[1], wall.height, stone);
    addUpright(meshes.solids, outline[2], outline[3], wall.height, stone);
    if (wall.openB) {
        addUpright(meshes.solids, outline[1], outline[2], wall.height, stone);
    }
    if (wall.openA) {
        addUpright(meshes.solids, outline[3], outline[0], wall.height, stone);
    }
    addBoxShadow(meshes.shadows, outline, wall.height);
}

// The middle of a lamp's head, on the ground.
Vec2 headCenter(const StreetLamp& lamp) {
    return lamp.foot + (lamp.toRoad * kLampReach);
}

void addLamp(WallLampMeshes& meshes, const StreetLamp& lamp) {
    const Vec2 r = lamp.toRoad;
    const float pole = kLampPoleWidth / 2.0F;
    const std::array<Vec2, 4> post = rectangle(lamp.foot, r, -pole, pole, -pole, pole);
    for (std::size_t k = 0; k < post.size(); ++k) {
        addUpright(meshes.solids, post.at(k), post.at((k + 1) % post.size()), kLampHeight, kPole);
    }
    addFlat(meshes.solids, post, kLampHeight, kPole);
    // The arm runs from the pole's side to the back of the head. No two
    // flat parts overlap, so the depth test never has to pick between them.
    const float arm = kArmWidth / 2.0F;
    const float armEnd = kLampReach - (kHeadLength / 2.0F);
    const std::array<Vec2, 4> armRect = rectangle(lamp.foot, r, pole, armEnd, -arm, arm);
    addFlat(meshes.solids, armRect, kLampHeight, kPole);
    // The head is a dark frame around the pale glass. Real glass faces
    // down, where a camera above never sees it. It shows on top here, as in
    // the target look, so the lamp still reads as a lamp.
    const Vec2 head = headCenter(lamp);
    const float hl = kHeadLength / 2.0F;
    const float hw = kHeadWidth / 2.0F;
    const float gl = kGlassLength / 2.0F;
    const float gw = kGlassWidth / 2.0F;
    addFlat(meshes.solids, rectangle(head, r, -hl, -gl, -hw, hw), kLampHeight, kLampHead);
    addFlat(meshes.solids, rectangle(head, r, gl, hl, -hw, hw), kLampHeight, kLampHead);
    addFlat(meshes.solids, rectangle(head, r, -gl, gl, -hw, -gw), kLampHeight, kLampHead);
    addFlat(meshes.solids, rectangle(head, r, -gl, gl, gw, hw), kLampHeight, kLampHead);
    addFlat(meshes.solids, rectangle(head, r, -gl, gl, -gw, gw), kLampHeight, kLampGlass);

    // Shadows: the pole casts a thin band from its foot along the sun's
    // direction. The arm and the head cast their outlines, moved by the sun.
    const Vec2 offset = shadowPoint({}, kLampHeight);
    const float reach = length(offset);
    addFlat(meshes.shadows, rectangle(lamp.foot, offset * (1.0F / reach), 0.0F, reach, -pole, pole),
            0.0F, kShadowCoverage);
    addFlat(meshes.shadows, rectangle(lamp.foot + offset, r, pole, armEnd, -arm, arm), 0.0F,
            kShadowCoverage);
    addFlat(meshes.shadows, rectangle(head + offset, r, -hl, hl, -hw, hw), 0.0F, kShadowCoverage);
}

// The ground box that holds a wall, wherever it leans, and its shadow.
GrowingBox reachOf(const GardenWall& wall) {
    const Vec2 offset = shadowPoint({}, wall.height);
    const std::array points{wall.a, wall.b, wall.a + offset, wall.b + offset};
    return boxOf(points).grown(kHalfWall);
}

// The same for a lamp: its pole, arm and head, and their shadows.
GrowingBox reachOf(const StreetLamp& lamp) {
    const Vec2 offset = shadowPoint({}, kLampHeight);
    const Vec2 head = headCenter(lamp);
    const std::array points{lamp.foot, head, lamp.foot + offset, head + offset};
    return boxOf(points).grown(kHeadLength / 2.0F);
}

} // namespace

std::array<Vec2, 4> wallOutline(const GardenWall& wall) {
    const Vec2 d = wall.b - wall.a;
    return rectangle(wall.a, d * (1.0F / length(d)), 0.0F, length(d), -kHalfWall, kHalfWall);
}

bool isHousePlot(const MapBuilding& building) {
    if (building.footprint.size() < 3) {
        return false;
    }
    const float area = ringArea(building.footprint);
    return area >= kHouseMinArea && area <= kHouseMaxArea &&
           shapeBuilding(building).wallHeight <= kHouseMaxWall;
}

bool hasStreetLamps(const Road& road) {
    const std::string_view kind = road.kind;
    return road.drivable && (kind == "tertiary" || kind == "secondary" || kind == "primary" ||
                             kind == "trunk" || kind == "motorway");
}

std::vector<GardenWall> placeGardenWalls(const CityMap& map, std::uint32_t seed) {
    const std::optional<GrowingBox> area = cityArea(map);
    if (!area) {
        return {};
    }
    Placer placer(map, *area);
    for (std::size_t i = 0; i < map.buildings.size(); ++i) {
        if (isHousePlot(map.buildings[i])) {
            placer.wallPlot(static_cast<std::uint32_t>(i), seed);
        }
    }
    return placer.takeWalls();
}

std::vector<StreetLamp> placeStreetLamps(const CityMap& map) {
    std::vector<StreetLamp> lamps;
    const std::optional<GrowingBox> area = cityArea(map);
    if (!area) {
        return lamps;
    }
    const Placer placer(map, *area);
    for (const Road& road : map.roads) {
        if (hasStreetLamps(road)) {
            placer.lampRoad(road, lamps);
        }
    }
    return lamps;
}

WallLampMeshes buildWallLampMeshes(std::span<const GardenWall> walls,
                                   std::span<const StreetLamp> lamps) {
    WallLampMeshes meshes;
    for (const GardenWall& wall : walls) {
        addWall(meshes, wall);
    }
    for (const StreetLamp& lamp : lamps) {
        addLamp(meshes, lamp);
    }
    return meshes;
}

std::vector<WallLampTile> buildWallLampTiles(std::span<const GardenWall> walls,
                                             std::span<const StreetLamp> lamps, float tileSize) {
    // The negated test also catches NaN.
    const float size = (tileSize > 0.0F) ? tileSize : kPlantTileSize;
    const auto tileOf = [size](Vec2 p) {
        const auto cell = [size](float v) {
            return static_cast<int>(std::clamp(std::floor(v / size), -1e8F, 1e8F));
        };
        return std::pair{cell(p.y), cell(p.x)};
    };
    struct Group {
        std::vector<GardenWall> walls;
        std::vector<StreetLamp> lamps;
        GrowingBox reach;
    };
    // std::map keeps its keys sorted, so the tiles always come out in the
    // same order: south to north, then west to east.
    std::map<std::pair<int, int>, Group> groups;
    for (const GardenWall& wall : walls) {
        if (isFinite(wall.a) && isFinite(wall.b)) {
            Group& group = groups[tileOf((wall.a + wall.b) * 0.5F)];
            group.walls.push_back(wall);
            group.reach.add(reachOf(wall));
        }
    }
    for (const StreetLamp& lamp : lamps) {
        if (isFinite(lamp.foot) && isFinite(lamp.toRoad)) {
            Group& group = groups[tileOf(lamp.foot)];
            group.lamps.push_back(lamp);
            group.reach.add(reachOf(lamp));
        }
    }
    std::vector<WallLampTile> tiles;
    tiles.reserve(groups.size());
    for (const auto& [key, group] : groups) {
        tiles.push_back(
            {{group.reach.min, group.reach.max}, buildWallLampMeshes(group.walls, group.lamps)});
    }
    return tiles;
}

} // namespace haganav::core
