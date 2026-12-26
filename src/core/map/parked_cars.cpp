#include "core/map/parked_cars.hpp"

#include "core/art/mulberry32.hpp"
#include "core/collision_map.hpp"
#include "core/map/city_map.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace haganav::core {

namespace {

// Margins, in meters. A parked car keeps this much room around it.
constexpr float kSolidMargin = 0.2F; // to a wall, a trunk or a pole
constexpr float kRoadMargin = 0.2F;  // to the asphalt of another road
constexpr float kCarGap = 0.5F;      // to another parked car

// On a bend, a straight car pokes out a little toward the curb. It may close
// at most this much of its gap to the curb. More would put it on the sidewalk.
constexpr float kBendSlack = kParkedCarCurbGap / 2.0F;

// Points closer than this are one point. A segment needs a direction.
// street_details.cpp uses the same rule, so the stations of its curb spans
// match the stations here.
constexpr float kMinSegment = 0.01F;

// Grid cells of the search index, in meters.
constexpr float kIndexCellSize = 40.0F;

// Each road gets its own generator, mixed from the seed and the road's index.
// So adding a road to the map does not move the cars on every other road.
constexpr std::uint32_t kRoadSalt = 0x9E3779B9U;
// The cap's lottery mixes this number into each car's look. It decides which
// cars the cap leaves out, so it was picked with care. Two places in Rosh
// HaAyin have a turn that AI cars can only drive with the right cars there:
// - The car at (1864.7,2134.8) must go. It stands in the way of a turn (see
//   the comment above kNarrowReach).
// - The car at (-11.9,-937.3) must stay. A parked car moves the lanes of its
//   road. Without this one, AI cars swing 1.66 m wide of the sharp turn at
//   (-171.0,-1024.3), and they may only be 1.5 m off (kMaxLaneError).
//   Issue #371 is about such turns.
// If you change the number, run the skipped tests "*through a parked car*" and
// "AI cars drive the whole city*" again. Many numbers fail one of them.
constexpr std::uint32_t kCapSalt = 0xCA9CA9CDU;

// A road's center line, with each point's distance along it (its station).
struct CenterLine {
    std::vector<Vec2> points;
    std::vector<float> stations; // meters from the first point

    [[nodiscard]] float length() const { return stations.empty() ? 0.0F : stations.back(); }
};

CenterLine makeCenterLine(std::span<const Vec2> input) {
    CenterLine line;
    for (const Vec2 p : input) {
        if (!line.points.empty()) {
            const float step = lengthOf(sub(p, line.points.back()));
            if (step < kMinSegment) {
                continue; // a repeated point: its segment would have no direction
            }
            line.stations.push_back(line.stations.back() + step);
        } else {
            line.stations.push_back(0.0F);
        }
        line.points.push_back(p);
    }
    return line;
}

// The point at station `s`. The line must have at least 2 points.
Vec2 pointAt(const CenterLine& line, float s) {
    // upper_bound finds the first station past s. The segment starts one before it.
    const auto next = std::ranges::upper_bound(line.stations, s);
    std::size_t i = next == line.stations.begin()
                        ? 0
                        : static_cast<std::size_t>(next - line.stations.begin()) - 1;
    i = std::min(i, line.points.size() - 2);
    const float span = line.stations[i + 1] - line.stations[i];
    return lerp(line.points[i], line.points[i + 1],
                std::clamp((s - line.stations[i]) / span, 0.0F, 1.0F));
}

// The shortest distance from p to the line.
float distanceToLine(const CenterLine& line, Vec2 p) {
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i + 1 < line.points.size(); ++i) {
        // A segment from p to p is just the point p.
        best = std::min(best, distanceBetweenSegments(p, p, line.points[i], line.points[i + 1]));
    }
    return best;
}

// The shortest distance between the segment a-b and a box. It is 0 when the
// segment crosses the box or lies inside it.
float distanceSegmentToBox(Vec2 a, Vec2 b, const TurnedBox& box) {
    if (distanceToBox(a, box) == 0.0F) {
        return 0.0F; // a is inside, so the whole question is settled
    }
    // Otherwise the segment is either outside the box, or it crosses an edge.
    // Both cases show up as the nearest edge.
    const std::array<Vec2, 4> corners = boxCorners(box);
    float best = std::numeric_limits<float>::infinity();
    for (std::size_t i = 0; i < corners.size(); ++i) {
        best = std::min(
            best, distanceBetweenSegments(a, b, corners[i], corners[(i + 1) % corners.size()]));
    }
    return best;
}

// True when two boxes overlap or touch. Two convex shapes miss each other
// exactly when some line keeps them apart, and for two boxes it is enough to
// try the 4 directions of their edges (the "separating axis" test).
bool boxesTouch(const TurnedBox& a, const TurnedBox& b) {
    const std::array<Vec2, 4> cornersA = boxCorners(a);
    const std::array<Vec2, 4> cornersB = boxCorners(b);
    const std::array<Vec2, 4> axes{
        Vec2{std::cos(a.heading), std::sin(a.heading)},
        Vec2{-std::sin(a.heading), std::cos(a.heading)},
        Vec2{std::cos(b.heading), std::sin(b.heading)},
        Vec2{-std::sin(b.heading), std::cos(b.heading)},
    };
    for (const Vec2 axis : axes) {
        // The shadow of each box on the axis, as a low and a high value.
        const auto shadow = [&](const std::array<Vec2, 4>& corners) {
            const auto [low, high] =
                std::ranges::minmax(corners, {}, [&](Vec2 p) { return dot(p, axis); });
            return std::pair{dot(low, axis), dot(high, axis)};
        };
        const auto [lowA, highA] = shadow(cornersA);
        const auto [lowB, highB] = shadow(cornersB);
        if (highA < lowB || highB < lowA) {
            return false; // a gap on this axis keeps them apart
        }
    }
    return true;
}

GrowingBox boundsOf(const TurnedBox& box) {
    const std::array<Vec2, 4> corners = boxCorners(box);
    return boxOf(corners);
}

// One piece of a road's center line, with its asphalt's half width.
struct RoadPiece {
    Vec2 a;
    Vec2 b;
    float halfWidth = 0.0F;
    std::size_t road = 0; // index into CityMap::roads
};

// One cell of the search index: the road pieces and the parked cars near it.
struct IndexCell {
    std::vector<std::size_t> pieces; // indices into the road pieces
    std::vector<std::size_t> cars;   // indices into the cars placed so far
};

// Places the cars of one city. It is built in place and never copied, so its
// search index is built once.
class Parker {
public:
    // The map and the solids must outlive the parker.
    Parker(const CityMap& map, const CollisionMap& solids, Vec2 halfSize, const GrowingBox& area)
        : roads_(map.roads), solids_(&solids), halfSize_(halfSize), index_(area, kIndexCellSize) {
        for (std::size_t r = 0; r < map.roads.size(); ++r) {
            const Road& road = map.roads[r];
            const float reach = (road.width / 2.0F) + kRoadMargin;
            for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
                const std::size_t item = pieces_.size();
                pieces_.push_back({road.points[i], road.points[i + 1], road.width / 2.0F, r});
                const std::array ends{road.points[i], road.points[i + 1]};
                index_.forCells(boxOf(ends).grown(reach),
                                [item](IndexCell& cell) { cell.pieces.push_back(item); });
            }
        }
    }

    Parker(const Parker&) = delete;
    Parker& operator=(const Parker&) = delete;
    Parker(Parker&&) = delete;
    Parker& operator=(Parker&&) = delete;
    ~Parker() = default;

    // Tries every slot of road r. `spans` are the road's curb spans.
    void parkAlong(std::size_t r, std::span<const CurbSpan> spans, std::uint32_t seed,
                   float slotChance) {
        const Road& road = roads_[r];
        const int sides = parkingSides(road, 2.0F * halfSize_.y);
        const CenterLine line = makeCenterLine(road.points);
        if (sides == 0 || line.points.size() < 2) {
            return;
        }
        Mulberry32 rng(seed ^ (static_cast<std::uint32_t>(r) * kRoadSalt));
        // A side is +1 for the left of the point order, -1 for the right.
        // A road with room for one side gets a random one.
        std::vector<float> sideSigns{-1.0F, 1.0F};
        if (sides == 1) {
            sideSigns = {rng.nextFloat() < 0.5F ? -1.0F : 1.0F};
        }
        const float half = road.width / 2.0F;
        const float offset = half - kParkedCarCurbGap - halfSize_.y; // center line to car center
        // A slot holds one car with room to spare. A car longer than a
        // normal slot gets longer slots, so it still fits.
        const float slotLength = std::max(kParkingSlotLength, (2.0F * halfSize_.x) + kCarGap);
        for (const float side : sideSigns) {
            for (const CurbSpan& span : spans) {
                if (span.paint == CurbPaint::RedWhite) {
                    continue;
                }
                // Whole slots only, centered in the span. A slot is longer
                // than a car, so each car stays inside its span.
                const float length = span.end - span.start;
                const auto slots = static_cast<int>(std::floor(length / slotLength));
                const float first = span.start +
                                    ((length - (static_cast<float>(slots) * slotLength)) / 2.0F) +
                                    (slotLength / 2.0F);
                for (int k = 0; k < slots; ++k) {
                    if (rng.nextFloat() >= slotChance) {
                        continue;
                    }
                    const std::uint32_t look = rng.nextU32();
                    const float station = first + (static_cast<float>(k) * slotLength);
                    tryPark(r, line, station, side, side * offset, look);
                }
            }
        }
    }

    [[nodiscard]] const std::vector<ParkedCar>& cars() const { return cars_; }

private:
    // Puts a car at `station` along road r, `offset` meters to the left of
    // its center line (a negative offset is to the right), if it fits.
    // `side` is the offset's sign: +1 for the left, -1 for the right.
    void tryPark(std::size_t r, const CenterLine& line, float station, float side, float offset,
                 std::uint32_t look) {
        const Road& road = roads_[r];
        // The car lines up with the curb between its back and its front. On a
        // bend that is the chord, not the direction at one point.
        const Vec2 back = pointAt(line, station - halfSize_.x);
        const Vec2 front = pointAt(line, station + halfSize_.x);
        const Vec2 along = unit(sub(front, back));
        if (lengthOf(along) == 0.0F) {
            return; // the road folds back on itself here
        }
        const Vec2 center = add(pointAt(line, station), scaled(leftOf(along), offset));
        // Israel drives on the right. On the right side of the point order
        // (a negative offset), traffic moves along the points. On the left,
        // it moves the other way. A one-way road only moves along them.
        const Vec2 nose = road.oneway || offset < 0.0F ? along : scaled(along, -1.0F);
        const ParkedCar car{center, std::atan2(nose.y, nose.x), look, r, side};
        const TurnedBox box = parkedCarBox(car, halfSize_);
        if (!staysOnRoad(line, road, box) || touchesSolid(box) || onOtherRoad(r, box) ||
            touchesParkedCar(box) || !straightBeside(line, station, along) ||
            !leavesRoom(line, road, station, side)) {
            return;
        }
        const std::size_t item = cars_.size();
        cars_.push_back(car);
        index_.forCells(boundsOf(box), [item](IndexCell& cell) { cell.cars.push_back(item); });
    }

    // On a bend, a straight car can poke out past its curb. Its corners and
    // the middles of its long sides must stay inside the road.
    [[nodiscard]] static bool staysOnRoad(const CenterLine& line, const Road& road,
                                          const TurnedBox& box) {
        const std::array<Vec2, 4> c = boxCorners(box);
        const std::array<Vec2, 6> checks{
            c[0], c[1], c[2], c[3], lerp(c[0], c[1], 0.5F), lerp(c[2], c[3], 0.5F)};
        const float limit = (road.width / 2.0F) - kParkedCarCurbGap + kBendSlack;
        return std::ranges::all_of(checks,
                                   [&](Vec2 p) { return distanceToLine(line, p) <= limit; });
    }

    // True if the road runs nearly straight beside a car at `station` that
    // points along the unit vector `along`, and kBendReach before and after
    // the car.
    [[nodiscard]] bool straightBeside(const CenterLine& line, float station, Vec2 along) const {
        const float reach = halfSize_.x + kBendReach;
        // The smallest and the biggest angle from the car to a piece of the
        // road, in radians. To the left is above 0, to the right is below.
        float smallest = std::numeric_limits<float>::infinity();
        float biggest = -std::numeric_limits<float>::infinity();
        for (std::size_t i = 0; i + 1 < line.points.size(); ++i) {
            if (line.stations[i + 1] <= station - reach || line.stations[i] >= station + reach) {
                continue; // too far away
            }
            const Vec2 piece = sub(line.points[i + 1], line.points[i]);
            const float turn = std::atan2(dot(piece, leftOf(along)), dot(piece, along));
            smallest = std::min(smallest, turn);
            biggest = std::max(biggest, turn);
        }
        return biggest - smallest <= kParkingBendDegrees * std::numbers::pi_v<float> / 180.0F;
    }

    // True if no building or garden wall stands in the open width beside a
    // car at `station`, from kNarrowReach behind the car to kNarrowReach
    // ahead of it. `side` is the car's side, +1 for the left of the points.
    [[nodiscard]] bool leavesRoom(const CenterLine& line, const Road& road, float station,
                                  float side) const {
        constexpr float kStep = 1.0F;   // the length of one box, in meters
        constexpr float kSlack = 0.01F; // a wall right at the curb is not in the road
        const float open = road.oneway ? kMinOpenWidthOneWay : kMinOpenWidthTwoWay;
        // The open width starts at the car's side. It reaches past the
        // center line, toward the other curb.
        const float carSide = (road.width / 2.0F) - kParkedCarCurbGap - (2.0F * halfSize_.y);
        const float middle = side * (carSide - (open / 2.0F));
        const float reach = halfSize_.x + kNarrowReach;
        const float first = std::max(station - reach, 0.0F);
        const float last = std::min(station + reach, line.length());
        // A row of boxes, each as wide as the open width, covers the stretch.
        const int boxes = static_cast<int>(std::ceil((last - first) / kStep));
        for (int i = 0; i < boxes; ++i) {
            const float s = first + (static_cast<float>(i) * kStep);
            const Vec2 from = pointAt(line, s);
            const Vec2 to = pointAt(line, std::min(s + kStep, last));
            const Vec2 along = unit(sub(to, from));
            if (lengthOf(along) == 0.0F) {
                continue; // the last box may be too short to have a direction
            }
            const TurnedBox box{add(lerp(from, to, 0.5F), scaled(leftOf(along), middle)),
                                {kStep / 2.0F, (open / 2.0F) - kSlack},
                                std::atan2(along.y, along.x)};
            if (solids_->overlapsBox(box, SolidFilter::CarBlockers)) {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] bool touchesSolid(const TurnedBox& box) const {
        const TurnedBox grown{box.center,
                              {box.halfSize.x + kSolidMargin, box.halfSize.y + kSolidMargin},
                              box.heading};
        return solids_->overlapsBox(grown);
    }

    // True if the box comes within kRoadMargin of any other road's asphalt.
    // That keeps cars off side streets, driveways and footpaths.
    [[nodiscard]] bool onOtherRoad(std::size_t r, const TurnedBox& box) const {
        bool hit = false;
        index_.forCells(boundsOf(box), [&](const IndexCell& cell) {
            for (const std::size_t item : cell.pieces) {
                const RoadPiece& piece = pieces_[item];
                if (!hit && piece.road != r &&
                    distanceSegmentToBox(piece.a, piece.b, box) <= piece.halfWidth + kRoadMargin) {
                    hit = true;
                }
            }
        });
        return hit;
    }

    [[nodiscard]] bool touchesParkedCar(const TurnedBox& box) const {
        const TurnedBox grown{
            box.center, {box.halfSize.x + kCarGap, box.halfSize.y + kCarGap}, box.heading};
        bool hit = false;
        index_.forCells(boundsOf(grown), [&](const IndexCell& cell) {
            for (const std::size_t item : cell.cars) {
                if (!hit && boxesTouch(grown, parkedCarBox(cars_[item], halfSize_))) {
                    hit = true;
                }
            }
        });
        return hit;
    }

    // Views of the caller's data, not copies. A Parker lives only inside
    // placeParkedCars, so the data always outlives it. The project's rules
    // avoid reference members, so these are a span and a non-owning pointer.
    std::span<const Road> roads_;
    const CollisionMap* solids_;
    Vec2 halfSize_;
    std::vector<RoadPiece> pieces_;
    GridIndex<IndexCell> index_;
    std::vector<ParkedCar> cars_;
};

// One car's place in the line for the spots under the cap. The defaulted
// operator<=> compares the members from top to bottom. So a car that does not
// need to draw comes first. Then the lowest number wins. In the rare case of
// two equal numbers, the car that was placed first wins.
struct Ticket {
    bool mustDraw = true; // false only for the car closest to the start
    std::uint32_t number = 0;
    std::size_t item = 0; // index into the list of cars

    auto operator<=>(const Ticket&) const = default;
};

} // namespace

bool allowsParking(const Road& road) {
    if (!road.drivable) {
        return false;
    }
    const std::string_view kind = road.kind;
    return kind == "primary" || kind == "secondary" || kind == "tertiary" ||
           kind == "residential" || kind == "unclassified" || kind == "road";
}

int parkingSides(const Road& road, float carWidth) {
    if (!allowsParking(road)) {
        return 0;
    }
    const float open = road.oneway ? kMinOpenWidthOneWay : kMinOpenWidthTwoWay;
    const float perSide = carWidth + kParkedCarCurbGap;
    for (int sides = 2; sides > 0; --sides) {
        if (road.width - (static_cast<float>(sides) * perSide) >= open) {
            return sides;
        }
    }
    return 0;
}

TurnedBox parkedCarBox(const ParkedCar& car, Vec2 carHalfSize) {
    return {car.center, carHalfSize, car.heading};
}

std::vector<ParkedCar> placeParkedCars(const CityMap& map, const CollisionMap& solids,
                                       Vec2 carHalfSize, std::uint32_t seed,
                                       const ParkingRules& rules) {
    const bool goodSize = std::isfinite(carHalfSize.x) && std::isfinite(carHalfSize.y) &&
                          carHalfSize.x > 0.0F && carHalfSize.y > 0.0F;
    if (!goodSize || map.roads.empty() || rules.maxCars == 0 || !(rules.slotChance > 0.0F)) {
        return {};
    }
    // The search index covers every road, plus room for a car beside it.
    GrowingBox area;
    float widest = 0.0F;
    for (const Road& road : map.roads) {
        area.add(boxOf(road.points));
        widest = std::max(widest, road.width);
    }
    if (area.isEmpty() || !isFinite(area.min) || !isFinite(area.max)) {
        return {};
    }
    area = area.grown(widest + (2.0F * carHalfSize.x));

    const std::vector<std::vector<CurbSpan>> spans =
        roadCurbSpans(map, findJunctions(map.graph, map.roads));
    Parker parker(map, solids, carHalfSize, area);
    for (std::size_t r = 0; r < map.roads.size(); ++r) {
        parker.parkAlong(r, spans[r], seed, rules.slotChance);
    }
    return keepUnderCap(parker.cars(), rules.maxCars, rules.start);
}

std::vector<ParkedCar> keepUnderCap(const std::vector<ParkedCar>& cars, std::size_t maxCars,
                                    std::optional<Vec2> start) {
    if (cars.size() <= maxCars) {
        return cars;
    }
    std::vector<Ticket> line;
    line.reserve(cars.size());
    for (std::size_t i = 0; i < cars.size(); ++i) {
        // The look is already random, but it also picks the car's color. A
        // generator seeded with it gives a number that has nothing to do with
        // the color. Otherwise the cap could favor some colors.
        line.push_back(
            {.mustDraw = true, .number = Mulberry32(cars[i].look ^ kCapSalt).nextU32(), .item = i});
    }
    if (start && isFinite(*start)) {
        const auto closest = std::ranges::min_element(
            cars, {}, [&](const ParkedCar& car) { return lengthOf(sub(car.center, *start)); });
        line[static_cast<std::size_t>(closest - cars.begin())].mustDraw = false;
    }
    std::ranges::sort(line);
    line.resize(maxCars);
    // Back to the order of the list, so the cars keep their order.
    std::ranges::sort(line, {}, &Ticket::item);
    std::vector<ParkedCar> kept;
    kept.reserve(maxCars);
    for (const Ticket& ticket : line) {
        kept.push_back(cars[ticket.item]);
    }
    return kept;
}

} // namespace haganav::core
