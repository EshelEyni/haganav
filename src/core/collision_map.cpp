#include "core/collision_map.hpp"

#include "core/map/mesh_helpers.hpp"
#include "core/map/triangulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>

namespace haganav::core {

namespace {

// The grid's cell size in meters. Most buildings span one to four cells,
// and a small circle checks only the cell or two it is in.
constexpr float kCellSize = 32.0F;

// closeNarrowGaps() looks for faces near each other in a finer grid: most
// faces are a few meters long, so each cell holds only a few of them.
constexpr float kFaceCellSize = 8.0F;

// A fill shorter or thinner than this is left out. It would close nothing:
// Box2D lets a body sink about this far into a solid anyway.
constexpr float kMinFill = 0.01F;

// One straight piece of a solid's outline. Rings are counter-clockwise, so
// the solid is on the left of a -> b, and the free side is on the right.
struct Face {
    Vec2 a;
    Vec2 b;
};

// The fill between faces s and t, or an empty ring if they leave no gap
// narrower than `width`. A fill is 3 or 4 points, counter-clockwise.
//
// The math works in s's own frame: x runs along s from s.a, and y runs out
// from s into the free side. There s lies on y = 0, from x = 0 to its length.
// t is a line with some slope over its stretch of x. The fill is the part
// between them where t is in front of s (y >= 0) and closer than `width`.
std::vector<Vec2> gapFill(const Face& s, const Face& t, float width) {
    const float length = lengthOf(sub(s.b, s.a));
    const float tLength = lengthOf(sub(t.b, t.a));
    if (!(length > 0.0F) || !(tLength > 0.0F)) {
        return {};
    }
    const Vec2 along = scaled(sub(s.b, s.a), 1.0F / length);
    const Vec2 out{along.y, -along.x}; // to the right of s: its free side
    const Vec2 tAlong = scaled(sub(t.b, t.a), 1.0F / tLength);
    const Vec2 tOut{tAlong.y, -tAlong.x};
    // The free sides must look at each other, nearly head-on. Then each
    // outward direction points nearly opposite to the other.
    if (dot(out, tOut) > -kNarrowGapCos) {
        return {};
    }

    // t's ends in s's frame. The faces are nearly parallel, so the two x
    // values are far apart (at least cos 30 degrees times t's length).
    const Vec2 c{dot(sub(t.a, s.a), along), dot(sub(t.a, s.a), out)};
    const Vec2 d{dot(sub(t.b, s.a), along), dot(sub(t.b, s.a), out)};
    const float slope = (d.y - c.y) / (d.x - c.x);
    const auto heightAt = [&](float x) { return c.y + ((x - c.x) * slope); };

    // Where both faces are: the overlap of their x stretches.
    float x0 = std::max(0.0F, std::min(c.x, d.x));
    float x1 = std::min(length, std::max(c.x, d.x));
    // Then only where 0 <= height <= width. The height changes along a
    // straight line, so each limit cuts off one end of the stretch.
    if (slope > 0.0F) {
        x0 = std::max(x0, c.x - (c.y / slope));
        x1 = std::min(x1, c.x + ((width - c.y) / slope));
    } else if (slope < 0.0F) {
        x0 = std::max(x0, c.x + ((width - c.y) / slope));
        x1 = std::min(x1, c.x - (c.y / slope));
    } else if (c.y < 0.0F || c.y > width) {
        return {}; // parallel, and behind s or too far away
    }
    // Written as "not longer than" on purpose: NaN lands here too.
    if (!(x1 - x0 > kMinFill)) {
        return {};
    }
    const float y0 = std::clamp(heightAt(x0), 0.0F, width);
    const float y1 = std::clamp(heightAt(x1), 0.0F, width);
    if (std::max(y0, y1) <= kMinFill) {
        return {}; // the faces lie on each other: there is no gap
    }

    // The corners in s's frame, turned back into map points. "out" is to
    // the right of "along", so going up at x0, then across, then down at x1
    // is counter-clockwise. A corner with no height is left out.
    const auto point = [&](float x, float y) {
        return add(add(s.a, scaled(along, x)), scaled(out, y));
    };
    std::vector<Vec2> ring{point(x0, 0.0F)};
    if (y0 > kMinFill) {
        ring.push_back(point(x0, y0));
    }
    if (y1 > kMinFill) {
        ring.push_back(point(x1, y1));
    }
    ring.push_back(point(x1, 0.0F));
    return ring;
}

// True if a circle touches the polygon: its center is inside, or its edge
// reaches the outline.
bool touchesPolygon(const SolidPolygon& solid, Vec2 center, float radius) {
    // The box test is cheap. It skips most polygons before the exact test.
    if (!solid.box.grown(radius).contains(center)) {
        return false;
    }
    return insidePolygon(solid.ring, center) || distanceToRing(solid.ring, center) <= radius;
}

// True if two circles touch: their centers are no farther apart than their
// two radii added up.
bool touchesCircle(const SolidCircle& solid, Vec2 center, float radius) {
    const float dx = center.x - solid.center.x;
    const float dy = center.y - solid.center.y;
    const float reach = solid.radius + radius;
    // Compare squares, so there is no square root to take.
    return (dx * dx) + (dy * dy) <= reach * reach;
}

// The bounding box of a circle.
GrowingBox boxOf(const SolidCircle& circle) {
    return GrowingBox{circle.center, circle.center}.grown(circle.radius);
}

bool isFiniteBox(const TurnedBox& box) {
    return isFinite(box.center) && isFinite(box.halfSize) && std::isfinite(box.heading);
}

// A box seen from its own point of view: its center is the origin, and its
// heading points along +x. In that frame the box is not turned, so "is this
// point inside?" is two simple compares.
//
// Working out cos and sin is slow next to a multiply, so this does it once
// per box, not once per point.
class BoxFrame {
public:
    explicit BoxFrame(const TurnedBox& box)
        : center_(box.center), half_{std::abs(box.halfSize.x), std::abs(box.halfSize.y)},
          cos_(std::cos(box.heading)), sin_(std::sin(box.heading)) {}

    // Moves p into the box's frame: x along the heading, y across it.
    // It turns the offset back by the heading, so the box ends up unturned.
    [[nodiscard]] Vec2 local(Vec2 p) const {
        const float dx = p.x - center_.x;
        const float dy = p.y - center_.y;
        return {(dx * cos_) + (dy * sin_), (dy * cos_) - (dx * sin_)};
    }

    // Moves a point in the box's frame back out to the world. This is the
    // turn the other way.
    [[nodiscard]] Vec2 world(Vec2 q) const {
        return {center_.x + (q.x * cos_) - (q.y * sin_), center_.y + (q.x * sin_) + (q.y * cos_)};
    }

    // How far p is outside the box: 0 inside and on the edge.
    [[nodiscard]] float distance(Vec2 p) const {
        const Vec2 q = local(p);
        // How far past each side the point is, or 0 if it is not past it.
        const float outX = std::max(std::abs(q.x) - half_.x, 0.0F);
        const float outY = std::max(std::abs(q.y) - half_.y, 0.0F);
        return std::hypot(outX, outY);
    }

    // Like distance(), but a point inside the box gets a negative value:
    // minus its distance to the nearest edge.
    [[nodiscard]] float signedDistance(Vec2 p) const {
        const Vec2 q = local(p);
        // How far past each side the point is. A negative value means it is
        // that far inside.
        const float pastX = std::abs(q.x) - half_.x;
        const float pastY = std::abs(q.y) - half_.y;
        if (pastX <= 0.0F && pastY <= 0.0F) {
            // Inside. The nearest edge is the one the point is least inside.
            return std::max(pastX, pastY);
        }
        return std::hypot(std::max(pastX, 0.0F), std::max(pastY, 0.0F));
    }

    [[nodiscard]] Vec2 half() const { return half_; }

private:
    Vec2 center_;
    Vec2 half_; // never negative
    float cos_;
    float sin_;
};

// True if a polygon and a box touch.
//
// A footprint can be concave (an L or a U). A test made for convex shapes
// only would call the empty corner of an L solid. So this test works for any
// simple polygon. Two shapes touch in one of two ways:
// 1. Their outlines cross or touch.
// 2. One lies wholly inside the other.
bool touchesBox(const SolidPolygon& solid, const BoxFrame& frame,
                const std::array<Vec2, 4>& corners, const GrowingBox& bounds) {
    if (!solid.box.overlaps(bounds)) {
        return false; // cheap: the bounding boxes miss
    }
    const std::span<const Vec2> ring = solid.ring;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = ring[i];
        const Vec2 b = ring[(i + 1) % ring.size()];
        // Most edges of a big building are far from the box. Skip them with
        // a cheap box test before the slower exact one.
        GrowingBox edgeBox;
        edgeBox.add(a);
        edgeBox.add(b);
        if (!edgeBox.overlaps(bounds)) {
            continue;
        }
        for (std::size_t k = 0; k < corners.size(); ++k) {
            const Vec2 c = corners[k];
            const Vec2 d = corners[(k + 1) % corners.size()];
            if (distanceBetweenSegments(a, b, c, d) <= 0.0F) {
                return true; // case 1: the outlines meet
            }
        }
    }
    // The outlines do not meet. So each shape is wholly inside the other or
    // wholly outside it, and one point of each is enough to tell which.
    return frame.distance(ring[0]) <= 0.0F || insidePolygon(ring, corners[0]);
}

// A straight line that starts at `from` and runs `length` meters along the
// unit vector `along`. A place on it is one number: meters from the start.
struct Line {
    Vec2 from;
    Vec2 along;
    float length = 0.0F;

    [[nodiscard]] Vec2 at(float meters) const { return add(from, scaled(along, meters)); }
};

// A part of a Line that is inside a solid, in meters from its start.
struct Stretch {
    float begin = 0.0F;
    float end = 0.0F;
};

// A line this close to the edge of a solid only grazes it (see
// CollisionMap::lengthInside()).
constexpr float kGrazeWidth = 0.01F; // meters

// Adds a cut where the line passes right by a corner of a solid's outline (see
// addPiecesInside()). A corner a little farther away than kGrazeWidth gets one
// too, so rounding never loses a cut.
// A cut too many costs a little. Say a line enters a solid at a shallow slant,
// just before a corner. The cut at the corner makes a short piece, and the line
// is less than about 2 cm (2 * kGrazeWidth) deep there. The middle of that piece
// is within kGrazeWidth of the edge, so the piece counts as outside. At a slant
// of 5 degrees, up to 23 cm of the line's length is not counted that way. The
// line is never deeper than those 2 cm there, so no real hole goes unseen.
void cutBesideCorner(const Line& line, Vec2 corner, std::vector<float>& cuts) {
    const Vec2 way = sub(corner, line.from);
    if (std::abs(dot(way, leftOf(line.along))) <= 2.0F * kGrazeWidth) {
        cuts.push_back(dot(way, line.along));
    }
}

// `cuts` are the places where the line crosses a solid's outline. Between two
// cuts, the line is all inside or all outside, so its middle tells which.
// The middle itself may lie right on the outline, and there the answer could be
// either one. So this asks on both sides of the line, kGrazeWidth away. On an
// outline, one of the two is outside. Each piece where both are inside goes
// into `stretches`.
// An inner corner of a solid (as in an L) can lie right beside the line. There
// one side is outside, even deep inside the building. So `cuts` must hold those
// places too (see cutBesideCorner()). Then the corner is at the end of two
// pieces, and never beside the middle of one.
template <class IsInside>
void addPiecesInside(const Line& line, std::vector<float> cuts, IsInside isInside,
                     std::vector<Stretch>& stretches) {
    cuts.push_back(0.0F);
    cuts.push_back(line.length);
    std::ranges::sort(cuts);
    const Vec2 toSide = scaled(leftOf(line.along), kGrazeWidth);
    for (std::size_t i = 0; i + 1 < cuts.size(); ++i) {
        const float begin = std::clamp(cuts[i], 0.0F, line.length);
        const float end = std::clamp(cuts[i + 1], 0.0F, line.length);
        if (!(end > begin)) {
            continue;
        }
        const Vec2 middle = line.at((begin + end) / 2.0F);
        if (isInside(add(middle, toSide)) && isInside(sub(middle, toSide))) {
            stretches.push_back({begin, end});
        }
    }
}

void addStretchesInside(const SolidPolygon& solid, const Line& line,
                        std::vector<Stretch>& stretches) {
    const std::span<const Vec2> ring = solid.ring;
    const Vec2 left = leftOf(line.along);
    std::vector<float> cuts;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const Vec2 a = sub(ring[i], line.from);
        const Vec2 b = sub(ring[(i + 1) % ring.size()], line.from);
        // How far each end of the edge is to the left of the line. The edge
        // crosses the line if one end is on the left and the other is not.
        // An end that is exactly on the line counts as "not left" for both of
        // its edges. So a corner on the line is never counted by half.
        const float sideA = dot(a, left);
        const float sideB = dot(b, left);
        if ((sideA > 0.0F) != (sideB > 0.0F)) {
            const float part = sideA / (sideA - sideB); // the way from a to b
            cuts.push_back(dot(lerp(a, b, part), line.along));
        }
        cutBesideCorner(line, ring[i], cuts);
    }
    addPiecesInside(
        line, std::move(cuts), [ring](Vec2 p) { return insidePolygon(ring, p); }, stretches);
}

void addStretchesInside(const SolidCircle& solid, const Line& line,
                        std::vector<Stretch>& stretches) {
    // The line comes closest to the center at `middle`, `off` meters away.
    // Pythagoras gives how far before and after it the circle's edge is.
    const Vec2 center = sub(solid.center, line.from);
    const float middle = dot(center, line.along);
    const float off = dot(center, leftOf(line.along));
    const float halfSquared = (solid.radius * solid.radius) - (off * off);
    if (!(halfSquared > 0.0F)) {
        return; // the line misses the circle, or just touches it
    }
    const float half = std::sqrt(halfSquared);
    const float begin = std::clamp(middle - half, 0.0F, line.length);
    const float end = std::clamp(middle + half, 0.0F, line.length);
    if (end > begin) {
        stretches.push_back({begin, end});
    }
}

// The length of all stretches together. Where some overlap, that part counts
// once. After the sort, each stretch only adds what lies past the ones
// before it.
float coveredLength(std::vector<Stretch>& stretches) {
    std::ranges::sort(stretches, {}, &Stretch::begin);
    float covered = 0.0F;
    float reached = 0.0F;
    for (const Stretch& stretch : stretches) {
        const float begin = std::max(stretch.begin, reached);
        if (stretch.end > begin) {
            covered += stretch.end - begin;
            reached = stretch.end;
        }
    }
    return covered;
}

} // namespace

std::array<Vec2, 4> boxCorners(const TurnedBox& box) {
    const BoxFrame frame(box);
    const Vec2 h = frame.half();
    // Back right, front right, front left, back left: counter-clockwise.
    return {frame.world({-h.x, -h.y}), frame.world({h.x, -h.y}), frame.world({h.x, h.y}),
            frame.world({-h.x, h.y})};
}

float distanceToBox(Vec2 point, const TurnedBox& box) {
    if (!isFinite(point) || !isFiniteBox(box)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return BoxFrame(box).distance(point);
}

float signedDistanceToBox(Vec2 point, const TurnedBox& box) {
    if (!isFinite(point) || !isFiniteBox(box)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return BoxFrame(box).signedDistance(point);
}

Vec2 nearestOnBox(Vec2 point, const TurnedBox& box) {
    if (!isFinite(point) || !isFiniteBox(box)) {
        constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
        return {kNaN, kNaN};
    }
    // In the box's own frame the box is not turned. There the nearest point
    // is the point pushed back inside, one axis at a time.
    const BoxFrame frame(box);
    const Vec2 q = frame.local(point);
    const Vec2 h = frame.half();
    return frame.world({std::clamp(q.x, -h.x, h.x), std::clamp(q.y, -h.y, h.y)});
}

bool circleTouchesBox(Vec2 center, float radius, const TurnedBox& box) {
    // A negative radius becomes 0. A NaN radius stays NaN: std::max returns
    // its first argument when neither one is less than the other, and every
    // compare with NaN is false. The test below catches the NaN.
    radius = std::max(radius, 0.0F);
    // Written as "not farther than" on purpose. Every compare with NaN is
    // false, so a NaN distance or radius gives true: touching.
    return !(distanceToBox(center, box) > radius);
}

namespace {

// How far a box reaches along a direction: the smallest and the largest
// "shadow" its corners cast on that direction.
struct Shadow {
    float min = 0.0F;
    float max = 0.0F;
};

Shadow shadowAlong(const std::array<Vec2, 4>& corners, Vec2 direction) {
    constexpr float kInf = std::numeric_limits<float>::infinity();
    Shadow shadow{.min = kInf, .max = -kInf};
    for (const Vec2 c : corners) {
        const float along = (c.x * direction.x) + (c.y * direction.y);
        shadow.min = std::min(shadow.min, along);
        shadow.max = std::max(shadow.max, along);
    }
    return shadow;
}

} // namespace

bool boxTouchesBox(const TurnedBox& a, const TurnedBox& b) {
    const std::array<Vec2, 4> cornersA = boxCorners(a);
    const std::array<Vec2, 4> cornersB = boxCorners(b);
    const std::array<Vec2, 4> directions{{
        {std::cos(a.heading), std::sin(a.heading)},
        {-std::sin(a.heading), std::cos(a.heading)},
        {std::cos(b.heading), std::sin(b.heading)},
        {-std::sin(b.heading), std::cos(b.heading)},
    }};
    return std::ranges::none_of(directions, [&](Vec2 direction) {
        const Shadow shadowA = shadowAlong(cornersA, direction);
        const Shadow shadowB = shadowAlong(cornersB, direction);
        // A gap on this direction. Every compare with NaN is false, so a
        // broken box never shows a gap and counts as touching.
        return shadowA.max < shadowB.min || shadowB.max < shadowA.min;
    });
}

CollisionMap::CollisionMap(Vec2 boundsMin, Vec2 boundsMax)
    : boundsMin_(boundsMin), boundsMax_(boundsMax),
      grid_(GrowingBox{boundsMin, boundsMax}, kCellSize) {
}

void CollisionMap::addPolygon(std::span<const Vec2> ring) {
    if (ring.size() < 3 || !std::ranges::all_of(ring, isFinite)) {
        return;
    }
    SolidPolygon solid;
    solid.ring.assign(ring.begin(), ring.end());
    // triangulate() needs a counter-clockwise ring. The map file promises
    // that, but a bad file could break the promise.
    if (signedArea2(solid.ring) < 0.0F) {
        std::ranges::reverse(solid.ring);
    }
    solid.box = boxOf(solid.ring);

    // List the polygon in every cell its box touches. A polygon outside the
    // bounds goes into the nearest edge cells, so it is still found.
    const std::size_t index = polygons_.size();
    grid_.forCells(solid.box, [index](Cell& cell) { cell.polygons.push_back(index); });
    polygons_.push_back(std::move(solid));
}

void CollisionMap::addCircle(Vec2 center, float radius) {
    if (!isFinite(center) || !std::isfinite(radius) || !(radius > 0.0F)) {
        return;
    }
    const SolidCircle solid{center, radius};
    const std::size_t index = circles_.size();
    grid_.forCells(boxOf(solid), [index](Cell& cell) { cell.circles.push_back(index); });
    circles_.push_back(solid);
}

int CollisionMap::closeNarrowGaps(float width) {
    if (!std::isfinite(width) || !(width > 0.0F)) {
        return 0;
    }
    // Every face: the edges of each polygon, then the city edge. The city
    // edge is solid outside the bounds, so its faces go clockwise around
    // them. Then the free side, on the right of each face, is the city.
    std::vector<Face> faces;
    for (const SolidPolygon& solid : polygons_) {
        const std::span<const Vec2> ring = solid.ring;
        for (std::size_t i = 0; i < ring.size(); ++i) {
            faces.push_back({ring[i], ring[(i + 1) % ring.size()]});
        }
    }
    const Vec2 lo = boundsMin_;
    const Vec2 hi = boundsMax_;
    faces.push_back({lo, {lo.x, hi.y}});
    faces.push_back({{lo.x, hi.y}, hi});
    faces.push_back({hi, {hi.x, lo.y}});
    faces.push_back({{hi.x, lo.y}, lo});

    // List each face in every grid cell its box touches. Two faces closer
    // than `width` then share a cell of one face's box grown by `width`.
    const auto boxOfFace = [&faces](std::size_t i) {
        GrowingBox box;
        box.add(faces[i].a);
        box.add(faces[i].b);
        return box;
    };
    GridIndex<std::vector<std::size_t>> grid(GrowingBox{lo, hi}, kFaceCellSize);
    for (std::size_t i = 0; i < faces.size(); ++i) {
        grid.forCells(boxOfFace(i), [i](std::vector<std::size_t>& cell) { cell.push_back(i); });
    }

    // Check each pair of nearby faces once: face i checks only the faces
    // after it. A face can sit in several of i's cells, so lastCheckedBy
    // remembers which face checked it last, and skips a repeat.
    std::vector<std::vector<Vec2>> fills;
    std::vector<std::size_t> lastCheckedBy(faces.size(), faces.size());
    for (std::size_t i = 0; i < faces.size(); ++i) {
        grid.forCells(boxOfFace(i).grown(width), [&](const std::vector<std::size_t>& cell) {
            for (const std::size_t j : cell) {
                if (j <= i || lastCheckedBy[j] == i) {
                    continue;
                }
                lastCheckedBy[j] = i;
                std::vector<Vec2> fill = gapFill(faces[i], faces[j], width);
                if (!fill.empty()) {
                    fills.push_back(std::move(fill));
                }
            }
        });
    }
    // Add the fills only now. Added during the search, their own faces
    // would be checked against the faces they fill, which is no use.
    for (const std::vector<Vec2>& fill : fills) {
        addPolygon(fill);
    }
    return static_cast<int>(fills.size());
}

bool CollisionMap::overlaps(Vec2 center, float radius) const {
    if (!isFinite(center)) {
        return true;
    }
    // A negative or NaN radius becomes 0. The test is written as "not above
    // 0" on purpose: every compare with NaN is false, so NaN lands here too.
    // (std::max(radius, 0.0F) would not work: it returns its first argument
    // when neither is less than the other, so it would keep the NaN.)
    if (!(radius > 0.0F)) {
        radius = 0.0F;
    }

    // The city edge: everything outside the bounds is solid.
    if (center.x - radius <= boundsMin_.x || center.x + radius >= boundsMax_.x ||
        center.y - radius <= boundsMin_.y || center.y + radius >= boundsMax_.y) {
        return true;
    }

    // Check only the solids listed in the cells the circle's box touches.
    // A solid can be listed in more than one of them, so the same solid may
    // be checked twice. That is fine for a yes-or-no answer.
    const GrowingBox query = GrowingBox{center, center}.grown(radius);
    bool hit = false;
    grid_.forCells(query, [&](const Cell& cell) {
        if (hit) {
            return; // already found one: skip the rest
        }
        hit = std::ranges::any_of(cell.polygons, [&](std::size_t i) {
            return touchesPolygon(polygons_[i], center, radius);
        });
        hit = hit || std::ranges::any_of(cell.circles, [&](std::size_t i) {
                  return touchesCircle(circles_[i], center, radius);
              });
    });
    return hit;
}

bool CollisionMap::overlapsBox(const TurnedBox& box, SolidFilter filter) const {
    if (!isFiniteBox(box)) {
        return true;
    }
    const std::array<Vec2, 4> corners = boxCorners(box);
    const GrowingBox bounds = boxOf(corners);

    // The city edge. A box reaches farthest out at a corner, so its bounding
    // box reaches the edge exactly when the box itself does.
    if (bounds.min.x <= boundsMin_.x || bounds.max.x >= boundsMax_.x ||
        bounds.min.y <= boundsMin_.y || bounds.max.y >= boundsMax_.y) {
        return true;
    }

    // Like overlaps(): check only the solids listed in the cells that the
    // box's bounds touch.
    const BoxFrame frame(box);
    // Every circle is a trunk or a pole, and those do not stop a car.
    const bool withCircles = filter == SolidFilter::All;
    bool hit = false;
    grid_.forCells(bounds, [&](const Cell& cell) {
        if (hit) {
            return; // already found one: skip the rest
        }
        hit = std::ranges::any_of(cell.polygons, [&](std::size_t i) {
            return touchesBox(polygons_[i], frame, corners, bounds);
        });
        if (!hit && withCircles) {
            hit = std::ranges::any_of(cell.circles, [&](std::size_t i) {
                const SolidCircle& circle = circles_[i];
                return boxOf(circle).overlaps(bounds) &&
                       frame.distance(circle.center) <= circle.radius;
            });
        }
    });
    return hit;
}

float CollisionMap::lengthInside(Vec2 from, Vec2 to) const {
    const Vec2 way = sub(to, from);
    const float length = lengthOf(way);
    // If an end is not finite, neither is the length.
    if (!std::isfinite(length)) {
        return std::numeric_limits<float>::quiet_NaN();
    }
    if (!(length > 0.0F)) {
        return 0.0F;
    }
    const Line line{.from = from, .along = scaled(way, 1.0F / length), .length = length};
    std::vector<Stretch> stretches;

    // The city edge: everything outside the bounds is solid. The line can
    // cross it only at the four lines that the bounds lie on. It crosses one
    // if its two ends lie on different sides. Then a and b differ, so the
    // division below is never by zero.
    std::vector<float> cuts;
    const auto cutAt = [&cuts, length](float a, float b, float side) {
        if ((a < side) != (b < side)) {
            cuts.push_back((side - a) / (b - a) * length);
        }
    };
    cutAt(from.x, to.x, boundsMin_.x);
    cutAt(from.x, to.x, boundsMax_.x);
    cutAt(from.y, to.y, boundsMin_.y);
    cutAt(from.y, to.y, boundsMax_.y);
    // No cutBesideCorner() here: right by a corner of the city, the line crosses
    // at least one of those four lines, so it has a cut there already.
    const GrowingBox city{boundsMin_, boundsMax_};
    addPiecesInside(
        line, std::move(cuts), [&city](Vec2 p) { return !city.contains(p); }, stretches);

    // As in overlapsBox(), check only the solids listed in the cells that the
    // line's box touches. A solid listed in several cells is checked again,
    // but coveredLength() counts each meter only once.
    GrowingBox bounds;
    bounds.add(from);
    bounds.add(to);
    grid_.forCells(bounds, [&](const Cell& cell) {
        for (const std::size_t i : cell.polygons) {
            if (polygons_[i].box.overlaps(bounds)) {
                addStretchesInside(polygons_[i], line, stretches);
            }
        }
        for (const std::size_t i : cell.circles) {
            addStretchesInside(circles_[i], line, stretches);
        }
    });
    return coveredLength(stretches);
}

CollisionMap makeCollisionMap(const CityMap& map, const CityProps& props) {
    CollisionMap solids(map.city.boundsMin, map.city.boundsMax);
    for (const MapBuilding& building : map.buildings) {
        solids.addPolygon(building.footprint);
    }
    for (const GardenWall& wall : props.walls) {
        // A wall with no length has no box. The renderer skips it too.
        if (std::hypot(wall.b.x - wall.a.x, wall.b.y - wall.a.y) > 0.0F) {
            solids.addPolygon(wallOutline(wall));
        }
    }
    for (const Plant& plant : props.plants) {
        // A plant with no trunk gets radius 0, which addCircle() ignores.
        // So bushes and bougainvillea stay walk-through.
        solids.addCircle(plant.position, trunkWidth(plant.kind) / 2.0F);
    }
    for (const StreetLamp& lamp : props.lamps) {
        solids.addCircle(lamp.foot, kLampPoleWidth / 2.0F);
    }
    solids.closeNarrowGaps();
    return solids;
}

CityColliders addCityColliders(PhysicsWorld& physics, const CollisionMap& solids) {
    CityColliders result;
    result.body = physics.addStaticBody();

    for (const SolidPolygon& solid : solids.polygons()) {
        const std::vector<std::uint32_t> indices = triangulate(solid.ring);
        for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
            const std::array<Vec2, 3> triangle{solid.ring[indices[i]], solid.ring[indices[i + 1]],
                                               solid.ring[indices[i + 2]]};
            if (physics.addPolygonShape(result.body, triangle)) {
                ++result.triangleShapes;
            } else {
                ++result.skippedSlivers;
            }
        }
    }
    for (const SolidCircle& circle : solids.circles()) {
        // addCircle() already checked the radius, so this always succeeds.
        // Every circle is a trunk or a pole, so cars drive through it.
        if (physics.addCircleShape(result.body, circle.center, circle.radius, kPropCategory)) {
            ++result.circleShapes;
        }
    }

    // The city edge: four boxes just outside the bounds. The north and south
    // boxes reach past the corners, so there is no gap to slip through.
    // These are boxes, not one-sided lines, so a body that ends up inside
    // one is still pushed out.
    const Vec2 lo = solids.boundsMin();
    const Vec2 hi = solids.boundsMax();
    const Vec2 middle{(lo.x + hi.x) / 2.0F, (lo.y + hi.y) / 2.0F};
    const float halfThick = kCityEdgeThickness / 2.0F;
    const float halfWidth = ((hi.x - lo.x) / 2.0F) + kCityEdgeThickness;
    const float halfDepth = ((hi.y - lo.y) / 2.0F) + kCityEdgeThickness;
    physics.addBoxShape(result.body, {middle.x, hi.y + halfThick}, {halfWidth, halfThick});
    physics.addBoxShape(result.body, {middle.x, lo.y - halfThick}, {halfWidth, halfThick});
    physics.addBoxShape(result.body, {hi.x + halfThick, middle.y}, {halfThick, halfDepth});
    physics.addBoxShape(result.body, {lo.x - halfThick, middle.y}, {halfThick, halfDepth});
    return result;
}

} // namespace haganav::core
