#include "core/spawn_ring.hpp"

#include "core/camera_rig.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

namespace {

// The rule that turns a view radius into a ring. See trafficRing() and
// pedestrianRing() in the header.
struct RingRule {
    float viewMargin;    // the inner edge sits this far outside the view
    float minInner;      // but never closer to the player than this
    float maxInner;      // and never farther than this
    float band;          // outer - inner: how deep the zone where things appear is
    float despawnMargin; // despawn - outer
};

// Why a despawn margin: a car may appear right at the outer edge. If the
// despawn distance were the outer edge too, one step away would remove it
// at once, and the ring would fill it again. The margin gives it room.
//
// Why a cap on the inner edge: zoomed far out, the view is huge. A ring
// that big would spread the same number of cars thin over a whole city.
// Far zoom is for looking around, so things may pop in at its edge.
constexpr RingRule kTrafficRule{20.0F, 70.0F, 300.0F, 80.0F, 30.0F};
constexpr RingRule kPedestrianRule{10.0F, 55.0F, 300.0F, 45.0F, 20.0F};

// The most pieces one segment is cut into. A broken map might hold a
// segment thousands of kilometers long. Cutting it into 32 m pieces would
// fill the memory. Past this count, the pieces get longer than a cell, and
// the search box grows to match (see halfLongest_).
constexpr float kMaxPiecesPerSegment = 4096.0F;

SpawnRing makeRing(float cameraDistance, const RingRule& rule) {
    const float inner =
        std::clamp(viewRadius(cameraDistance) + rule.viewMargin, rule.minInner, rule.maxInner);
    const float outer = inner + rule.band;
    return {inner, outer, outer + rule.despawnMargin};
}

float distanceBetween(Vec2 a, Vec2 b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

} // namespace

float viewRadius(float cameraDistance) {
    const float distance = std::isfinite(cameraDistance) ? cameraDistance : kCameraMinDistance;
    // The camera looks straight down, so its distance is its height.
    const Vec2 size = groundViewSize(distance, kCameraFovyDegrees, kSpawnViewAspect);
    // Half the diagonal of the seen rectangle.
    return std::hypot(size.x, size.y) / 2.0F;
}

SpawnRing trafficRing(float cameraDistance) {
    return makeRing(cameraDistance, kTrafficRule);
}

SpawnRing pedestrianRing(float cameraDistance) {
    return makeRing(cameraDistance, kPedestrianRule);
}

SpawnSampler::SpawnSampler(std::span<const std::vector<Vec2>> lines)
    : pieces_(cutIntoPieces(lines)), grid_(middlesBox(pieces_), kSpawnGridCellSize) {
    for (std::size_t i = 0; i < pieces_.size(); ++i) {
        const Piece& piece = pieces_[i];
        halfLongest_ = std::max(halfLongest_, piece.length / 2.0F);
        // Each piece goes into one cell only: the one that holds its middle.
        // A box with no size touches exactly that cell.
        const Vec2 middle = lerp(piece.start, piece.end, 0.5F);
        grid_.forCells(GrowingBox{middle, middle}, [i](Cell& cell) { cell.push_back(i); });
    }
}

std::vector<SpawnSampler::Piece>
SpawnSampler::cutIntoPieces(std::span<const std::vector<Vec2>> lines) {
    std::vector<Piece> pieces;
    for (std::size_t line = 0; line < lines.size(); ++line) {
        const std::vector<Vec2>& points = lines[line];
        float station = 0.0F;
        for (std::size_t i = 0; i + 1 < points.size(); ++i) {
            const Vec2 a = points[i];
            const Vec2 b = points[i + 1];
            const float length = distanceBetween(a, b);
            // Skip a segment with no length: it has no direction. Also skip a
            // broken one, with a NaN or infinite point. "!(length > 0)" is
            // true for NaN, because every compare with NaN is false.
            if (!(length > 0.0F) || !std::isfinite(length)) {
                continue;
            }
            const float count =
                std::clamp(std::ceil(length / kSpawnGridCellSize), 1.0F, kMaxPiecesPerSegment);
            const Vec2 direction{(b.x - a.x) / length, (b.y - a.y) / length};
            const auto pieceCount = static_cast<int>(count);
            for (int k = 0; k < pieceCount; ++k) {
                const float t0 = static_cast<float>(k) / count;
                const float t1 = static_cast<float>(k + 1) / count;
                pieces.push_back(Piece{.start = lerp(a, b, t0),
                                       .end = lerp(a, b, t1),
                                       .direction = direction,
                                       .length = length / count,
                                       .station = station + (length * t0),
                                       .line = line});
            }
            station += length;
        }
    }
    return pieces;
}

GrowingBox SpawnSampler::middlesBox(std::span<const Piece> pieces) {
    GrowingBox box;
    for (const Piece& piece : pieces) {
        box.add(lerp(piece.start, piece.end, 0.5F));
    }
    // With no pieces, the box is empty (inside out). A grid needs a real
    // box, so it gets a single point.
    if (box.isEmpty()) {
        return GrowingBox{Vec2{}, Vec2{}};
    }
    return box;
}

std::optional<SpawnSpot> SpawnSampler::pick(Vec2 player, float inner, float outer, Mulberry32& rng,
                                            const std::function<bool(Vec2)>& blocked) const {
    // A broken player position or ring has no spots. This also keeps NaN
    // out of the grid search.
    if (!isFinite(player) || !std::isfinite(inner) || !std::isfinite(outer) || outer < inner) {
        return std::nullopt;
    }

    // Step 1: list the pieces that reach the ring. A piece reaches it when
    // its nearest point is inside the outer edge and its farthest point is
    // outside the inner edge. The farthest point of a straight piece is
    // always one of its two ends.
    //
    // The grid files a piece under its middle. Every point of a piece lies
    // within halfLongest_ of its middle, so the search box grows by that.
    const float reach = outer + halfLongest_;
    const GrowingBox searchBox{{player.x - reach, player.y - reach},
                               {player.x + reach, player.y + reach}};
    std::vector<std::size_t> candidates;
    // runningLength[k] is the total length of candidates 0 to k.
    std::vector<float> runningLength;
    float total = 0.0F;
    grid_.forCells(searchBox, [&](const Cell& cell) {
        for (const std::size_t index : cell) {
            const Piece& piece = pieces_[index];
            const float nearest = distanceBetweenSegments(player, player, piece.start, piece.end);
            const float farthest =
                std::max(distanceBetween(player, piece.start), distanceBetween(player, piece.end));
            if (nearest <= outer && farthest >= inner) {
                total += piece.length;
                candidates.push_back(index);
                runningLength.push_back(total);
            }
        }
    });
    if (candidates.empty()) {
        return std::nullopt;
    }

    for (int attempt = 0; attempt < kSpawnPickTries; ++attempt) {
        // Step 2: pick a piece, weighted by its length. Lay the pieces end to
        // end, throw a dart at a random spot along them, and see which piece
        // it hits. upper_bound finds the first running total past the dart.
        const float dart = rng.nextFloat() * total;
        const auto hit = std::ranges::upper_bound(runningLength, dart);
        // Rounding can make the dart land on the very end. Then no running
        // total is past it, and hit is the end. Use the last piece then.
        const std::size_t k =
            std::min(static_cast<std::size_t>(hit - runningLength.begin()), candidates.size() - 1);
        const Piece& piece = pieces_[candidates[k]];

        // Step 3: a random point on that piece. Part of a piece can lie
        // outside the ring, so check the point. Rejecting a point and
        // trying again keeps every meter of line in the ring equally likely.
        const float t = rng.nextFloat();
        const Vec2 point = lerp(piece.start, piece.end, t);
        const float d = distanceBetween(player, point);
        if (d < inner || d > outer) {
            continue;
        }
        if (blocked && blocked(point)) {
            continue;
        }
        return SpawnSpot{.line = piece.line,
                         .station = piece.station + (t * piece.length),
                         .point = point,
                         .direction = piece.direction};
    }
    return std::nullopt;
}

bool shouldDespawn(Vec2 at, Vec2 player, const SpawnRing& ring) {
    const float dx = at.x - player.x;
    const float dy = at.y - player.y;
    // Compare squared lengths. That skips a square root and gives the same
    // answer. Asking "is it NOT near?" also gives true for NaN, because
    // every compare with NaN is false.
    const bool near = (dx * dx) + (dy * dy) <= ring.despawn * ring.despawn;
    return !near;
}

} // namespace haganav::core
