#pragma once

// Where AI cars and pedestrians appear, and when they leave (#186).
//
// They live only in a ring around the player. New ones appear in the ring,
// out of sight. Ones that wander too far away are removed. So the city
// never runs more of them than the ring holds, wherever the player goes.
//
// The code works on plain polylines (lists of points). Traffic passes its
// lanes and pedestrians pass their sidewalk lines, so both share it.
//
// This is pure logic with no raylib.

#include "core/art/mulberry32.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/math.hpp"

#include <cstddef>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace haganav::core {

// The game window is 1280 x 800, so the view is 16:10 (width / height).
inline constexpr float kSpawnViewAspect = 16.0F / 10.0F;

// pick() tries this many spots before it gives up.
inline constexpr int kSpawnPickTries = 16;

// The sampler sorts line pieces into square grid cells this wide, in
// meters. No piece is longer than one cell.
inline constexpr float kSpawnGridCellSize = 32.0F;

// How far a straight-down camera `cameraDistance` meters up sees: the
// distance from the screen center to a screen corner, on the ground.
// It is about 1.01 * cameraDistance. A distance that is not finite counts
// as the closest zoom (kCameraMinDistance).
[[nodiscard]] float viewRadius(float cameraDistance);

// Three distances from the player, in meters.
struct SpawnRing {
    float inner = 0.0F;   // spawn no closer than this to the player
    float outer = 0.0F;   // spawn no farther than this
    float despawn = 0.0F; // remove anything farther than this
};

// Where things appear and leave in one step: around `center`, the camera
// focus, for a camera `cameraDistance` meters up. The camera focus is part
// of the simulation, so this stays deterministic. It is the center of the
// view, so even the driving camera, which looks ahead of the car, never
// sees a person or a car appear. Pedestrians and traffic both use it.
struct SpawnView {
    Vec2 center;
    float cameraDistance = 0.0F;
};

// The ring for AI cars, for a camera `cameraDistance` meters up. Use the
// world's camera distance: it is part of the simulation state, so the ring
// stays deterministic.
//   inner = clamp(viewRadius + 20, 70, 300), outer = inner + 80,
//   despawn = outer + 30.
// At the 45 m start zoom that is 70, 150 and 180 m.
[[nodiscard]] SpawnRing trafficRing(float cameraDistance);

// The ring for pedestrians. They are slower and smaller than cars, so the
// ring is tighter.
//   inner = clamp(viewRadius + 10, 55, 300), outer = inner + 45,
//   despawn = outer + 20.
// At the 45 m start zoom that is about 55, 100 and 120 m.
[[nodiscard]] SpawnRing pedestrianRing(float cameraDistance);

// A spot picked on one of the lines.
struct SpawnSpot {
    std::size_t line = 0; // which polyline
    float station = 0.0F; // meters along it, from its first point
    Vec2 point;
    Vec2 direction; // unit vector along the line at that point
};

// Picks random spots on a set of lines, inside a ring around the player.
//
// The constructor copies what it needs from the lines. So the sampler
// does not point into the caller's data, and that data may go away.
class SpawnSampler {
public:
    explicit SpawnSampler(std::span<const std::vector<Vec2>> lines);

    // Picks a spot on the lines at least `inner` and at most `outer` meters
    // from `player`. Longer lines get more picks: every meter of line in the
    // ring is equally likely.
    //
    // `blocked` may say no to a spot, for example one that is too close to
    // another car. An empty `blocked` says yes to every spot.
    //
    // It tries kSpawnPickTries spots, then gives std::nullopt. It also gives
    // std::nullopt when no line reaches the ring. All randomness comes from
    // `rng`, so the same seed gives the same picks.
    [[nodiscard]] std::optional<SpawnSpot> pick(Vec2 player, float inner, float outer,
                                                Mulberry32& rng,
                                                const std::function<bool(Vec2)>& blocked) const;

private:
    // A straight part of one line, at most kSpawnGridCellSize long. Short
    // pieces keep each grid cell's list tight.
    struct Piece {
        Vec2 start;
        Vec2 end;
        Vec2 direction;       // unit vector from start to end
        float length = 0.0F;  // meters
        float station = 0.0F; // meters along the line where the piece starts
        std::size_t line = 0;
    };

    // Each grid cell lists the pieces whose middle point lies in it.
    using Cell = std::vector<std::size_t>;

    // Cuts every segment of every line into pieces. The constructor needs
    // them before it can build the grid, so these helpers are static: they
    // run before the object is complete and use no member.
    [[nodiscard]] static std::vector<Piece> cutIntoPieces(std::span<const std::vector<Vec2>> lines);
    // The box around the middle points of all pieces. It is never empty.
    [[nodiscard]] static GrowingBox middlesBox(std::span<const Piece> pieces);

    std::vector<Piece> pieces_;
    // Every point of a piece lies within this many meters of its middle:
    // half the longest piece.
    float halfLongest_ = 0.0F;
    GridIndex<Cell> grid_;
};

// True when a thing at `at` is farther than `ring.despawn` from `player`,
// so it should be removed. A position that is NaN or infinite also gives
// true: a broken thing should go away.
[[nodiscard]] bool shouldDespawn(Vec2 at, Vec2 player, const SpawnRing& ring);

} // namespace haganav::core
