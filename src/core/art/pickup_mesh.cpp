#include "core/art/pickup_mesh.hpp"

#include "core/art/mulberry32.hpp"
#include "core/map/mesh_helpers.hpp"
#include "core/map/prop_geometry.hpp"
#include "core/map/street_details.hpp"
#include "core/map/street_index.hpp" // distanceToSegment
#include "core/map/sun_shadow.hpp"   // sunShade

#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

namespace haganav::core {

namespace {

constexpr float kBoardWidth = 0.09F;      // how thick the crate's sides look from above
constexpr float kFloorHeight = 0.06F;     // the floor inside the crate
constexpr float kStripeHalfWidth = 0.17F; // half of the stripe across the middle

// One note, much bigger than a real one, or nobody would see it.
constexpr Vec2 kNoteHalfSize{0.34F, 0.17F};
constexpr float kNoteThickness = 0.04F;

// Where a thing stands, and which way it is turned.
struct Placement {
    Vec2 position;
    Vec2 along; // one meter long
};

Placement placementOf(Vec2 position, float heading) {
    return {.position = position, .along = {std::cos(heading), std::sin(heading)}};
}

// An upright box in a thing's own space: x is along the thing, y is to its left.
struct Box {
    Vec2 min;
    Vec2 max;
    float bottom = 0.0F; // meters above the ground
    float top = 0.0F;
};

// Adds the top and the four sides of a box. The sides are shaded like the
// walls of the city, by how they face the sun.
void addBox(MeshData& mesh, const Placement& placement, const Box& box, Rgba color) {
    const Vec2 left = leftOf(placement.along);
    const auto toGround = [&](Vec2 p) {
        return add(placement.position, add(scaled(placement.along, p.x), scaled(left, p.y)));
    };
    // Counter-clockwise seen from above.
    const std::array<Vec2, 4> corners{toGround(box.min), toGround({box.max.x, box.min.y}),
                                      toGround(box.max), toGround({box.min.x, box.max.y})};
    constexpr std::array<Vec2, 4> kNoTexture{};
    addQuad(mesh,
            {groundToRender(corners[0], box.top), groundToRender(corners[1], box.top),
             groundToRender(corners[2], box.top), groundToRender(corners[3], box.top)},
            kNoTexture, color);
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const Vec2 a = corners.at(i);
        const Vec2 b = corners.at((i + 1) % corners.size());
        // The outside is to the right of each edge of a counter-clockwise outline.
        const float shade = sunShade(scaled(leftOf(sub(b, a)), -1.0F));
        addQuad(mesh,
                {groundToRender(a, box.bottom), groundToRender(b, box.bottom),
                 groundToRender(b, box.top), groundToRender(a, box.top)},
                kNoTexture, scaled(color, shade));
    }
}

void addCrate(MeshData& mesh, const WeaponCrate& crate) {
    const Placement placement = placementOf(crate.position, crate.heading);
    constexpr float kEnd = kCrateLength / 2.0F;
    constexpr float kSide = kCrateWidth / 2.0F;
    constexpr float kInnerEnd = kEnd - kBoardWidth;
    constexpr float kInnerSide = kSide - kBoardWidth;
    // The two long sides and the floor are cut in three parts along the crate.
    // The middle parts have the stripe color. So from above, one stripe runs
    // right across the crate, inside it too.
    struct Part {
        float from;
        float to;
        bool stripe;
    };
    constexpr std::array<Part, 3> kParts{{{-kInnerEnd, -kStripeHalfWidth, false},
                                          {-kStripeHalfWidth, kStripeHalfWidth, true},
                                          {kStripeHalfWidth, kInnerEnd, false}}};
    for (const Part& part : kParts) {
        const Rgba side = part.stripe ? kCrateStripe : kCrateWood;
        const Rgba floor = part.stripe ? kCrateStripe : kCrateInside;
        addBox(mesh, placement, {{part.from, -kSide}, {part.to, -kInnerSide}, 0.0F, kCrateHeight},
               side);
        addBox(mesh, placement, {{part.from, kInnerSide}, {part.to, kSide}, 0.0F, kCrateHeight},
               side);
        addBox(mesh, placement,
               {{part.from, -kInnerSide}, {part.to, kInnerSide}, 0.0F, kFloorHeight}, floor);
    }
    addBox(mesh, placement, {{-kEnd, -kSide}, {-kInnerEnd, kSide}, 0.0F, kCrateHeight}, kCrateWood);
    addBox(mesh, placement, {{kInnerEnd, -kSide}, {kEnd, kSide}, 0.0F, kCrateHeight}, kCrateWood);
}

// Three plain notes, spread a little like a fan. The lower ones are darker, so
// from above their edges show, and the stack does not look like one block.
void addCash(MeshData& mesh, Vec2 position) {
    struct Note {
        float turn; // radians
        float shade;
    };
    constexpr std::array<Note, 3> kNotes{{{0.5F, 0.6F}, {0.25F, 0.8F}, {0.0F, 1.0F}}};
    // The bits of the place, read as a whole number. So each stack is turned
    // its own way, and does not turn from frame to frame.
    Mulberry32 random(std::bit_cast<std::uint32_t>(position.x) ^
                      std::rotl(std::bit_cast<std::uint32_t>(position.y), 16));
    const float heading = random.range(0.0F, 2.0F * std::numbers::pi_v<float>);
    float bottom = 0.0F;
    for (const Note& note : kNotes) {
        const float top = bottom + kNoteThickness;
        addBox(mesh, placementOf(position, heading + note.turn),
               {{-kNoteHalfSize.x, -kNoteHalfSize.y}, kNoteHalfSize, bottom, top},
               scaled(kCashColor, note.shade));
        bottom = top;
    }
}

// The direction of the closest street with a sidewalk, in radians.
float streetHeadingAt(const CityMap& map, Vec2 spot) {
    float closest = std::numeric_limits<float>::infinity();
    float heading = 0.0F;
    for (const Road& road : map.roads) {
        if (!(streetStyle(road).sidewalk > 0.0F)) {
            continue;
        }
        for (std::size_t i = 0; i + 1 < road.points.size(); ++i) {
            const Vec2 a = road.points[i];
            const Vec2 b = road.points[i + 1];
            const float distance = distanceToSegment(spot, a, b);
            // Two points in the same place have no direction.
            if (distance < closest && lengthOf(sub(b, a)) > 0.0F) {
                closest = distance;
                heading = std::atan2(b.y - a.y, b.x - a.x);
            }
        }
    }
    return heading;
}

} // namespace

std::vector<WeaponCrate> placeWeaponCrates(const CityMap& map, std::span<const Vec2> spots) {
    std::vector<WeaponCrate> crates;
    crates.reserve(spots.size());
    for (const Vec2 spot : spots) {
        crates.push_back({.position = spot, .heading = streetHeadingAt(map, spot)});
    }
    return crates;
}

MeshData buildPickupMesh(std::span<const WeaponCrate> crates, std::span<const CashDrop> cash,
                         GroundBox view) {
    MeshData mesh;
    if (view.max.y - view.min.y > kMaxPickupViewHeight) {
        return mesh;
    }
    // A broken (NaN) position fails every comparison, so it is never in view.
    const auto inView = [&view](Vec2 at) {
        return overlaps(GroundBox{{at.x - kPickupReach, at.y - kPickupReach},
                                  {at.x + kPickupReach, at.y + kPickupReach}},
                        view);
    };
    for (const WeaponCrate& crate : crates) {
        if (inView(crate.position)) {
            addCrate(mesh, crate);
        }
    }
    for (const CashDrop& drop : cash) {
        if (inView(drop.position)) {
            addCash(mesh, drop.position);
        }
    }
    return mesh;
}

} // namespace haganav::core
