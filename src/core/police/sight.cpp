#include "core/police/sight.hpp"

#include <cmath>

namespace haganav::core {

bool canSee(const CollisionMap& solids, Vec2 eye, Vec2 target, float range) {
    // Both tests ask for what must be true, and not for what must be false.
    // Every compare with NaN is false, so a broken value never sees anything.
    // The cheap test comes first: most eyes are too far away.
    return std::hypot(target.x - eye.x, target.y - eye.y) <= range &&
           solids.lengthInside(eye, target) <= 0.0F;
}

} // namespace haganav::core
