#include "core/drawn_height.hpp"

#include <cmath>

namespace haganav::core {

float drawnHeight(float height) {
    if (height <= kFullHeightLimit) {
        return height;
    }
    // Squeeze only the part above the limit, with
    //     squeezed = room * (1 - e^(-extra / room)).
    // Near the limit this grows just like `extra` (its slope is 1), so there
    // is no sudden kink. Further up it bends over. It comes closer and closer
    // to `room` but never passes it. A bigger `extra` always gives a bigger
    // (or, once float runs out of digits, equal) result, so the order of
    // heights is kept.
    constexpr float kRoom = kMaxDrawnHeight - kFullHeightLimit;
    const float extra = height - kFullHeightLimit;
    return kFullHeightLimit + (kRoom * (1.0F - std::exp(-extra / kRoom)));
}

} // namespace haganav::core
