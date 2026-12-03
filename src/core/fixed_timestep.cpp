#include "core/fixed_timestep.hpp"

#include <algorithm>
#include <cmath>

namespace haganav::core {

FixedTimestep::FixedTimestep(double stepSeconds, int maxStepsPerFrame)
    : stepSeconds_(stepSeconds > 0.0 ? stepSeconds : kSimStepSeconds),
      maxStepsPerFrame_(std::max(1, maxStepsPerFrame)) {
}

int FixedTimestep::advance(double frameSeconds) {
    if (!std::isfinite(frameSeconds) || frameSeconds < 0.0) {
        frameSeconds = 0.0;
    }
    accumulator_ += frameSeconds;

    int steps = 0;
    while (accumulator_ >= stepSeconds_ && steps < maxStepsPerFrame_) {
        accumulator_ -= stepSeconds_;
        ++steps;
    }

    // If a frame took very long (a breakpoint, a window drag), we hit the cap.
    // We throw away the extra whole steps instead of trying to catch up later.
    // Catching up would make the next frame slow too: the "spiral of death".
    if (accumulator_ >= stepSeconds_) {
        accumulator_ = std::fmod(accumulator_, stepSeconds_);
    }
    return steps;
}

double FixedTimestep::alpha() const {
    return std::clamp(accumulator_ / stepSeconds_, 0.0, 1.0 - 1e-9);
}

} // namespace haganav::core
