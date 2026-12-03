#pragma once

namespace haganav::core {

// The simulation always runs at this rate, no matter how fast the screen draws.
inline constexpr int kSimHz = 60;
inline constexpr double kSimStepSeconds = 1.0 / kSimHz;

// Turns variable real frame times into a whole number of fixed simulation steps.
//
// Each frame, call advance() with the real time that passed. It returns how many
// fixed steps to run. Time that does not fill a whole step is kept for the next
// frame. alpha() tells the renderer how far we are between the last two steps,
// so it can interpolate and look smooth.
class FixedTimestep {
public:
    explicit FixedTimestep(double stepSeconds = kSimStepSeconds, int maxStepsPerFrame = 8);

    // Adds frameSeconds of real time. Returns the number of sim steps to run now.
    // Negative or non-finite input counts as zero.
    [[nodiscard]] int advance(double frameSeconds);

    // How far we are into the next step, in [0, 1).
    [[nodiscard]] double alpha() const;

    [[nodiscard]] double stepSeconds() const { return stepSeconds_; }

private:
    double stepSeconds_;
    int maxStepsPerFrame_;
    double accumulator_ = 0.0;
};

} // namespace haganav::core
