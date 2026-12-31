#pragma once

#include "model/HorizontalDynamics.hpp"

#include <array>
#include <cstdint>

// How hard a degree of tilt pushes the drone in this flight, px/s^2: HorizontalDynamics::kA in the
// flight's own px. The px are set by the points the takeoff happened to lock on and differ between
// flights by up to 30 %; the drag and the stick do not depend on them.
//
// Every kWindowUs of flight is fitted as x = kA*(response to the tilt) + a constant push + the start
// place and speed, the offline fit of analysis/horizontal/fit.py done on the go. A window tells as much
// about kA as the drone was moved in it, so hovering teaches nothing and the first move already does.
// Only calm air teaches: a drone that holds against a wind leans into every gust, and its tilt then
// seems to push nothing.
class PushLearner {
public:
    static constexpr uint64_t kWindowUs = 6000000;

    void reset() { *this = PushLearner{}; }

    // One measured place with the model's tilt at that moment and the push the model misses.
    void update(
        uint64_t nowUs, double placePx, double tiltDegrees, double disturbance, const HorizontalDynamics& axis);

    // px/s^2 per degree; the model's kA until a window is over.
    double push(const HorizontalDynamics& axis) const;

private:
    // Place responses: to 1 px/s^2 per degree of tilt, to a constant push, to the start speed, and
    // the start place itself.
    static constexpr size_t kTerms = 4;

    void beginWindow(uint64_t nowUs, double disturbance);
    void endWindow();

    uint64_t windowStartUs_ = 0;
    uint64_t lastUs_ = 0;
    std::array<double, kTerms> place_{};
    std::array<double, kTerms> speed_{};
    // Normal equations of the window; the last column is the measured place.
    std::array<std::array<double, kTerms + 1>, kTerms> normal_{};
    double strongestDisturbance_ = 0.0;
    // What the finished windows say of kA: its information and the information times the value.
    double information_ = 0.0;
    double weighted_ = 0.0;
};
