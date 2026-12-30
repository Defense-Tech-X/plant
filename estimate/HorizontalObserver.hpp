#pragma once

#include "model/HorizontalDynamics.hpp"

#include <cstdint>
#include <deque>

struct HorizontalEstimate {
    bool valid = false;
    // The model's tilt along the axis, degrees.
    double tiltDegrees = 0.0;
    double placePx = 0.0;
    double speedPxPerSecond = 0.0;
    // Acceleration the model misses (a wind, a wrong kA), px/s^2.
    double disturbance = 0.0;
};

// The horizontal twin of VerticalObserver, one per axis: the place is measured, the speed is estimated.
//   tilt from the sticks sent, x' = v, v' = kA*(tilt + trim) - kX*v + d, d' = 0, corrected by the measured place.
class HorizontalObserver {
public:
    void reset() { *this = HorizontalObserver{}; }

    // One picture that arrived at nowUs with the axis' stick in force now. Starts at the first
    // measured place with zero speed.
    void update(uint64_t nowUs, bool placeValid, double placePx, uint16_t stick, const HorizontalDynamics& axis);

    const HorizontalEstimate& estimate() const { return estimate_; }

private:
    struct SentStick {
        uint64_t sinceUs = 0;
        uint16_t stick = 0;
    };

    void advanceTo(uint64_t nowUs, const HorizontalDynamics& axis);
    double tiltCommandAt(uint64_t actsUs, const HorizontalDynamics& axis);

    HorizontalEstimate estimate_;
    std::deque<SentStick> sent_;
    uint64_t lastUs_ = 0;
};
