#pragma once

#include "model/HorizontalDynamics.hpp"

#include <cstdint>
#include <deque>

// The tilt along an axis that the sticks sent should have given the drone by now: the first line of
// HorizontalDynamics, run on.
class StickTilt {
public:
    void reset() { *this = StickTilt{}; }

    // To the picture at nowUs. `stick` has been in force since the picture before.
    void advance(uint64_t nowUs, uint16_t stick, const HorizontalDynamics& axis);

    double degrees() const { return degrees_; }

private:
    struct SentStick {
        uint64_t sinceUs = 0;
        uint16_t stick = 0;
    };

    double commandAt(uint64_t actsUs, const HorizontalDynamics& axis);

    double degrees_ = 0.0;
    std::deque<SentStick> sent_;
    uint64_t lastUs_ = 0;
};
