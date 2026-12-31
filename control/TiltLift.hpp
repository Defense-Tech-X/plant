#pragma once

#include "model/VerticalDynamics.hpp"

#include <cmath>
#include <numbers>

// Counts of throttle a tilted drone needs on top of a level one: its thrust leans, its weight does
// not. The weight follows from the push of a tilt: a degree of tilt turns that share of it sideways.
inline double throttleForTilt(
    double rollDegrees, double pitchDegrees, double pushPerDegree, const VerticalDynamics& vertical) {
    constexpr double kRadian = std::numbers::pi / 180.0;
    const double weight = pushPerDegree / kRadian;
    const double upright = std::cos(rollDegrees * kRadian) * std::cos(pitchDegrees * kRadian);
    return weight * (1.0 / upright - 1.0) / vertical.kU;
}
