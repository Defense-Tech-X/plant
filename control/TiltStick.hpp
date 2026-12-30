#pragma once

#include "control/StickCommand.hpp"
#include "model/HorizontalDynamics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

// The steady tilt a held roll or pitch stick gives in Angle mode, and back.

inline double tiltOfStick(uint16_t stick, const HorizontalDynamics& axis) {
    const double offset = static_cast<double>(stick) - kAxisCenter;
    return axis.kTilt * std::copysign(std::max(std::fabs(offset) - axis.deadZone, 0.0), offset);
}

inline uint16_t stickOfTilt(double tiltDegrees, const HorizontalDynamics& axis) {
    if (tiltDegrees == 0.0) {
        return kAxisCenter;
    }
    const double beyond = tiltDegrees / axis.kTilt;
    return clampAxis(kAxisCenter + beyond + std::copysign(axis.deadZone, beyond));
}
