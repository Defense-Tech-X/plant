#pragma once

#include "io/ControllerChannel.hpp"

#include <cmath>
#include <cstdint>

// Per-axis command values -> one HID stick report.

inline uint16_t clampAxis(double value) {
    const long rounded = std::lround(value);
    if (rounded < static_cast<long>(kAxisMin)) {
        return kAxisMin;
    }
    if (rounded > static_cast<long>(kAxisMax)) {
        return kAxisMax;
    }
    return static_cast<uint16_t>(rounded);
}

// Only the vertical channel is identified: yaw, pitch and roll stay at neutral, Angle mode.
inline ControllerStick composeStick(uint16_t throttle) {
    ControllerStick stick;
    stick.throttle = throttle;
    stick.yaw = kAxisCenter;
    stick.pitch = kAxisCenter;
    stick.roll = kAxisCenter;
    stick.flightMode = kFlightModeAngle;
    return stick;
}
