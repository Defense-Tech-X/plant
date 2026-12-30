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

// Yaw is not controlled yet: it stays at neutral, Angle mode.
inline ControllerStick composeStick(uint16_t throttle, uint16_t pitch, uint16_t roll) {
    ControllerStick stick;
    stick.throttle = throttle;
    stick.yaw = kAxisCenter;
    stick.pitch = pitch;
    stick.roll = roll;
    stick.flightMode = kFlightModeAngle;
    return stick;
}
