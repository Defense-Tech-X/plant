#pragma once

#include <array>
#include <cstddef>

// Ways the drone moves that the picture tells apart. They are estimated together, because one
// solved alone takes the contributions of the others for its own. A new channel is a new entry
// here and its part in the camera pose (Camera.cpp).
enum class MotionChannel : size_t {
    // Places from the takeoff, px of visual height: up, to the right, ahead.
    Height,
    Sideways,
    Forward,
    // Tilts from the level flying drone, degrees: to the right, nose down. In Angle mode they push
    // the drone right and ahead.
    Roll,
    Pitch,
    // The heading, degrees to the right.
    Yaw,
};
inline constexpr std::array kMotionChannels{
    MotionChannel::Height, MotionChannel::Sideways, MotionChannel::Forward, MotionChannel::Roll, MotionChannel::Pitch, MotionChannel::Yaw,
};
using MotionValues = std::array<double, kMotionChannels.size()>;

inline double valueOf(const MotionValues& values, MotionChannel channel) {
    return values[static_cast<size_t>(channel)];
}
inline double& valueOf(MotionValues& values, MotionChannel channel) {
    return values[static_cast<size_t>(channel)];
}

// Where the sticks sent should have tilted the drone by now, degrees.
struct SentTilt {
    double rollDegrees = 0.0;
    double pitchDegrees = 0.0;
};
