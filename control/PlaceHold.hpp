#pragma once

#include "control/TiltStick.hpp"
#include "estimate/HorizontalObserver.hpp"
#include "model/HorizontalDynamics.hpp"

#include <algorithm>
#include <cstdint>

// Where the drone should be along an axis: a point of a moving reference, px from the anchored picture.
struct HorizontalReference {
    double placePx = 0.0;
    double speedPxPerSecond = 0.0;
    double accelerationPxPerSecond2 = 0.0;
};

// The model is measured up to this tilt.
inline constexpr double kTiltLimitDegrees = 3.5;

// The push that moves the drone along the reference if the model is right:
//   a_ref + kX*v_ref
inline double pushAlong(const HorizontalDynamics& axis, const HorizontalReference& reference) {
    return reference.accelerationPxPerSecond2 + axis.kX * reference.speedPxPerSecond;
}

inline uint16_t stickOfPush(double pushPxPerSecond2, const HorizontalDynamics& axis) {
    return stickOfTilt(std::clamp(pushPxPerSecond2 / axis.kA - axis.trim, -kTiltLimitDegrees, kTiltLimitDegrees), axis);
}

// The push along the reference plus a correction for the disturbance and for where the drone really is:
//   - d - kPlace*(x - x_ref) - kSpeed*(v - v_ref)
// The stick acts responseS() later, so the push of the reference is taken from `ahead`, the
// reference that much later than `now`.
inline uint16_t holdTiltStick(
    const HorizontalDynamics& axis,
    const HorizontalEstimate& estimate,
    const HorizontalReference& now,
    const HorizontalReference& ahead) {
    const double correction = estimate.disturbance + axis.kPlace * (estimate.placePx - now.placePx) +
        axis.kSpeed * (estimate.speedPxPerSecond - now.speedPxPerSecond);
    return stickOfPush(pushAlong(axis, ahead) - correction, axis);
}
