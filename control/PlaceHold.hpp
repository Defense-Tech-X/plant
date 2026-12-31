#pragma once

#include "control/TiltStick.hpp"
#include "estimate/HorizontalObserver.hpp"
#include "model/HorizontalDynamics.hpp"

#include <algorithm>
#include <cstdint>

// Where the drone should be along an axis: a point of a moving reference, px from the takeoff.
struct HorizontalReference {
    double placePx = 0.0;
    double speedPxPerSecond = 0.0;
    double accelerationPxPerSecond2 = 0.0;
};

// Enough against gusts of 17 px/s^2.
inline constexpr double kTiltLimitDegrees = 25.0;
// The camera looks up from the drone: with the nose higher than this the ground leaves the picture and
// too few points are left to see the place by.
inline constexpr double kNoseUpLimitDegrees = 20.0;

// The tilt follows the stick with a lag; a command that overshoots what the tilt still lacks this many
// times makes it follow faster. It buys the hold law its margin.
inline constexpr double kTiltLead = 1.8;

// Shares of kPlace and kSpeed near the place the model expects. The law mostly damps the speed there and
// draws the drone to its place gently: the full gains would answer the errors of the picture with tilts.
inline constexpr double kPlaceNear = 0.33;
inline constexpr double kSpeedNear = 0.77;

inline double shareAt(double departure, double shareNear) {
    return shareNear + (1.0 - shareNear) * departure;
}

inline double heldTilt(double tiltDegrees, HorizontalAxis along) {
    const double back = along == HorizontalAxis::Forward ? kNoseUpLimitDegrees : kTiltLimitDegrees;
    return std::clamp(tiltDegrees, -back, kTiltLimitDegrees);
}

// The push that moves the drone along the reference if the model is right:
//   a_ref + kX*v_ref
inline double pushAlong(const HorizontalDynamics& axis, const HorizontalReference& reference) {
    return reference.accelerationPxPerSecond2 + axis.kX * reference.speedPxPerSecond;
}

inline double tiltOfPush(double pushPxPerSecond2, const HorizontalDynamics& axis, HorizontalAxis along) {
    return heldTilt(pushPxPerSecond2 / axis.kA - axis.trim, along);
}

// The push along the reference plus a correction for the disturbance and for where the drone really is:
//   - d - kPlace*(x - x_ref) - kSpeed*(v - v_ref), both gains by their shares
// The stick acts delayS later and the push comes responseS() later. So `estimate` is the forecast of
// the drone for the first moment, `soon` the reference then, and the push of the reference is taken
// from `ahead`, the reference at the second one.
inline uint16_t holdTiltStick(
    const HorizontalDynamics& axis,
    HorizontalAxis along,
    const HorizontalEstimate& estimate,
    const HorizontalReference& soon,
    const HorizontalReference& ahead) {
    const double place = shareAt(estimate.departure, kPlaceNear) * axis.kPlace;
    const double speed = shareAt(estimate.departure, kSpeedNear) * axis.kSpeed;
    const double correction = estimate.disturbance + place * (estimate.placePx - soon.placePx) +
        speed * (estimate.speedPxPerSecond - soon.speedPxPerSecond);
    const double wanted = tiltOfPush(pushAlong(axis, ahead) - correction, axis, along);
    return stickOfTilt(estimate.tiltDegrees + kTiltLead * (wanted - estimate.tiltDegrees), axis);
}
