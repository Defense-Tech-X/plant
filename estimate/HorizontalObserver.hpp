#pragma once

#include "estimate/Departure.hpp"
#include "estimate/StickTilt.hpp"
#include "model/HorizontalDynamics.hpp"

#include <array>
#include <cstdint>

struct HorizontalEstimate {
    bool valid = false;
    double placePx = 0.0;
    double speedPxPerSecond = 0.0;
    // Acceleration the model misses (a wind, a wrong kA), px/s^2.
    double disturbance = 0.0;
    // The tilt the sticks give at that moment, degrees.
    double tiltDegrees = 0.0;
    // How far the drone has left the place the model expects, 0 to 1 (Departure::strength).
    double departure = 0.0;
};

// Place, speed and disturbance of one axis: a Kalman filter over the model
//   x' = v, v' = kA*(tilt + trim) - kX*v + d, d' = gusts
// and the measured place, x + c*tilt. c is what the inaccuracy of the camera and of the depths adds:
// up to 0.015 px per degree, another one in every flight. A law that took it for a way of the drone
// would swing the drone after its own tilts, so the filter finds c along with the rest.
//
// How fast the filter answers grows with the departure of the drone: near the place the model expects
// the model is believed and the sticks rest, farther off the place seen is.
//
// A place seen well is followed at once; one seen badly, when the drone leans back and loses sight of
// the ground, hardly moves the estimate, which goes on by the tilt sent and the wind known before.
class HorizontalObserver {
public:
    void reset() { *this = HorizontalObserver{}; }

    // One picture that arrived at nowUs with the tilt the sticks give by then. Starts at the first
    // measured place with zero speed. `placeVariance` in px^2.
    void update(
        uint64_t nowUs,
        bool placeValid,
        double placePx,
        double placeVariance,
        double tiltDegrees,
        const HorizontalDynamics& axis);

    const HorizontalEstimate& estimate() const { return estimate_; }

    // Where the drone will be when a stick sent now acts, delayS later: the sticks on their way are
    // known. `tilt` stands at nowUs, `stick` is in force.
    HorizontalEstimate whenStickActs(
        uint64_t nowUs, const StickTilt& tilt, uint16_t stick, const HorizontalDynamics& axis) const;

private:
    static constexpr size_t kStates = 4;
    using Covariance = std::array<std::array<double, kStates>, kStates>;

    void spread(double dt, const HorizontalDynamics& axis);
    void correct(double placePx, double variance, double tiltDegrees, double dt);

    HorizontalEstimate estimate_;
    double placePerDegree_ = 0.0;
    // Of place, speed, disturbance and placePerDegree_.
    Covariance covariance_{};
    Departure departure_;
    uint64_t lastUs_ = 0;
    double lastTiltDegrees_ = 0.0;
};
