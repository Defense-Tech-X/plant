#pragma once

#include "model/StickCalibration.hpp"
#include "model/VerticalDynamics.hpp"

#include <cstdint>

// Error poles of the observer at -kObserverPolePerSecond. Offline on 34 flights (S4,
// analysis/observer_check.py): speed error at hover 0.30 px/s against 0.47 of the estimator's own
// speed, cloud-to-cloud jitter 0.15 px/s against 0.68.
inline constexpr double kObserverPolePerSecond = 3.0;

struct VerticalEstimate {
    bool valid = false;
    double heightPx = 0.0;
    double speedPxPerSecond = 0.0;
    // Acceleration the model misses (a wrong u_eq), px/s^2.
    double disturbance = 0.0;
};

// Speed observer of the vertical model: the height is measured, the speed is estimated.
//   h' = v,  v' = kU*(u - uEq) - kV*v + d,  d' = 0,  corrected by the measured height.
// d takes up a constant acceleration the model misses, so it does not bias the speed; the hold law
// cancels it.
// Mirrors analysis/vertical/observer.py.
class VerticalObserver {
public:
    void reset() { *this = VerticalObserver{}; }

    // One report of the visual channel at timestampUs with the throttle in force now, less
    // what a tilted drone needs of it (control/TiltLift.hpp). The throttle
    // of the previous report, held since, moves the model forward; a valid height corrects it.
    // Starts at the first valid height with the speed measured there: a drone seen for the first time
    // on its takeoff is already climbing.
    void update(
        uint64_t timestampUs,
        bool heightValid,
        double heightPx,
        double measuredSpeedPxPerSecond,
        double throttle,
        const StickCalibration& sticks,
        const VerticalDynamics& vertical);

    const VerticalEstimate& estimate() const { return estimate_; }

private:
    VerticalEstimate estimate_;
    uint64_t lastUs_ = 0;
    double previousThrottle_ = 0.0;
};
