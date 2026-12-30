#pragma once

// Air vertical coefficients.
// kU and kV come from analysis/model_check.py; hover_trim checks them and kH in a hold.
// uLift, uEq and uClimb stay on StickCalibration (liftoffThrottle, stopClimbThrottle, climbOutThrottle).
//
//   vdot = kU * (u - uEq) - kV * v
// kH is the height gain of the hold law (control/AltitudeHold.hpp).
struct VerticalDynamics {
    double kU = 0.0;
    double kV = 0.0;
    double kH = 0.0;
};
