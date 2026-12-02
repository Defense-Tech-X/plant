#pragma once

// Air vertical coefficients.
// throttle_step supplies kU and kV. hover_trim supplies kH.
// uEq and uLift stay on StickCalibration (stopClimbThrottle, liftoffThrottle).
//
//   vdot = kU * (u - uEq) - kV * v
//   u    = uEq - (kH / kU) * (h - hRef) - (kV / kU) * v
struct VerticalDynamics {
    double kU = 0.0;
    double kV = 0.0;
    double kH = 0.0;
};
