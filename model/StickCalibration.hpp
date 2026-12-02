#pragma once

// Throttle operating points measured by throttle_step (see calibrate/README.md).
struct StickCalibration {
    // u_lift: throttle where the drone resting on the ground starts to climb.
    double liftoffThrottle = 0.0;
    // u_eq: throttle where the climb in the air stops; hover_trim holds around it.
    double stopClimbThrottle = 0.0;
};
