#pragma once

// Throttle operating points of the vertical channel (see calibrate/README.md), lowest first.
struct StickCalibration {
    // u_lift: the least throttle that lifts the drone off the ground: it floats up ~1 px on its
    // own cushion and goes no higher. Below it the drone does not move. It is where the balance
    // band begins on the ground side; u_eq is the band's middle. Written by throttle_step.
    double liftoffThrottle = 0.0;
    // u_eq: the throttle that holds the drone in free air (the climb stops). From
    // analysis/model_check.py, written by hand.
    double stopClimbThrottle = 0.0;
    // u_climb: the least throttle that takes the drone from the ground up out of its cushion: held,
    // it climbs within ~2 s. The takeoff throttle. Written by hand.
    double climbOutThrottle = 0.0;
};
