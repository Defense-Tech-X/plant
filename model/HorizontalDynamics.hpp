#pragma once

// The two ways the drone moves over the ground in Angle mode: to the right on the roll stick,
// ahead on the pitch stick.
enum class HorizontalAxis { Sideways, Forward };

// From a stick to the place along its axis.
//   s = stick - center
//   lagS * tilt' = kTilt * (|s| - deadZone) * sign(s) - tilt,  s taken delayS ago; 0 in the dead zone
//   v' = kA * (tilt + trim) - kX * v,  x' = v
// x is in px of visual height, tilt in degrees, both along the axis +. The coefficients come from
// recorded flights.
struct HorizontalDynamics {
    // Stick counts around the center that do not tilt the drone.
    double deadZone = 0.0;
    // Degrees of tilt per count beyond the dead zone; negative when the stick over the center tilts
    // the drone against the axis.
    double kTilt = 0.0;
    double delayS = 0.0;
    double lagS = 0.0;
    // px/s^2 per degree.
    double kA = 0.0;
    // 1/s.
    double kX = 0.0;
    // With the stick centered the drone slowly drifts as if it were tilted this much, degrees.
    double trim = 0.0;
    // Gains of the hold law on the place, 1/s^2, and on the speed, 1/s (control/PlaceHold.hpp).
    double kPlace = 0.0;
    double kSpeed = 0.0;

    // How long after the stick the push comes.
    double responseS() const { return delayS + lagS; }
    bool known() const { return kTilt != 0.0 && lagS > 0.0 && kA > 0.0 && kPlace > 0.0 && kSpeed > 0.0; }
};
