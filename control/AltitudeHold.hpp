#pragma once

#include "control/StickCommand.hpp"
#include "estimate/VerticalObserver.hpp"
#include "model/StickCalibration.hpp"
#include "model/VerticalDynamics.hpp"

#include <cstdint>

//   u = uEq - d / kU - (kH / kU) * (h - hRef) - (kV / kU) * (v - vRef)
// and `forTilt` more for a tilted drone (TiltLift.hpp). h, v and d are the observer's. Without -d / kU a u_eq that is off by e counts would hold the
// drone e * kU / kH px away from hRef.
inline uint16_t holdThrottle(
    const StickCalibration& sticks,
    const VerticalDynamics& vertical,
    const VerticalEstimate& estimate,
    double forTilt,
    double hRefPx,
    double vRefPxPerSecond) {
    return clampAxis(
        sticks.stopClimbThrottle + forTilt -
        estimate.disturbance / vertical.kU -
        (vertical.kH / vertical.kU) * (estimate.heightPx - hRefPx) -
        (vertical.kV / vertical.kU) * (estimate.speedPxPerSecond - vRefPxPerSecond));
}
