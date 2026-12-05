#pragma once

#include "control/StickCommand.hpp"
#include "model/StickCalibration.hpp"
#include "model/VerticalDynamics.hpp"

#include <cstdint>

//   u = uEq - (kH / kU) * (h - hRef) - (kV / kU) * (v - vRef)
inline uint16_t holdThrottle(
    const StickCalibration& sticks,
    const VerticalDynamics& vertical,
    double heightPx,
    double hRefPx,
    double speedPxPerSec,
    double vRefPxPerSec) {
    return clampAxis(
        sticks.stopClimbThrottle -
        (vertical.kH / vertical.kU) * (heightPx - hRefPx) -
        (vertical.kV / vertical.kU) * (speedPxPerSec - vRefPxPerSec));
}
