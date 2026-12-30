#include "estimate/VerticalObserver.hpp"

void VerticalObserver::update(
    uint64_t timestampUs,
    bool heightValid,
    double heightPx,
    double measuredSpeedPxPerSecond,
    double throttle,
    const StickCalibration& sticks,
    const VerticalDynamics& vertical) {
    if (!estimate_.valid) {
        if (!heightValid) {
            return;
        }
        estimate_ = { true, heightPx, measuredSpeedPxPerSecond, 0.0 };
    } else {
        const double dt = timestampUs > lastUs_ ? static_cast<double>(timestampUs - lastUs_) / 1.0e6 : 0.0;
        const double acceleration = vertical.kU * (previousThrottle_ - sticks.stopClimbThrottle) -
            vertical.kV * estimate_.speedPxPerSecond + estimate_.disturbance;
        estimate_.heightPx += estimate_.speedPxPerSecond * dt;
        estimate_.speedPxPerSecond += acceleration * dt;
        if (heightValid) {
            // Gains that put the three error poles at -p.
            const double p = kObserverPolePerSecond;
            const double heightGain = 3.0 * p - vertical.kV;
            const double speedGain = 3.0 * p * p - heightGain * vertical.kV;
            const double error = heightPx - estimate_.heightPx;
            estimate_.heightPx += heightGain * dt * error;
            estimate_.speedPxPerSecond += speedGain * dt * error;
            estimate_.disturbance += p * p * p * dt * error;
        }
    }
    lastUs_ = timestampUs;
    previousThrottle_ = throttle;
}
