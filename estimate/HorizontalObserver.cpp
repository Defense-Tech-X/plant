#include "estimate/HorizontalObserver.hpp"

#include "control/TiltStick.hpp"

#include <algorithm>

namespace {

// Error poles of the observer at -kPolePerSecond, as in VerticalObserver.
inline constexpr double kPolePerSecond = 3.0;
// Shorter than the tilt lag by far.
inline constexpr uint64_t kStepUs = 5000;

} // namespace

void HorizontalObserver::update(
    uint64_t nowUs, bool placeValid, double placePx, uint16_t stick, const HorizontalDynamics& axis) {
    if (!estimate_.valid) {
        if (!placeValid) {
            return;
        }
        estimate_ = { true, 0.0, placePx, 0.0, 0.0 };
        sent_.push_back({ 0, stick });
        lastUs_ = nowUs;
        return;
    }
    if (sent_.back().stick != stick) {
        // The stick was sent right after the previous picture.
        sent_.push_back({ lastUs_, stick });
    }
    const double dt = static_cast<double>(nowUs - lastUs_) / 1.0e6;
    advanceTo(nowUs, axis);
    if (placeValid) {
        // Gains that put the three error poles at -p.
        const double p = kPolePerSecond;
        const double placeGain = 3.0 * p - axis.kX;
        const double speedGain = 3.0 * p * p - placeGain * axis.kX;
        const double error = placePx - estimate_.placePx;
        estimate_.placePx += placeGain * dt * error;
        estimate_.speedPxPerSecond += speedGain * dt * error;
        estimate_.disturbance += p * p * p * dt * error;
    }
}

void HorizontalObserver::advanceTo(uint64_t nowUs, const HorizontalDynamics& axis) {
    while (lastUs_ < nowUs) {
        const uint64_t stepUs = std::min(kStepUs, nowUs - lastUs_);
        const double dt = static_cast<double>(stepUs) / 1.0e6;
        const double command = tiltCommandAt(lastUs_, axis);
        const double acceleration = axis.kA * (estimate_.tiltDegrees + axis.trim) -
            axis.kX * estimate_.speedPxPerSecond + estimate_.disturbance;
        estimate_.placePx += estimate_.speedPxPerSecond * dt;
        estimate_.speedPxPerSecond += acceleration * dt;
        estimate_.tiltDegrees += (command - estimate_.tiltDegrees) * dt / axis.lagS;
        lastUs_ += stepUs;
    }
}

double HorizontalObserver::tiltCommandAt(uint64_t actsUs, const HorizontalDynamics& axis) {
    const uint64_t delayUs = static_cast<uint64_t>(axis.delayS * 1.0e6);
    while (sent_.size() > 1 && sent_[1].sinceUs + delayUs <= actsUs) {
        sent_.pop_front();
    }
    return tiltOfStick(sent_.front().stick, axis);
}
