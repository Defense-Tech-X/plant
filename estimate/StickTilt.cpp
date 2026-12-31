#include "estimate/StickTilt.hpp"

#include "control/TiltStick.hpp"

#include <algorithm>

namespace {

// Shorter than the tilt lag by far.
inline constexpr uint64_t kStepUs = 5000;

} // namespace

void StickTilt::advance(uint64_t nowUs, uint16_t stick, const HorizontalDynamics& axis) {
    if (sent_.empty()) {
        sent_.push_back({ 0, stick });
        lastUs_ = nowUs;
        return;
    }
    if (sent_.back().stick != stick) {
        sent_.push_back({ lastUs_, stick });
    }
    while (lastUs_ < nowUs) {
        const uint64_t stepUs = std::min(kStepUs, nowUs - lastUs_);
        degrees_ += (commandAt(lastUs_, axis) - degrees_) * static_cast<double>(stepUs) / 1.0e6 / axis.lagS;
        lastUs_ += stepUs;
    }
}

double StickTilt::commandAt(uint64_t actsUs, const HorizontalDynamics& axis) {
    const uint64_t delayUs = static_cast<uint64_t>(axis.delayS * 1.0e6);
    while (sent_.size() > 1 && sent_[1].sinceUs + delayUs <= actsUs) {
        sent_.pop_front();
    }
    return tiltOfStick(sent_.front().stick, axis);
}
