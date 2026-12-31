#include "estimate/PushLearner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace {

// Errors of the place that a window's fit cannot explain, and how long they stay alike.
inline constexpr double kPlaceErrorPx = 0.15;
inline constexpr double kErrorsAlikeS = 0.3;
// How far kA may be from the model's in a flight's px.
inline constexpr double kPriorSpread = 0.25;
// A longer gap between two pictures ends the window.
inline constexpr uint64_t kMaxGapUs = 200000;
inline constexpr double kSingularPivot = 1.0e-9;
// In calm air the push the model misses stays under this, px/s^2.
inline constexpr double kCalmDisturbance = 1.0;

} // namespace

void PushLearner::update(
    uint64_t nowUs, double placePx, double tiltDegrees, double disturbance, const HorizontalDynamics& axis) {
    if (windowStartUs_ == 0 || nowUs - lastUs_ > kMaxGapUs) {
        beginWindow(nowUs, disturbance);
        return;
    }
    strongestDisturbance_ = std::max(strongestDisturbance_, std::fabs(disturbance));
    const double dt = static_cast<double>(nowUs - lastUs_) / 1.0e6;
    lastUs_ = nowUs;
    const std::array<double, kTerms> push{ tiltDegrees, 1.0, 0.0, 0.0 };
    for (size_t term = 0; term < kTerms; ++term) {
        place_[term] += speed_[term] * dt;
        speed_[term] += (push[term] - axis.kX * speed_[term]) * dt;
    }
    const double weight = dt / kErrorsAlikeS / (kPlaceErrorPx * kPlaceErrorPx);
    for (size_t row = 0; row < kTerms; ++row) {
        for (size_t column = 0; column < kTerms; ++column) {
            normal_[row][column] += weight * place_[row] * place_[column];
        }
        normal_[row][kTerms] += weight * place_[row] * placePx;
    }
    if (nowUs - windowStartUs_ >= kWindowUs) {
        if (strongestDisturbance_ <= kCalmDisturbance) {
            endWindow();
        }
        beginWindow(nowUs, disturbance);
    }
}

double PushLearner::push(const HorizontalDynamics& axis) const {
    const double prior = 1.0 / (axis.kA * axis.kA * kPriorSpread * kPriorSpread);
    return (weighted_ + prior * axis.kA) / (information_ + prior);
}

void PushLearner::beginWindow(uint64_t nowUs, double disturbance) {
    windowStartUs_ = nowUs;
    lastUs_ = nowUs;
    place_ = { 0.0, 0.0, 0.0, 1.0 };
    speed_ = { 0.0, 0.0, 1.0, 0.0 };
    normal_ = {};
    strongestDisturbance_ = std::fabs(disturbance);
}

// Eliminates the window's own push, speed and place; what is left is the equation of kA alone.
void PushLearner::endWindow() {
    for (size_t term = kTerms - 1; term > 0; --term) {
        if (std::fabs(normal_[term][term]) < kSingularPivot) {
            return;
        }
        for (size_t row = 0; row < term; ++row) {
            const double factor = normal_[row][term] / normal_[term][term];
            for (size_t column = 0; column < term; ++column) {
                normal_[row][column] -= factor * normal_[term][column];
            }
            normal_[row][kTerms] -= factor * normal_[term][kTerms];
        }
    }
    information_ += normal_[0][0];
    weighted_ += normal_[0][kTerms];
}
