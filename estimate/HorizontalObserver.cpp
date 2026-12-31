#include "estimate/HorizontalObserver.hpp"

#include <algorithm>
#include <cmath>

namespace {

// How fast the disturbance may change: the square of the change over a second, px^2/s^5. Near the place
// the model expects, and far from it. Near it a filter as fast as the far one would take every error
// of the picture for a push.
inline constexpr double kChangesNear = 0.1;
inline constexpr double kChangesFar = 15.0;
// The same for what the model misses otherwise, on the speed, px^2/s^3.
inline constexpr double kModelSlips = 0.05;
// How far a well seen place is trusted, px^2*s. Set with kChangesFar for the margin of the hold law: the px
// of a flight may be 40 % larger or smaller than those of the model, and a filter that follows the
// place faster swings the drone then (1719668965336); a slower one learns of a gust too late.
inline constexpr double kPlaceErrors = 0.01;
// Errors of a badly seen place stay alike from picture to picture this long, so many pictures within
// it tell no more than one.
inline constexpr double kErrorsAlikeS = 0.05;
inline constexpr double kFirstPlaceVariance = 0.05;
inline constexpr double kFirstSpeedVariance = 1.0;
inline constexpr double kFirstDisturbanceVariance = 9.0;
// (px per degree)^2.
inline constexpr double kFirstPlacePerDegreeVariance = 0.0004;

inline constexpr uint64_t kForecastStepUs = 5000;

double disturbanceChanges(double departure) {
    return kChangesNear * std::pow(kChangesFar / kChangesNear, departure);
}

void advance(HorizontalEstimate& estimate, double tiltDegrees, double dt, const HorizontalDynamics& axis) {
    const double acceleration =
        axis.kA * (tiltDegrees + axis.trim) - axis.kX * estimate.speedPxPerSecond + estimate.disturbance;
    estimate.placePx += (estimate.speedPxPerSecond + acceleration * dt / 2.0) * dt;
    estimate.speedPxPerSecond += acceleration * dt;
}

} // namespace

void HorizontalObserver::update(
    uint64_t nowUs,
    bool placeValid,
    double placePx,
    double placeVariance,
    double tiltDegrees,
    const HorizontalDynamics& axis) {
    if (!estimate_.valid) {
        if (placeValid) {
            estimate_ = { true, placePx, 0.0, 0.0, tiltDegrees };
            covariance_[0][0] = placeVariance + kFirstPlaceVariance;
            covariance_[1][1] = kFirstSpeedVariance;
            covariance_[2][2] = kFirstDisturbanceVariance;
            covariance_[3][3] = kFirstPlacePerDegreeVariance;
            lastUs_ = nowUs;
            lastTiltDegrees_ = tiltDegrees;
        }
        return;
    }
    const double dt = static_cast<double>(nowUs - lastUs_) / 1.0e6;
    if (!(dt > 0.0)) {
        return;
    }
    advance(estimate_, (lastTiltDegrees_ + tiltDegrees) / 2.0, dt, axis);
    spread(dt, axis);
    lastUs_ = nowUs;
    lastTiltDegrees_ = tiltDegrees;
    estimate_.tiltDegrees = tiltDegrees;
    if (placeValid) {
        correct(placePx, (kPlaceErrors + placeVariance * kErrorsAlikeS) / dt, tiltDegrees, dt);
    }
}

// The uncertainty grows by the model and by what the wind may do meanwhile.
void HorizontalObserver::spread(double dt, const HorizontalDynamics& axis) {
    const Covariance step{ {
        { 1.0, dt, 0.0, 0.0 },
        { 0.0, 1.0 - axis.kX * dt, dt, 0.0 },
        { 0.0, 0.0, 1.0, 0.0 },
        { 0.0, 0.0, 0.0, 1.0 },
    } };
    Covariance half{};
    Covariance next{};
    for (size_t row = 0; row < kStates; ++row) {
        for (size_t column = 0; column < kStates; ++column) {
            for (size_t k = 0; k < kStates; ++k) {
                half[row][column] += step[row][k] * covariance_[k][column];
            }
        }
    }
    for (size_t row = 0; row < kStates; ++row) {
        for (size_t column = 0; column < kStates; ++column) {
            for (size_t k = 0; k < kStates; ++k) {
                next[row][column] += half[row][k] * step[column][k];
            }
        }
    }
    next[1][1] += kModelSlips * dt;
    next[2][2] += disturbanceChanges(estimate_.departure) * dt;
    covariance_ = next;
}

void HorizontalObserver::correct(double placePx, double variance, double tiltDegrees, double dt) {
    // How each state changes with the measured place.
    std::array<double, kStates> across{};
    for (size_t row = 0; row < kStates; ++row) {
        across[row] = covariance_[row][0] + covariance_[row][3] * tiltDegrees;
    }
    const double total = across[0] + across[3] * tiltDegrees + variance;
    const double error = placePx - estimate_.placePx - placePerDegree_ * tiltDegrees;
    departure_.add(error, dt);
    estimate_.departure = departure_.strength();
    estimate_.placePx += across[0] / total * error;
    estimate_.speedPxPerSecond += across[1] / total * error;
    estimate_.disturbance += across[2] / total * error;
    placePerDegree_ += across[3] / total * error;
    for (size_t row = 0; row < kStates; ++row) {
        for (size_t column = 0; column < kStates; ++column) {
            covariance_[row][column] -= across[row] * across[column] / total;
        }
    }
}

HorizontalEstimate HorizontalObserver::whenStickActs(
    uint64_t nowUs, const StickTilt& tilt, uint16_t stick, const HorizontalDynamics& axis) const {
    HorizontalEstimate estimate = estimate_;
    StickTilt later = tilt;
    const uint64_t actsUs = nowUs + static_cast<uint64_t>(axis.delayS * 1.0e6);
    for (uint64_t atUs = nowUs; atUs < actsUs;) {
        const uint64_t nextUs = std::min(atUs + kForecastStepUs, actsUs);
        const double before = later.degrees();
        later.advance(nextUs, stick, axis);
        advance(estimate, (before + later.degrees()) / 2.0, static_cast<double>(nextUs - atUs) / 1.0e6, axis);
        atUs = nextUs;
    }
    estimate.tiltDegrees = later.degrees();
    return estimate;
}
