#pragma once

#include <algorithm>
#include <cmath>

// How far the drone leaves the place where the model expects it along an axis: the distance and the
// speed of leaving together. The answer to it grows with it. While the model explains the place, what
// is left are errors of the picture, and answering them only shakes the drone.
class Departure {
public:
    // The drone was seen `errorPx` from the expected place, dt seconds after the picture before.
    void add(double errorPx, double dt) {
        const double share = std::min(dt / kSmoothingS, 1.0);
        const double before = distancePx_;
        distancePx_ += share * (errorPx - distancePx_);
        speedPxPerSecond_ += share * ((distancePx_ - before) / dt - speedPxPerSecond_);
    }

    // 0: nothing but errors of the picture; 1: far enough for the full answer.
    double strength() const {
        const double leavingPx = std::fabs(distancePx_ + kForesightS * speedPxPerSecond_);
        return std::clamp((leavingPx - kQuietPx) / (kFullPx - kQuietPx), 0.0, 1.0);
    }

private:
    static constexpr double kSmoothingS = 0.1;
    static constexpr double kForesightS = 0.1;
    // In calm flights the errors of the picture reach 0.1 px, seldom 0.13.
    static constexpr double kQuietPx = 0.10;
    static constexpr double kFullPx = 0.15;

    double distancePx_ = 0.0;
    double speedPxPerSecond_ = 0.0;
};
