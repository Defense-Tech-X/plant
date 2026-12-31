#pragma once

#include <algorithm>
#include <cmath>

// How well a point keeps to the rigid scene. Half of the points do not belong to one place: they lie on
// the grass or where a near thing covers a far one, and slide when the drone moves. What the motion
// leaves unexplained of a point, over the last second, tells how much to trust it.
class PointNoise {
public:
    void add(double errorPx, double seconds) {
        const double share = std::min(seconds / kMemoryS, 1.0);
        square_ += share * (std::min(errorPx * errorPx, kMostPx * kMostPx) - square_);
    }

    // Weight of the point in a least squares fit, 1/px^2.
    double trust() const { return 1.0 / (square_ + kLeastPx * kLeastPx); }

private:
    static constexpr double kMemoryS = 1.0;
    // The best points are not trusted closer than this; what is farther off is no worse for that.
    static constexpr double kLeastPx = 0.1;
    static constexpr double kMostPx = 5.0;
    static constexpr double kFirstPx = 0.3;

    double square_ = kFirstPx * kFirstPx;
};
