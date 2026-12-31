#pragma once

#include "estimate/MotionValues.hpp"

#include <array>

// How the drone's camera draws the scene: a pinhole looking up from the drone's forward axis.
// The simulator's quad settings say camera angle 35 degrees and field of view 109 degrees across the
// 320 px of the matrix, a focal length of 114.1 px. The numbers here are fitted on hard swings of the
// sticks (tilt_swing 1719389292886 and 1719668965336): with the center half a percent off, a tilt of
// 20 degrees reads as a way of 1-2 px, and the hold law swings the drone after it.
struct Camera {
    double focalPx = 113.3;
    double uptiltDegrees = 35.0;
    // Where the axis of the camera meets the picture, px from the middle of the matrix.
    double centerX = -0.75;
    double centerY = -0.95;
};
inline constexpr Camera kCamera{};

// Place in the picture from its center, px, y down.
struct PicturePlace {
    double x = 0.0;
    double y = 0.0;
};

// Axes: x right, y down, z ahead.
using Vector3 = std::array<double, 3>;
using Matrix3 = std::array<Vector3, 3>;

// Direction, in the axes of the level drone, of what is seen at `place` by the drone tilted as in
// `motion`. One along the axis of that camera.
Vector3 levelRay(const PicturePlace& place, const MotionValues& motion);

// Where the camera stands and looks after the drone's motion.
class CameraPose {
public:
    // `origin` is the motion of the camera the depths of the points are measured from.
    CameraPose(const MotionValues& motion, const MotionValues& origin);

    // Where a point is drawn: `ray` from the origin in the level axes, `inverseDepth` one over the
    // length of the ray that ends at it, 1/px of visual height.
    PicturePlace see(const Vector3& ray, double inverseDepth) const;

    // How deep the point is along this camera's axis, in the lengths of its ray.
    double depthOf(const Vector3& ray, double inverseDepth) const;

private:
    Matrix3 turn_{};
    Vector3 shift_{};
};
