#include "estimate/Camera.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>

namespace {

inline constexpr double kRadian = std::numbers::pi / 180.0;

Vector3 operator*(const Matrix3& m, const Vector3& v) {
    Vector3 out{};
    for (size_t row = 0; row < 3; ++row) {
        out[row] = m[row][0] * v[0] + m[row][1] * v[1] + m[row][2] * v[2];
    }
    return out;
}

Matrix3 operator*(const Matrix3& a, const Matrix3& b) {
    Matrix3 out{};
    for (size_t row = 0; row < 3; ++row) {
        for (size_t column = 0; column < 3; ++column) {
            out[row][column] = a[row][0] * b[0][column] + a[row][1] * b[1][column] + a[row][2] * b[2][column];
        }
    }
    return out;
}

Matrix3 back(const Matrix3& turn) {
    Matrix3 out{};
    for (size_t row = 0; row < 3; ++row) {
        for (size_t column = 0; column < 3; ++column) {
            out[row][column] = turn[column][row];
        }
    }
    return out;
}

// What a camera sees in its own axes after it has turned: right side down about z, nose down about
// x, to the right about y.
Matrix3 afterRoll(double degrees) {
    const double c = std::cos(degrees * kRadian);
    const double s = std::sin(degrees * kRadian);
    return { { { c, s, 0.0 }, { -s, c, 0.0 }, { 0.0, 0.0, 1.0 } } };
}

Matrix3 afterNoseDown(double degrees) {
    const double c = std::cos(degrees * kRadian);
    const double s = std::sin(degrees * kRadian);
    return { { { 1.0, 0.0, 0.0 }, { 0.0, c, -s }, { 0.0, s, c } } };
}

Matrix3 afterTurnRight(double degrees) {
    const double c = std::cos(degrees * kRadian);
    const double s = std::sin(degrees * kRadian);
    return { { { c, 0.0, -s }, { 0.0, 1.0, 0.0 }, { s, 0.0, c } } };
}

// From the axes of the level drone to those of its camera.
Matrix3 toCamera(const MotionValues& motion) {
    return afterNoseDown(-kCamera.uptiltDegrees) * afterRoll(valueOf(motion, MotionChannel::Roll)) *
        afterNoseDown(valueOf(motion, MotionChannel::Pitch)) * afterTurnRight(valueOf(motion, MotionChannel::Yaw));
}

} // namespace

Vector3 levelRay(const PicturePlace& place, const MotionValues& motion) {
    return back(toCamera(motion)) * Vector3{ place.x / kCamera.focalPx, place.y / kCamera.focalPx, 1.0 };
}

CameraPose::CameraPose(const MotionValues& motion, const MotionValues& origin) : turn_(toCamera(motion)) {
    const auto way = [&](MotionChannel channel) { return valueOf(motion, channel) - valueOf(origin, channel); };
    shift_ = turn_ * Vector3{ way(MotionChannel::Sideways), -way(MotionChannel::Height), way(MotionChannel::Forward) };
}

PicturePlace CameraPose::see(const Vector3& ray, double inverseDepth) const {
    const Vector3 turned = turn_ * ray;
    const double depth = turned[2] - inverseDepth * shift_[2];
    return {
        kCamera.focalPx * (turned[0] - inverseDepth * shift_[0]) / depth,
        kCamera.focalPx * (turned[1] - inverseDepth * shift_[1]) / depth,
    };
}

double CameraPose::depthOf(const Vector3& ray, double inverseDepth) const {
    return turn_[2][0] * ray[0] + turn_[2][1] * ray[1] + turn_[2][2] * ray[2] - inverseDepth * shift_[2];
}
