#include "estimate/SceneSolver.hpp"

#include "estimate/SymmetricSystem.hpp"

#include <algorithm>
#include <cmath>

namespace {

inline constexpr size_t kRoll = static_cast<size_t>(MotionChannel::Roll);
inline constexpr size_t kPitch = static_cast<size_t>(MotionChannel::Pitch);
inline constexpr size_t kYaw = static_cast<size_t>(MotionChannel::Yaw);

// How far a value is expected from what is known of it beforehand: one over the square of that.
constexpr double trustWithin(double spread) {
    return 1.0 / (spread * spread);
}
// Errors up to this are the noise of the points; beyond it a point counts less and less.
inline constexpr double kTrustedErrorPx = 0.4;
inline constexpr double kDepthTrust = trustWithin(0.03);
inline constexpr double kRestTrust = trustWithin(0.3);
inline constexpr double kHeightTrust = trustWithin(0.1);
inline constexpr double kHeadingTrust = trustWithin(0.5);
// The sticks tell the tilt the better the smaller it is. Trusted closer, a drone that answers them a
// little slower than the model leads the whole takeoff astray.
inline constexpr double kTiltSpread = 0.6;
inline constexpr double kTiltSpreadPerDegree = 0.2;
inline constexpr double kPlaceTrust = 1.0e-4;

inline constexpr double kMotionStep = 1.0e-3;
inline constexpr double kDepthStep = 1.0e-5;
inline constexpr double kDamping = 1.0e-3;
inline constexpr double kLongestRestStep = 0.3;
inline constexpr double kLongestMotionStep = 2.0;
inline constexpr double kLargestInverseDepth = 1.0;

double tiltTrust(double sentDegrees) {
    return trustWithin(kTiltSpread + kTiltSpreadPerDegree * std::fabs(sentDegrees));
}

} // namespace

// The motions of the keyframes do not depend on each other once the depths and the rest tilt are
// known, so they are eliminated one by one from the system of the shared unknowns.
bool SceneSolver::improve(LearntScene& scene) {
    size_ = scene.points.size() + kRestTilts.size();
    system_.assign(size_ * size_, 0.0);
    right_.assign(size_, 0.0);
    eliminations_.resize(scene.keyframes.size());
    energy_ = 0.0;
    weights_ = 0.0;

    expectUsual(scene);
    const Rays rays = raysOf(scene);
    for (size_t frame = 0; frame < scene.keyframes.size(); ++frame) {
        Elimination& left = eliminations_[frame];
        left.factor.assign(kPose * kPose, 0.0);
        left.own.assign(kPose, 0.0);
        left.shared.assign(kPose * size_, 0.0);
        addSights(scene, rays, scene.keyframes[frame], left);
        expectSent(scene.keyframes[frame], left);
        if (!eliminate(left)) {
            return false;
        }
    }
    residualPx_ = std::sqrt(energy_ / std::max(weights_, 1.0));

    if (!moveShared(scene)) {
        return false;
    }
    for (size_t frame = 0; frame < scene.keyframes.size(); ++frame) {
        if (!moveKeyframe(scene.keyframes[frame], eliminations_[frame])) {
            return false;
        }
    }
    return true;
}

double SceneSolver::newestVariance(size_t channel) const {
    return inverseAt(eliminations_.back().factor, kPose, channel);
}

SceneSolver::Rays SceneSolver::raysOf(const LearntScene& scene) {
    Rays rays;
    for (const LearntPoint& point : scene.points) {
        rays.now.push_back(scene.rayOf(point));
    }
    for (size_t tilt = 0; tilt < kRestTilts.size(); ++tilt) {
        MotionValues tilted = scene.rest;
        valueOf(tilted, kRestTilts[tilt]) += kMotionStep;
        for (const LearntPoint& point : scene.points) {
            rays.tilted[tilt].push_back(levelRay(point.resting, tilted));
        }
    }
    return rays;
}

void SceneSolver::expectUsual(const LearntScene& scene) {
    const size_t points = scene.points.size();
    for (size_t index = 0; index < points; ++index) {
        system_[index * size_ + index] = kDepthTrust;
        right_[index] = kDepthTrust * (kUsualInverseDepth - scene.points[index].inverseDepth);
    }
    for (size_t tilt = 0; tilt < kRestTilts.size(); ++tilt) {
        const size_t row = points + tilt;
        system_[row * size_ + row] = kRestTrust;
        right_[row] = -kRestTrust * valueOf(scene.rest, kRestTilts[tilt]);
    }
}

void SceneSolver::addSights(const LearntScene& scene, const Rays& rays, const Keyframe& keyframe, Elimination& left) {
    const CameraPose pose(keyframe.motion, MotionValues{});
    std::vector<CameraPose> nudged;
    nudged.reserve(kPose);
    for (size_t channel = 0; channel < kPose; ++channel) {
        MotionValues moved = keyframe.motion;
        moved[channel] += kMotionStep;
        nudged.emplace_back(moved, MotionValues{});
    }
    for (size_t index = 0; index < scene.points.size(); ++index) {
        const PicturePlace& seen = keyframe.seen[index];
        if (!isSeen(seen)) {
            continue;
        }
        const Vector3& ray = rays.now[index];
        const double inverseDepth = scene.points[index].inverseDepth;
        const PicturePlace expected = pose.see(ray, inverseDepth);
        const auto change = [&expected](const PicturePlace& place, double step) {
            return PictureShift{ (place.x - expected.x) / step, (place.y - expected.y) / step };
        };
        Sight sight;
        sight.error = { seen.x - expected.x, seen.y - expected.y };
        for (size_t channel = 0; channel < kPose; ++channel) {
            sight.byMotion[channel] = change(nudged[channel].see(ray, inverseDepth), kMotionStep);
        }
        for (size_t tilt = 0; tilt < kRestTilts.size(); ++tilt) {
            sight.byRest[tilt] = change(pose.see(rays.tilted[tilt][index], inverseDepth), kMotionStep);
        }
        sight.byDepth = change(pose.see(ray, inverseDepth + kDepthStep), kDepthStep);

        const double distance = std::hypot(sight.error[0], sight.error[1]);
        const double robust = distance <= kTrustedErrorPx ? 1.0 : kTrustedErrorPx / distance;
        sight.weight = robust * scene.points[index].noise.trust();
        addSight(index, sight, left);
        energy_ += robust * distance * distance;
        weights_ += robust;
    }
}

void SceneSolver::addSight(size_t index, const Sight& sight, Elimination& left) {
    const size_t firstTilt = size_ - kRestTilts.size();
    const auto together = [&sight](const PictureShift& a, const PictureShift& b) {
        return sight.weight * (a[0] * b[0] + a[1] * b[1]);
    };
    for (size_t row = 0; row < kPose; ++row) {
        for (size_t column = 0; column <= row; ++column) {
            left.factor[row * kPose + column] += together(sight.byMotion[row], sight.byMotion[column]);
        }
        left.own[row] += together(sight.byMotion[row], sight.error);
        left.shared[row * size_ + index] = together(sight.byMotion[row], sight.byDepth);
        for (size_t tilt = 0; tilt < kRestTilts.size(); ++tilt) {
            left.shared[row * size_ + firstTilt + tilt] += together(sight.byMotion[row], sight.byRest[tilt]);
        }
    }
    system_[index * size_ + index] += together(sight.byDepth, sight.byDepth);
    right_[index] += together(sight.byDepth, sight.error);
    for (size_t tilt = 0; tilt < kRestTilts.size(); ++tilt) {
        const size_t row = firstTilt + tilt;
        system_[row * size_ + index] += together(sight.byRest[tilt], sight.byDepth);
        for (size_t other = 0; other <= tilt; ++other) {
            system_[row * size_ + firstTilt + other] += together(sight.byRest[tilt], sight.byRest[other]);
        }
        right_[row] += together(sight.byRest[tilt], sight.error);
    }
}

// What is known of the motion without the picture.
void SceneSolver::expectSent(const Keyframe& keyframe, Elimination& left) {
    const auto expect = [&](size_t channel, double value, double trust) {
        left.factor[channel * kPose + channel] += trust;
        left.own[channel] += trust * (value - keyframe.motion[channel]);
    };
    expect(kRoll, keyframe.sent.rollDegrees, tiltTrust(keyframe.sent.rollDegrees));
    expect(kPitch, keyframe.sent.pitchDegrees, tiltTrust(keyframe.sent.pitchDegrees));
    expect(kYaw, keyframe.headingDegrees, kHeadingTrust);
    for (const MotionChannel place : { MotionChannel::Height, MotionChannel::Sideways, MotionChannel::Forward }) {
        const size_t channel = static_cast<size_t>(place);
        expect(channel, keyframe.motion[channel], kPlaceTrust);
    }
    if (keyframe.heightPx) {
        expect(static_cast<size_t>(MotionChannel::Height), *keyframe.heightPx, kHeightTrust);
    }
}

bool SceneSolver::eliminate(Elimination& left) {
    if (!factorSymmetric(left.factor, kPose)) {
        return false;
    }
    solveLower(left.factor, kPose, left.shared, size_);
    solveLower(left.factor, kPose, left.own, 1);
    for (size_t line = 0; line < kPose; ++line) {
        const double* const shared = &left.shared[line * size_];
        for (size_t row = 0; row < size_; ++row) {
            const double share = shared[row];
            double* const at = &system_[row * size_];
            for (size_t column = 0; column <= row; ++column) {
                at[column] -= share * shared[column];
            }
            right_[row] -= share * left.own[line];
        }
    }
    return true;
}

// Leaves in right_ what the depths and the rest tilt really changed by, within their bounds.
bool SceneSolver::moveShared(LearntScene& scene) {
    for (size_t row = 0; row < size_; ++row) {
        system_[row * size_ + row] *= 1.0 + kDamping;
    }
    if (!factorSymmetric(system_, size_)) {
        return false;
    }
    solveLower(system_, size_, right_, 1);
    solveUpper(system_, size_, right_);

    for (size_t index = 0; index < scene.points.size(); ++index) {
        double& inverseDepth = scene.points[index].inverseDepth;
        const double before = inverseDepth;
        inverseDepth = std::clamp(before + right_[index], 0.0, kLargestInverseDepth);
        right_[index] = inverseDepth - before;
    }
    for (size_t tilt = 0; tilt < kRestTilts.size(); ++tilt) {
        double& step = right_[scene.points.size() + tilt];
        step = std::clamp(step, -kLongestRestStep, kLongestRestStep);
        valueOf(scene.rest, kRestTilts[tilt]) += step;
    }
    return true;
}

bool SceneSolver::moveKeyframe(Keyframe& keyframe, Elimination& left) const {
    for (size_t line = 0; line < kPose; ++line) {
        const double* const shared = &left.shared[line * size_];
        for (size_t column = 0; column < size_; ++column) {
            left.own[line] -= shared[column] * right_[column];
        }
    }
    solveUpper(left.factor, kPose, left.own);
    for (size_t channel = 0; channel < kPose; ++channel) {
        if (!std::isfinite(left.own[channel])) {
            return false;
        }
        keyframe.motion[channel] += std::clamp(left.own[channel], -kLongestMotionStep, kLongestMotionStep);
    }
    return true;
}
