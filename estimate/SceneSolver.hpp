#pragma once

#include "estimate/Camera.hpp"
#include "estimate/MotionValues.hpp"
#include "estimate/PictureMotion.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

// A point that is not in the picture.
inline constexpr PicturePlace kUnseen{ 1.0e9, 1.0e9 };
inline bool isSeen(const PicturePlace& place) {
    return place.x != kUnseen.x;
}

struct LearntPoint {
    TrackId id = 0;
    PicturePlace resting;
    double inverseDepth = 0.0;
    uint64_t lastSeenUs = 0;
    PointNoise noise;
};

struct Keyframe {
    MotionValues motion{};
    SentTilt sent;
    double headingDegrees = 0.0;
    std::optional<double> heightPx;
    // In the order of the points.
    std::vector<PicturePlace> seen;
};

struct LearntScene {
    std::vector<LearntPoint> points;
    // The tilt of the resting drone; its place is the origin.
    MotionValues rest{};
    std::vector<Keyframe> keyframes;

    Vector3 rayOf(const LearntPoint& point) const { return levelRay(point.resting, rest); }
};

inline constexpr double kUsualInverseDepth = 0.02;

// Solves the depths of the points, the rest tilt and the motions of the keyframes together.
class SceneSolver {
public:
    // One Gauss-Newton step of everything. False when the pictures do not tell enough.
    bool improve(LearntScene& scene);

    // How far the points were from where the scene put them before the last step.
    double residualPx() const { return residualPx_; }
    // Of the motion in the last keyframe.
    double newestVariance(size_t channel) const;

private:
    static constexpr size_t kPose = kMotionChannels.size();
    static constexpr std::array<MotionChannel, 2> kRestTilts{ MotionChannel::Roll, MotionChannel::Pitch };

    // How far something moves in the picture.
    using PictureShift = std::array<double, 2>;
    struct Rays {
        std::vector<Vector3> now;
        std::array<std::vector<Vector3>, kRestTilts.size()> tilted;
    };
    // What one point in one keyframe tells: the error and how the unknowns change its place.
    struct Sight {
        double weight = 0.0;
        PictureShift error{};
        std::array<PictureShift, kPose> byMotion{};
        std::array<PictureShift, kRestTilts.size()> byRest{};
        PictureShift byDepth{};
    };
    // What a keyframe leaves to find its motion once the depths and the rest tilt are known.
    struct Elimination {
        std::vector<double> factor;
        std::vector<double> shared;
        std::vector<double> own;
    };

    static Rays raysOf(const LearntScene& scene);
    void expectUsual(const LearntScene& scene);
    void addSights(const LearntScene& scene, const Rays& rays, const Keyframe& keyframe, Elimination& left);
    void addSight(size_t index, const Sight& sight, Elimination& left);
    static void expectSent(const Keyframe& keyframe, Elimination& left);
    bool eliminate(Elimination& left);
    bool moveShared(LearntScene& scene);
    bool moveKeyframe(Keyframe& keyframe, Elimination& left) const;

    // A row for each point and one for each rest tilt.
    size_t size_ = 0;
    std::vector<double> system_;
    std::vector<double> right_;
    std::vector<Elimination> eliminations_;
    double energy_ = 0.0;
    double weights_ = 0.0;
    double residualPx_ = 0.0;
};
