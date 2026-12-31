#pragma once

#include "common/SharedPoints.hpp"
#include "estimate/Camera.hpp"
#include "estimate/MotionValues.hpp"
#include "estimate/PointNoise.hpp"

#include <cstdint>
#include <vector>

struct ScenePoint {
    TrackId id = 0;
    // From the origin of the scene, in the axes of the level drone (Camera.hpp).
    Vector3 ray{};
    // One over the length of the ray that ends at the point, 1/px of visual height.
    double inverseDepth = 0.0;
    PointNoise noise;
};

struct Scene {
    PicturePlace center;
    // Where the drone was when the reference picture was taken.
    MotionValues origin{};
    std::vector<ScenePoint> points;
};

// Motion of the drone from the takeoff to a cloud.
struct PictureMotion {
    bool valid = false;
    MotionValues values{};
    uint32_t pointsUsed = 0;
    // Weighted rms of what the channels leave unexplained.
    double residualPx = 0.0;
    // How uncertain the values are, squared: large when few points are left or all lie together.
    MotionValues variance{};

    double of(MotionChannel channel) const { return valueOf(values, channel); }
    double varianceOf(MotionChannel channel) const { return valueOf(variance, channel); }
};

inline constexpr uint32_t kMinScenePoints = 8;

// The motion that puts the points of the scene best where the cloud has them; a point that moves
// against the rest loses weight. `before` is the motion of the picture before: the search starts
// there, and the heading is expected to follow from it.
//
// Points at like distances hardly tell a turn of the heading from a way sideways. But with the yaw
// stick neutral the drone does not turn about its own axis, so the heading only changes by the
// tilts: by the roll times the change of the pitch. The estimate leans on that from picture to
// picture and lets the points correct it slowly.
PictureMotion solveMotion(const Scene& scene, const std::vector<TrackedPoint>& cloud, const MotionValues& before);

// What the motion leaves unexplained of each point of the cloud, `seconds` after the picture before.
void learnNoise(Scene& scene, const std::vector<TrackedPoint>& cloud, const PictureMotion& motion, double seconds);

// The heading the drone has after its tilts went from those of `before` to those of `now`.
double headingAfter(const MotionValues& before, const MotionValues& now);
