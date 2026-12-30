#pragma once

#include "common/SharedPoints.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

// Ways the drone moves that the picture tells apart. They are estimated together, because one
// solved alone takes the contributions of the others for its own. A new channel is a new entry
// here and its part in the camera pose (PictureMotion.cpp).
enum class MotionChannel : size_t {
    // Places from the reference picture, px of visual height: up, to the right, ahead.
    Height,
    Sideways,
    Forward,
    // Tilts, degrees: to the right, nose down. In Angle mode they push the drone right and ahead.
    Roll,
    Pitch,
    // The heading, degrees to the right.
    Yaw,
};
inline constexpr std::array kMotionChannels{
    MotionChannel::Height, MotionChannel::Sideways, MotionChannel::Forward, MotionChannel::Roll, MotionChannel::Pitch, MotionChannel::Yaw,
};
using MotionValues = std::array<double, kMotionChannels.size()>;

// How the drone's camera draws the scene: a pinhole looking up from the drone's forward axis.
// From the simulator's quad settings: camera angle 35 degrees, field of view 109 degrees across the
// 320 px of the matrix. A wrong focal length reads a tilt as a way ahead.
struct Camera {
    double focalPx = 114.1;
    double uptiltDegrees = 35.0;
};
inline constexpr Camera kCamera{};

// Place in the picture from its center, px, y down.
struct PicturePlace {
    double x = 0.0;
    double y = 0.0;
};

struct ScenePoint {
    TrackId id = 0;
    PicturePlace reference;
    // One over the distance along the camera's axis, 1/px of visual height.
    double inverseDepth = 0.0;
};

struct Scene {
    PicturePlace center;
    std::vector<ScenePoint> points;
};

// A point of the scene from its places in the picture on the ground and in the reference one,
// taken heightPx above it.
ScenePoint scenePointFrom(TrackId id, const PicturePlace& onGround, const PicturePlace& reference, double heightPx);

// Motion of the drone from the reference picture of the scene to a cloud.
struct PictureMotion {
    bool valid = false;
    MotionValues values{};
    uint32_t pointsUsed = 0;
    // Weighted rms of what the channels leave unexplained.
    double residualPx = 0.0;

    double of(MotionChannel channel) const { return values[static_cast<size_t>(channel)]; }
    double& of(MotionChannel channel) { return values[static_cast<size_t>(channel)]; }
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
