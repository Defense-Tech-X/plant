#pragma once

#include "estimate/PictureMotion.hpp"
#include "estimate/VisualVertical.hpp"

#include <cstdint>
#include <deque>
#include <optional>
#include <unordered_set>
#include <vector>

// Everything the picture tells about the drone's motion in one flight.
// During the takeoff the depths of the points are unknown and only the height is seen, by
// VisualVerticalChannel. anchor() measures the depths on two pictures, the ground one and the
// one the drone hovers at; from then on all channels, the height among them, are solved together.
// The px of height stay those of the takeoff.
class MotionEstimator {
public:
    void observe(const VisualFrameInput& frame);

    // Takes the pictures of the last kAnchorWindowUs as the reference of the scene. False when they
    // hold no steady valid height or share too few points with the ground picture.
    bool anchor();

    const VisualChannelReport& vertical() const { return scene_ ? report_ : takeoff_.latest(); }
    // nullptr until the scene is anchored.
    const PictureMotion* motion() const { return scene_ ? &motion_ : nullptr; }

    static constexpr uint64_t kAnchorWindowUs = 500000;

private:
    struct Picture {
        uint64_t timestampUs = 0;
        bool heightValid = false;
        double heightPx = 0.0;
        std::vector<TrackedPoint> points;
    };
    struct HeightSample {
        uint64_t timestampUs = 0;
        double heightPx = 0.0;
    };

    void observeTakeoff(const VisualFrameInput& frame);
    void remember(const VisualFrameInput& frame);
    void solveScene(const VisualFrameInput& frame);
    void measureMotion(uint64_t timestampUs, const std::vector<TrackedPoint>& points);
    void measureSpeed();

    VisualVerticalChannel takeoff_;
    // Points of the ground picture the takeoff does without.
    std::unordered_set<TrackId> weakPoints_;
    std::vector<TrackedPoint> ground_;
    std::deque<Picture> recent_;

    std::optional<Scene> scene_;
    double anchorHeightPx_ = 0.0;
    uint32_t matrixWidth_ = 0;
    uint32_t matrixHeight_ = 0;
    PictureMotion motion_;
    // The last valid motion from the anchored picture: the next one goes on from it.
    MotionValues solved_{};
    std::deque<HeightSample> heights_;
    VisualChannelReport report_;
};
