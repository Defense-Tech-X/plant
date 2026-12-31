#pragma once

#include "estimate/PictureMotion.hpp"
#include "estimate/TakeoffScene.hpp"
#include "estimate/VisualVertical.hpp"

#include <cstdint>
#include <deque>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// Everything the picture tells about the drone's motion in one flight.
// At the liftoff only the height is seen, by VisualVerticalChannel; it sets the px. From its first
// height on TakeoffScene solves all channels together with the depths of the points. anchor() fixes
// the depths: from then on the points are compared with the picture of that moment.
// Places are measured from where the drone took off.
class MotionEstimator {
public:
    void observe(const VisualFrameInput& frame, const SentTilt& sent);

    // Takes the last picture as the reference of the scene. False when the drone is too low or too
    // few points are left.
    bool anchor();

    const VisualChannelReport& vertical() const { return scaleKnown_ ? report_ : liftoff_.latest(); }
    // nullptr until the scene has its scale: before that the depths are too uncertain to act on.
    const PictureMotion* motion() const { return scaleKnown_ ? &motion_ : nullptr; }

private:
    struct HeightSample {
        uint64_t timestampUs = 0;
        double heightPx = 0.0;
    };
    struct MeanPlace {
        double x = 0.0;
        double y = 0.0;
        uint32_t pictures = 0;
    };

    void observeResting(const VisualFrameInput& frame);
    void observeLiftoff(const VisualFrameInput& frame);
    void observeTakeoff(const VisualFrameInput& frame, const SentTilt& sent);
    void observeScene(const VisualFrameInput& frame);
    std::vector<TrackedPoint> restingPicture() const;
    void rememberHeight(uint64_t timestampUs);
    void report(const VisualFrameInput& frame);
    void measureSpeed();

    VisualVerticalChannel liftoff_;
    // Points of the ground picture the liftoff does without.
    std::unordered_set<TrackId> weakPoints_;
    std::vector<TrackedPoint> ground_;
    std::unordered_map<TrackId, MeanPlace> resting_;

    std::optional<TakeoffScene> takeoff_;
    // The scene has the px of height by itself.
    bool scaleKnown_ = false;
    std::optional<Scene> scene_;
    std::vector<TrackedPoint> last_;
    uint64_t lastUs_ = 0;
    PictureMotion motion_;
    // The last valid motion: the next one goes on from it.
    MotionValues solved_{};
    std::deque<HeightSample> heights_;
    VisualChannelReport report_;
};
