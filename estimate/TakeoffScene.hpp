#pragma once

#include "estimate/Camera.hpp"
#include "estimate/MotionValues.hpp"
#include "estimate/PictureMotion.hpp"
#include "estimate/SceneSolver.hpp"

#include <cstdint>
#include <optional>
#include <vector>

// The scene as the drone learns it while it leaves the ground.
//
// How far the points are is unknown, and so is the way of the drone; but a point tells the direction
// of that way whatever its depth. So the depths of all points and the motion of the drone in several
// pictures since the liftoff (the keyframes) are solved together, a step for every new picture. No
// vertical climb is assumed: a wind may carry the drone from the first moment.
//
// The drone may rest a little tilted against its level flight; that tilt is solved too. In
// the air the tilt is expected where the sticks put it. The px of height come from the first
// keyframes, whose height is given.
class TakeoffScene {
public:
    // `resting` is the picture the drone sees on the ground.
    TakeoffScene(const PicturePlace& center, const std::vector<TrackedPoint>& resting);

    // The next picture; heightPx while the scale is still to be learnt from it. A point may leave the
    // picture and come back.
    void observe(
        uint64_t timestampUs, const std::vector<TrackedPoint>& cloud, const SentTilt& sent, std::optional<double> heightPx);

    // The motion in the last picture.
    const PictureMotion& motion() const { return motion_; }

    // The same points as the drone sees them in this cloud, their depths measured from where it is.
    // Those that are out of the picture are put where they should be.
    Scene seenFrom(const std::vector<TrackedPoint>& cloud) const;

private:
    // Returns how many of the points are in the cloud.
    size_t noteSeen(uint64_t timestampUs, const std::vector<TrackedPoint>& cloud);
    void forgetLongLost(uint64_t timestampUs);
    void addPicture(const std::vector<TrackedPoint>& cloud, const SentTilt& sent, std::optional<double> heightPx);
    void thinOut();
    void learnNoise(double seconds);

    PicturePlace center_;
    // The last keyframe is the newest picture, the others stay.
    LearntScene scene_;
    bool newestStays_ = false;
    SceneSolver solver_;
    uint64_t lastUs_ = 0;
    PictureMotion motion_;
};
