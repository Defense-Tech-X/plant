#include "estimate/MotionEstimator.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace {

// The takeoff takes its scale from the points that move first, so it depends on which points there
// are. The strongest ones, which come first in the cloud, lie on the near things; with the weaker
// ones of the horizon among them a nod of the drone at the liftoff was taken for the climb and the
// height read 20 times too large (1686111120512).
inline constexpr size_t kTakeoffPoints = 100;
inline constexpr size_t kMinAnchorPictures = 10;
// Lower than this the shift between the two pictures is too small to measure the depths.
inline constexpr double kMinAnchorHeightPx = 3.0;
// VisualChannelReport::normalizationVersion of a height solved together with the other channels.
inline constexpr int kJointHeightVersion = 6;

struct MeanPlace {
    double x = 0.0;
    double y = 0.0;
    size_t pictures = 0;
};

} // namespace

void MotionEstimator::observe(const VisualFrameInput& frame) {
    matrixWidth_ = frame.matrixWidth;
    matrixHeight_ = frame.matrixHeight;
    if (ground_.empty()) {
        ground_ = *frame.points;
        for (size_t i = kTakeoffPoints; i < ground_.size(); ++i) {
            weakPoints_.insert(ground_[i].id);
        }
    }
    if (scene_) {
        solveScene(frame);
    } else {
        observeTakeoff(frame);
    }
    remember(frame);
}

bool MotionEstimator::anchor() {
    if (recent_.size() < kMinAnchorPictures) {
        return false;
    }
    double heightSum = 0.0;
    std::unordered_map<TrackId, MeanPlace> places;
    for (const Picture& picture : recent_) {
        if (!picture.heightValid) {
            return false;
        }
        heightSum += picture.heightPx;
        for (const TrackedPoint& point : picture.points) {
            MeanPlace& place = places[point.id];
            place.x += point.x;
            place.y += point.y;
            place.pictures += 1;
        }
    }
    const double heightPx = heightSum / static_cast<double>(recent_.size());
    if (heightPx < kMinAnchorHeightPx) {
        return false;
    }

    Scene scene;
    scene.center = { matrixWidth_ / 2.0, matrixHeight_ / 2.0 };
    for (const TrackedPoint& ground : ground_) {
        const auto found = places.find(ground.id);
        if (ground.id == 0 || found == places.end() || found->second.pictures != recent_.size()) {
            continue;
        }
        const double x = found->second.x / static_cast<double>(recent_.size());
        const double y = found->second.y / static_cast<double>(recent_.size());
        scene.points.push_back(scenePointFrom(
            ground.id,
            { ground.x - scene.center.x, ground.y - scene.center.y },
            { x - scene.center.x, y - scene.center.y },
            heightPx));
    }
    if (scene.points.size() < kMinScenePoints) {
        return false;
    }

    report_ = vertical();
    scene_ = std::move(scene);
    anchorHeightPx_ = heightPx;
    for (const Picture& picture : recent_) {
        measureMotion(picture.timestampUs, picture.points);
    }
    return true;
}

void MotionEstimator::observeTakeoff(const VisualFrameInput& frame) {
    std::vector<TrackedPoint> strongest;
    strongest.reserve(frame.points->size());
    for (const TrackedPoint& point : *frame.points) {
        if (!weakPoints_.contains(point.id)) {
            strongest.push_back(point);
        }
    }
    VisualFrameInput takeoff = frame;
    takeoff.points = &strongest;
    takeoff_.observe(takeoff);
}

void MotionEstimator::remember(const VisualFrameInput& frame) {
    const VisualChannelReport& report = vertical();
    recent_.push_back({ frame.timestampUs, report.heightValid, report.visualHeightPx, *frame.points });
    while (frame.timestampUs - recent_.front().timestampUs > kAnchorWindowUs) {
        recent_.pop_front();
    }
}

void MotionEstimator::solveScene(const VisualFrameInput& frame) {
    measureMotion(frame.timestampUs, *frame.points);

    report_ = VisualChannelReport{};
    report_.flightId = frame.flightId;
    report_.sequence = frame.sequence;
    report_.measurementTimestampUs = frame.timestampUs;
    report_.throttle = frame.throttle;
    report_.normalizationVersion = kJointHeightVersion;
    report_.heightPointsUsed = motion_.pointsUsed;
    report_.agreementResidualRms = motion_.residualPx;
    report_.heightValid = motion_.valid;
    report_.heightReason = motion_.valid ? VisualInvalidReason::None : VisualInvalidReason::TooFewPoints;
    report_.speedReason = report_.heightReason;
    report_.lowInformation = !motion_.valid;
    if (!motion_.valid) {
        return;
    }
    report_.visualHeightPx = motion_.of(MotionChannel::Height);
    report_.quality = 1.0 / (1.0 + motion_.residualPx);
    measureSpeed();
}

void MotionEstimator::measureMotion(uint64_t timestampUs, const std::vector<TrackedPoint>& points) {
    motion_ = solveMotion(*scene_, points, solved_);
    if (!motion_.valid) {
        return;
    }
    solved_ = motion_.values;
    motion_.of(MotionChannel::Height) += anchorHeightPx_;
    heights_.push_back({ timestampUs, motion_.of(MotionChannel::Height) });
    while (timestampUs - heights_.front().timestampUs > kSpeedWindowUs) {
        heights_.pop_front();
    }
}

// The slope of the height over the speed window.
void MotionEstimator::measureSpeed() {
    const double count = static_cast<double>(heights_.size());
    const uint64_t startUs = heights_.front().timestampUs;
    double meanT = 0.0;
    double meanH = 0.0;
    for (const HeightSample& sample : heights_) {
        meanT += (sample.timestampUs - startUs) / 1.0e6 / count;
        meanH += sample.heightPx / count;
    }
    double spread = 0.0;
    double together = 0.0;
    for (const HeightSample& sample : heights_) {
        const double t = (sample.timestampUs - startUs) / 1.0e6 - meanT;
        spread += t * t;
        together += t * (sample.heightPx - meanH);
    }
    report_.speedFramesUsed = static_cast<uint32_t>(heights_.size());
    report_.speedPointsUsed = report_.heightPointsUsed;
    report_.speedValid = spread > 0.0;
    report_.speedReason = report_.speedValid ? VisualInvalidReason::None : VisualInvalidReason::TooFewFrames;
    if (!report_.speedValid) {
        return;
    }
    const double speed = together / spread;
    double energy = 0.0;
    for (const HeightSample& sample : heights_) {
        const double t = (sample.timestampUs - startUs) / 1.0e6 - meanT;
        const double error = sample.heightPx - meanH - speed * t;
        energy += error * error;
    }
    report_.visualVerticalSpeedPxPerSecond = speed;
    report_.speedFitResidualRms = std::sqrt(energy / count);
    report_.windowStartUs = startUs;
    report_.windowEndUs = heights_.back().timestampUs;
    report_.windowDurationSeconds = (report_.windowEndUs - startUs) / 1.0e6;
    report_.zeroMotion = std::fabs(speed) * report_.windowDurationSeconds <= report_.speedFitResidualRms;
}
