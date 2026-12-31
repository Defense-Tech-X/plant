#include "estimate/MotionEstimator.hpp"

#include <cmath>

namespace {

// The liftoff takes its scale from the points that move first, so it depends on which points there
// are. The strongest ones, which come first in the cloud, lie on the near things; with the weaker
// ones of the horizon among them a nod of the drone at the liftoff was taken for the climb and the
// height read 20 times too large (1686111120512).
inline constexpr size_t kLiftoffPoints = 100;
// Up to here the px of height are taken from the liftoff.
inline constexpr double kScaleHeightPx = 3.5;
// Lower than this the pictures differ too little to know the depths.
inline constexpr double kMinAnchorHeightPx = 3.0;
// VisualChannelReport::normalizationVersion of a height solved together with the other channels.
inline constexpr int kJointHeightVersion = 7;

} // namespace

void MotionEstimator::observe(const VisualFrameInput& frame, const SentTilt& sent) {
    if (scene_) {
        observeScene(frame);
    } else if (takeoff_) {
        observeLiftoff(frame);
        observeTakeoff(frame, sent);
    } else {
        observeResting(frame);
        observeLiftoff(frame);
        if (liftoff_.latest().heightValid) {
            const PicturePlace center{ frame.matrixWidth / 2.0 + kCamera.centerX, frame.matrixHeight / 2.0 + kCamera.centerY };
            takeoff_.emplace(center, restingPicture());
            observeTakeoff(frame, sent);
        }
    }
    last_ = *frame.points;
    lastUs_ = frame.timestampUs;
}

bool MotionEstimator::anchor() {
    if (scene_ || !takeoff_ || !scaleKnown_ || !motion_.valid || motion_.of(MotionChannel::Height) < kMinAnchorHeightPx) {
        return false;
    }
    Scene scene = takeoff_->seenFrom(last_);
    if (scene.points.size() < kMinScenePoints) {
        return false;
    }
    scene_ = std::move(scene);
    return true;
}

// The mean picture of the drone that stands with the throttle at zero; the propellers nod it.
void MotionEstimator::observeResting(const VisualFrameInput& frame) {
    if (ground_.empty()) {
        ground_ = *frame.points;
        for (size_t i = kLiftoffPoints; i < ground_.size(); ++i) {
            weakPoints_.insert(ground_[i].id);
        }
    }
    if (frame.throttle != 0) {
        return;
    }
    for (const TrackedPoint& point : *frame.points) {
        MeanPlace& place = resting_[point.id];
        place.x += point.x;
        place.y += point.y;
        place.pictures += 1;
    }
}

std::vector<TrackedPoint> MotionEstimator::restingPicture() const {
    std::vector<TrackedPoint> picture = ground_;
    for (TrackedPoint& point : picture) {
        if (const auto found = resting_.find(point.id); found != resting_.end()) {
            point.x = static_cast<float>(found->second.x / found->second.pictures);
            point.y = static_cast<float>(found->second.y / found->second.pictures);
        }
    }
    return picture;
}

void MotionEstimator::observeLiftoff(const VisualFrameInput& frame) {
    if (scaleKnown_) {
        return;
    }
    std::vector<TrackedPoint> strongest;
    strongest.reserve(frame.points->size());
    for (const TrackedPoint& point : *frame.points) {
        if (!weakPoints_.contains(point.id)) {
            strongest.push_back(point);
        }
    }
    VisualFrameInput liftoff = frame;
    liftoff.points = &strongest;
    liftoff_.observe(liftoff);
}

void MotionEstimator::observeTakeoff(const VisualFrameInput& frame, const SentTilt& sent) {
    const VisualChannelReport& liftoff = liftoff_.latest();
    std::optional<double> height;
    if (!scaleKnown_ && liftoff.heightValid) {
        height = liftoff.visualHeightPx;
    }
    takeoff_->observe(frame.timestampUs, *frame.points, sent, height);
    motion_ = takeoff_->motion();
    if (!motion_.valid) {
        return;
    }
    solved_ = motion_.values;
    rememberHeight(frame.timestampUs);
    if (motion_.of(MotionChannel::Height) >= kScaleHeightPx) {
        scaleKnown_ = true;
    }
    report(frame);
}

void MotionEstimator::observeScene(const VisualFrameInput& frame) {
    motion_ = solveMotion(*scene_, *frame.points, solved_);
    if (motion_.valid) {
        learnNoise(*scene_, *frame.points, motion_, static_cast<double>(frame.timestampUs - lastUs_) / 1.0e6);
        solved_ = motion_.values;
        rememberHeight(frame.timestampUs);
    }
    report(frame);
}

void MotionEstimator::rememberHeight(uint64_t timestampUs) {
    heights_.push_back({ timestampUs, motion_.of(MotionChannel::Height) });
    while (timestampUs - heights_.front().timestampUs > kSpeedWindowUs) {
        heights_.pop_front();
    }
}

void MotionEstimator::report(const VisualFrameInput& frame) {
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
