#pragma once

#include "common/SharedPoints.hpp"

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

// Observation channel for one calibration flight.
// visualHeightPx and visualVerticalSpeedPxPerSecond are one hypothesis in this
// flight's pixel scale, together with the quality and limits of that hypothesis.
// Threshold of visible vertical motion of the point cloud, in matrix pixels: a common
// shift of tracks in one direction below this is treated as noise. The flight scale locks
// after the first such climb; points and heights below it are not trusted.
// Image Y grows downward, so a climb moves features to larger Y.
inline constexpr double kMotionThresholdPx = 1.0;
// Window of the vertical speed: the slope of visual height is taken over frames
// no older than this, giving px/s of the point cloud.
inline constexpr uint64_t kSpeedWindowUs = 200000;

enum class VisualInvalidReason {
    None,
    ScaleUnlocked,
    TooFewPoints,
    TooFewFrames,
    TimeGap,
    NonPositiveDt,
};

struct VisualFrameInput {
    uint64_t flightId = 0;
    uint64_t sequence = 0;
    uint64_t timestampUs = 0;
    uint16_t throttle = 0;
    uint32_t matrixWidth = 0;
    uint32_t matrixHeight = 0;
    const std::vector<TrackedPoint>* points = nullptr;
};

struct VisualChannelReport {
    uint64_t flightId = 0;
    uint64_t sequence = 0;
    uint64_t measurementTimestampUs = 0;
    uint64_t referenceSequence = 0;
    uint64_t referenceTimestampUs = 0;
    int normalizationVersion = 0;
    uint16_t throttle = 0;

    bool heightValid = false;
    VisualInvalidReason heightReason = VisualInvalidReason::ScaleUnlocked;
    double visualHeightPx = 0.0;
    uint32_t heightPointsUsed = 0;

    bool speedValid = false;
    VisualInvalidReason speedReason = VisualInvalidReason::ScaleUnlocked;
    bool zeroMotion = false;
    double visualVerticalSpeedPxPerSecond = 0.0;
    uint32_t speedFramesUsed = 0;
    uint32_t speedPointsUsed = 0;
    uint64_t windowStartUs = 0;
    uint64_t windowEndUs = 0;
    double windowDurationSeconds = 0.0;

    double trackingErrorMedian = 0.0;
    double trackingErrorP95 = 0.0;
    double agreementResidualRms = 0.0;
    double speedFitResidualRms = 0.0;
    // Rule score in [0, 1] built from the raw figures above. It is a quality
    // mark of those rules, and becomes a probability only after a separate check.
    double quality = 0.0;

    bool rotationOrExtraneousMotion = false;
    bool lowInformation = false;
};

struct VisualScalePassport {
    uint64_t flightId = 0;
    uint64_t referenceSequence = 0;
    uint64_t referenceTimestampUs = 0;
    int normalizationVersion = 0;
    double residualSigmaPx = 0.0;
    std::vector<TrackId> pointIds;
    std::vector<double> sensitivity;
};

class VisualVerticalChannel {
public:
    void observe(const VisualFrameInput& frame);
    const VisualChannelReport& latest() const { return latest_; }
    const VisualScalePassport& passport() const { return passport_; }
    std::string reportJson() const;
    std::string passportJson() const;

private:
    struct StoredFrame {
        uint64_t sequence = 0;
        uint64_t timestampUs = 0;
        uint16_t throttle = 0;
        std::vector<TrackedPoint> points;
        std::unordered_map<TrackId, size_t> index;
    };

    struct LockedPoint {
        TrackId id = 0;
        double xRef = 0.0;
        double yRef = 0.0;
        double k = 0.0;
    };

    void forgetOldFrames();
    bool tryLockScale();
    bool admitAgreedPoints(double heightPx);
    void buildReport();
    const TrackedPoint* findPoint(const StoredFrame& frame, TrackId id) const;

    // The reference frame (the first after a restart) and the frames of the last kScaleHistoryUs.
    std::deque<StoredFrame> frames_;
    std::vector<LockedPoint> locked_;
    double sigmaPx_ = 0.0;
    bool scaleLocked_ = false;
    uint64_t flightId_ = 0;
    VisualChannelReport latest_{};
    VisualScalePassport passport_{};
};

const char* visualInvalidReasonName(VisualInvalidReason reason);
