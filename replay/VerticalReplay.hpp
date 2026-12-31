#pragma once

#include "estimate/PictureMotion.hpp"
#include "journal/JournalReader.hpp"

#include <cstdint>
#include <string>
#include <vector>

struct VerticalMismatch {
    uint64_t tUs = 0;
    JournalVertical flown{};
    JournalVertical replayed{};
};

// The first report since the last estimator restart that met a condition.
struct Detection {
    bool seen = false;
    uint64_t tUs = 0;
    uint16_t throttle = 0;
};

// When the flown and the replayed estimator first saw a height, first saw a clean climb (speed
// valid, not zero motion, upward), and first saw a clean descent after that climb.
struct DetectionPair {
    Detection flown;
    Detection replayed;
};

struct ReplayedMotion {
    uint64_t tUs = 0;
    PictureMotion motion;
};

struct FlightReplay {
    uint64_t flightId = 0;
    uint64_t startUs = 0;
    uint64_t endUs = 0;
    bool ended = false;
    JournalFlightEnd end;

    uint32_t clouds = 0;
    uint32_t emptyClouds = 0;
    uint32_t restarts = 0;

    // Reports compared bit for bit; a cloud fed to the estimator without a flown report is unmatched.
    uint32_t compared = 0;
    uint32_t identical = 0;
    uint32_t unmatched = 0;
    uint32_t validityMismatches = 0;
    double maxHeightDiffPx = 0.0;
    double maxSpeedDiffPxPerSecond = 0.0;
    std::vector<VerticalMismatch> firstMismatches;

    DetectionPair firstHeight;
    DetectionPair firstClimb;
    DetectionPair firstDescent;
    // Largest valid height: the two scales differ when the estimator locked its scale differently.
    double maxHeightFlownPx = 0.0;
    double maxHeightReplayedPx = 0.0;
    // Replayed over flown height on reports where both are valid and the flown one is at least 2 px.
    std::vector<double> heightRatios;
    // Every valid motion of the replayed estimator.
    std::vector<ReplayedMotion> motions;
    // Wall time of each replayed MotionEstimator::observe call, microseconds.
    std::vector<double> observeUs;
};

struct JournalReplay {
    JournalSession session;
    std::vector<FlightReplay> flights;
    bool truncated = false;

    bool identical() const;
};

// Feeds the journal's clouds to a fresh vertical estimator the way Plant::run does and
// compares every report with the one the plant acted on in flight.
JournalReplay replayVertical(const std::string& journalPath);
