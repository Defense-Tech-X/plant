#pragma once

#include "journal/JournalReader.hpp"

#include <cstdint>
#include <string>
#include <vector>

struct VerticalMismatch {
    uint64_t tUs = 0;
    JournalVertical flown{};
    JournalVertical replayed{};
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
