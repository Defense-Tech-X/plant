#pragma once

#include "estimate/PictureMotion.hpp"
#include "estimate/VisualVertical.hpp"
#include "io/ControllerChannel.hpp"
#include "io/PointsReader.hpp"
#include "journal/JournalFormat.hpp"

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

// The report as the journal keeps it; replay compares at exactly this precision.
JournalVertical journalVertical(const VisualChannelReport& report);

// Appends records to <directory>/journal.bin. All calls come from the plant loop thread.
class JournalWriter {
public:
    void open(const std::string& directory, uint64_t sessionId, const std::string& experiment, const std::string& modelJson);
    void close();

    void flightStart(uint64_t tUs, uint64_t flightId);
    void phaseStart(uint64_t tUs, const std::string& name, const std::string& intent);
    void event(uint64_t tUs, const std::string& text);
    void cloud(uint64_t tUs, const PointCloud& cloud, uint16_t throttle);
    void vertical(uint64_t tUs, const VisualChannelReport& report);
    void verticalRestart(uint64_t tUs);
    void sceneAnchor(uint64_t tUs);
    void motion(uint64_t tUs, uint64_t sequence, const PictureMotion& motion);
    void stick(uint64_t tUs, const ControllerStick& stick);
    void flightEnd(
        uint64_t tUs,
        JournalOutcome outcome,
        const std::string& phase,
        const std::string& message,
        JournalEnding ending);

private:
    void put(const void* data, size_t bytes);
    void putString(const std::string& text);
    void emit(JournalKind kind, uint64_t tUs);

    std::ofstream out_;
    std::vector<char> payload_;
};
