#pragma once

#include "common/SharedPoints.hpp"
#include "journal/JournalFormat.hpp"

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

struct JournalEntry {
    JournalKind kind = JournalKind::Session;
    uint64_t tUs = 0;
    std::vector<char> payload;
};

struct JournalSession {
    uint64_t sessionId = 0;
    std::string experiment;
    std::string modelJson;
};

struct JournalCloud {
    JournalCloudHead head{};
    std::vector<TrackedPoint> points;
};

struct JournalFlightEnd {
    JournalOutcome outcome = JournalOutcome::Aborted;
    std::string phase;
    std::string message;
    JournalEnding ending = JournalEnding::Unknown;
};

// Reads journal.bin record by record. A record cut short by a crash ends the journal.
class JournalReader {
public:
    explicit JournalReader(const std::string& path);
    bool next(JournalEntry& entry);
    bool truncated() const { return truncated_; }

private:
    std::ifstream in_;
    bool truncated_ = false;
};

JournalSession decodeSession(const JournalEntry& entry);
uint64_t decodeFlightStart(const JournalEntry& entry);
JournalCloud decodeCloud(const JournalEntry& entry);
JournalVertical decodeVertical(const JournalEntry& entry);
JournalStick decodeStick(const JournalEntry& entry);
JournalFlightEnd decodeFlightEnd(const JournalEntry& entry);
const char* journalOutcomeName(JournalOutcome outcome);
const char* journalEndingName(JournalEnding ending);
