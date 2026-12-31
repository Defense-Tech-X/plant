#include "journal/JournalReader.hpp"

#include <cstring>
#include <stdexcept>

namespace {

class PayloadCursor {
public:
    explicit PayloadCursor(const JournalEntry& entry) : entry_(entry) {}

    template <typename T>
    T take() {
        T value{};
        require(sizeof(T));
        std::memcpy(&value, entry_.payload.data() + offset_, sizeof(T));
        offset_ += sizeof(T);
        return value;
    }

    bool exhausted() const { return offset_ >= entry_.payload.size(); }

    std::string takeString() {
        const uint16_t length = take<uint16_t>();
        require(length);
        std::string text(entry_.payload.data() + offset_, length);
        offset_ += length;
        return text;
    }

private:
    void require(size_t bytes) const {
        if (offset_ + bytes > entry_.payload.size()) {
            throw std::runtime_error("journal record kind " + std::to_string(static_cast<int>(entry_.kind)) + " is shorter than its layout");
        }
    }

    const JournalEntry& entry_;
    size_t offset_ = 0;
};

} // namespace

JournalReader::JournalReader(const std::string& path) : in_(path, std::ios::binary) {
    if (!in_) {
        throw std::runtime_error("cannot open flight journal " + path);
    }
    JournalFileHeader header{};
    in_.read(reinterpret_cast<char*>(&header), sizeof(header));
    if (!in_ || std::memcmp(header.magic, kJournalMagic, sizeof(header.magic)) != 0) {
        throw std::runtime_error(path + " is not a flight journal");
    }
    if (header.version < kJournalOldestVersion || header.version > kJournalVersion) {
        throw std::runtime_error(
            path + " has journal version " + std::to_string(header.version) + ", this build reads " +
            std::to_string(kJournalOldestVersion) + ".." + std::to_string(kJournalVersion));
    }
}

bool JournalReader::next(JournalEntry& entry) {
    JournalRecordHeader header{};
    in_.read(reinterpret_cast<char*>(&header), sizeof(header));
    if (in_.gcount() == 0) {
        return false;
    }
    if (in_.gcount() != sizeof(header)) {
        truncated_ = true;
        return false;
    }
    entry.kind = static_cast<JournalKind>(header.kind);
    entry.tUs = header.tUs;
    entry.payload.resize(header.bytes);
    in_.read(entry.payload.data(), header.bytes);
    if (static_cast<uint32_t>(in_.gcount()) != header.bytes) {
        truncated_ = true;
        return false;
    }
    return true;
}

JournalSession decodeSession(const JournalEntry& entry) {
    PayloadCursor cursor(entry);
    JournalSession session;
    session.sessionId = cursor.take<uint64_t>();
    session.experiment = cursor.takeString();
    session.modelJson = cursor.takeString();
    return session;
}

uint64_t decodeFlightStart(const JournalEntry& entry) {
    PayloadCursor cursor(entry);
    return cursor.take<uint64_t>();
}

JournalCloud decodeCloud(const JournalEntry& entry) {
    PayloadCursor cursor(entry);
    JournalCloud cloud;
    cloud.head = cursor.take<JournalCloudHead>();
    cloud.points.reserve(cloud.head.pointCount);
    for (uint16_t index = 0; index < cloud.head.pointCount; ++index) {
        const JournalPoint point = cursor.take<JournalPoint>();
        TrackedPoint tracked;
        tracked.id = point.id;
        tracked.x = point.x;
        tracked.y = point.y;
        tracked.trackError = point.trackError;
        cloud.points.push_back(tracked);
    }
    return cloud;
}

JournalVertical decodeVertical(const JournalEntry& entry) {
    PayloadCursor cursor(entry);
    return cursor.take<JournalVertical>();
}

JournalStick decodeStick(const JournalEntry& entry) {
    PayloadCursor cursor(entry);
    return cursor.take<JournalStick>();
}

JournalFlightEnd decodeFlightEnd(const JournalEntry& entry) {
    PayloadCursor cursor(entry);
    JournalFlightEnd end;
    end.outcome = static_cast<JournalOutcome>(cursor.take<uint8_t>());
    end.phase = cursor.takeString();
    end.message = cursor.takeString();
    if (!cursor.exhausted()) {
        end.ending = static_cast<JournalEnding>(cursor.take<uint8_t>());
    }
    return end;
}

const char* journalEndingName(JournalEnding ending) {
    switch (ending) {
    case JournalEnding::Unknown:
        return "ending not recorded";
    case JournalEnding::Landed:
        return "landed";
    case JournalEnding::Cut:
        return "throttle cut";
    }
    return "ending unknown";
}

const char* journalOutcomeName(JournalOutcome outcome) {
    switch (outcome) {
    case JournalOutcome::Completed:
        return "completed";
    case JournalOutcome::Failed:
        return "failed";
    case JournalOutcome::Aborted:
        return "aborted";
    }
    return "unknown";
}
