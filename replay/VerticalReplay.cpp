#include "replay/VerticalReplay.hpp"

#include "estimate/VisualVertical.hpp"
#include "journal/JournalWriter.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace {

inline constexpr size_t kMismatchesKept = 3;
inline constexpr uint8_t kValidityFlags = kVerticalHeightValid | kVerticalSpeedValid;

class Replayer {
public:
    JournalReplay run(const std::string& journalPath) {
        JournalReader reader(journalPath);
        JournalEntry entry;
        while (reader.next(entry)) {
            apply(entry);
        }
        result_.truncated = reader.truncated();
        return std::move(result_);
    }

private:
    void apply(const JournalEntry& entry) {
        switch (entry.kind) {
        case JournalKind::Session:
            result_.session = decodeSession(entry);
            break;
        case JournalKind::FlightStart:
            result_.flights.emplace_back();
            flight().flightId = decodeFlightStart(entry);
            flight().startUs = entry.tUs;
            break;
        case JournalKind::VerticalRestart:
            vertical_ = VisualVerticalChannel{};
            flight().restarts += 1;
            break;
        case JournalKind::Cloud:
            observe(decodeCloud(entry));
            break;
        case JournalKind::Vertical:
            compare(entry.tUs, decodeVertical(entry));
            break;
        case JournalKind::FlightEnd:
            flight().ended = true;
            flight().endUs = entry.tUs;
            flight().end = decodeFlightEnd(entry);
            break;
        default:
            break;
        }
    }

    FlightReplay& flight() {
        if (result_.flights.empty()) {
            result_.flights.emplace_back();
        }
        return result_.flights.back();
    }

    // Plant::run hands only non-empty clouds to the estimator, with the last commanded throttle.
    void observe(const JournalCloud& cloud) {
        FlightReplay& current = flight();
        current.clouds += 1;
        if (cloud.points.empty()) {
            current.emptyClouds += 1;
            return;
        }
        if (pending_) {
            current.unmatched += 1;
        }
        VisualFrameInput input;
        input.flightId = current.flightId;
        input.sequence = cloud.head.sequence;
        input.timestampUs = cloud.head.captureTimestampUs;
        input.throttle = cloud.head.throttle;
        input.points = &cloud.points;
        vertical_.observe(input);
        replayed_ = journalVertical(vertical_.latest());
        pending_ = true;
    }

    void compare(uint64_t tUs, const JournalVertical& flown) {
        FlightReplay& current = flight();
        if (!pending_) {
            current.unmatched += 1;
            return;
        }
        pending_ = false;
        current.compared += 1;
        if (std::memcmp(&flown, &replayed_, sizeof(flown)) == 0) {
            current.identical += 1;
            return;
        }
        if ((flown.flags & kValidityFlags) != (replayed_.flags & kValidityFlags)) {
            current.validityMismatches += 1;
        }
        if ((flown.flags & replayed_.flags & kVerticalHeightValid) != 0) {
            current.maxHeightDiffPx = std::max(current.maxHeightDiffPx, std::fabs(flown.heightPx - replayed_.heightPx));
        }
        if ((flown.flags & replayed_.flags & kVerticalSpeedValid) != 0) {
            current.maxSpeedDiffPxPerSecond =
                std::max(current.maxSpeedDiffPxPerSecond, std::fabs(flown.speedPxPerSecond - replayed_.speedPxPerSecond));
        }
        if (current.firstMismatches.size() < kMismatchesKept) {
            current.firstMismatches.push_back({ tUs, flown, replayed_ });
        }
    }

    JournalReplay result_;
    VisualVerticalChannel vertical_;
    JournalVertical replayed_{};
    bool pending_ = false;
};

} // namespace

bool JournalReplay::identical() const {
    return std::all_of(flights.begin(), flights.end(), [](const FlightReplay& flight) {
        return flight.unmatched == 0 && flight.identical == flight.compared;
    });
}

JournalReplay replayVertical(const std::string& journalPath) {
    return Replayer{}.run(journalPath);
}
