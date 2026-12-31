#include "replay/VerticalReplay.hpp"

#include "estimate/MotionEstimator.hpp"
#include "estimate/StickTilt.hpp"
#include "journal/JournalWriter.hpp"
#include "model/PlantModel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace {

inline constexpr size_t kMismatchesKept = 3;
inline constexpr uint8_t kValidityFlags = kVerticalHeightValid | kVerticalSpeedValid;

bool cleanClimb(const JournalVertical& report) {
    return (report.flags & kVerticalSpeedValid) != 0 && (report.flags & kVerticalZeroMotion) == 0 &&
        report.speedPxPerSecond > 0.0;
}

bool cleanDescent(const JournalVertical& report) {
    return (report.flags & kVerticalSpeedValid) != 0 && (report.flags & kVerticalZeroMotion) == 0 &&
        report.speedPxPerSecond < 0.0;
}

void markFirst(Detection& detection, bool met, uint64_t tUs, const JournalVertical& report) {
    if (detection.seen || !met) {
        return;
    }
    detection.seen = true;
    detection.tUs = tUs;
    detection.throttle = report.throttle;
}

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
            model_.read(result_.session.modelJson);
            break;
        case JournalKind::FlightStart:
            result_.flights.emplace_back();
            flight().flightId = decodeFlightStart(entry);
            flight().startUs = entry.tUs;
            break;
        case JournalKind::VerticalRestart:
            estimator_ = MotionEstimator{};
            roll_.tilt.reset();
            pitch_.tilt.reset();
            flight().restarts += 1;
            flight().firstHeight = {};
            flight().firstClimb = {};
            flight().firstDescent = {};
            break;
        case JournalKind::SceneAnchor:
            estimator_.anchor();
            break;
        case JournalKind::Cloud:
            observe(entry.tUs, decodeCloud(entry));
            break;
        case JournalKind::Vertical:
            compare(entry.tUs, decodeVertical(entry));
            break;
        case JournalKind::Stick:
            roll_.stick = decodeStick(entry).roll;
            pitch_.stick = decodeStick(entry).pitch;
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
    void observe(uint64_t tUs, const JournalCloud& cloud) {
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
        input.matrixWidth = cloud.head.matrixWidth;
        input.matrixHeight = cloud.head.matrixHeight;
        input.points = &cloud.points;
        const auto started = std::chrono::steady_clock::now();
        estimator_.observe(input, sentTilt(tUs));
        const std::chrono::duration<double, std::micro> spent = std::chrono::steady_clock::now() - started;
        current.observeUs.push_back(spent.count());
        if (estimator_.motion() != nullptr && estimator_.motion()->valid) {
            current.motions.push_back({ tUs, *estimator_.motion() });
        }
        replayed_ = journalVertical(estimator_.vertical());
        pending_ = true;
        markFirst(current.firstHeight.replayed, (replayed_.flags & kVerticalHeightValid) != 0, tUs, replayed_);
        markFirst(current.firstClimb.replayed, cleanClimb(replayed_), tUs, replayed_);
        markFirst(current.firstDescent.replayed, current.firstClimb.replayed.seen && cleanDescent(replayed_), tUs, replayed_);
        if ((replayed_.flags & kVerticalHeightValid) != 0) {
            current.maxHeightReplayedPx = std::max(current.maxHeightReplayedPx, replayed_.heightPx);
        }
    }

    // As Plant::sentTilt.
    SentTilt sentTilt(uint64_t tUs) {
        for (SentAxis* sent : { &roll_, &pitch_ }) {
            if (const HorizontalDynamics& dynamics = model_.along(sent->axis); dynamics.known()) {
                sent->tilt.advance(tUs, sent->stick, dynamics);
            }
        }
        return { roll_.tilt.degrees(), pitch_.tilt.degrees() };
    }

    void compare(uint64_t tUs, const JournalVertical& flown) {
        FlightReplay& current = flight();
        markFirst(current.firstHeight.flown, (flown.flags & kVerticalHeightValid) != 0, tUs, flown);
        markFirst(current.firstClimb.flown, cleanClimb(flown), tUs, flown);
        markFirst(current.firstDescent.flown, current.firstClimb.flown.seen && cleanDescent(flown), tUs, flown);
        if ((flown.flags & kVerticalHeightValid) != 0) {
            current.maxHeightFlownPx = std::max(current.maxHeightFlownPx, flown.heightPx);
        }
        if (!pending_) {
            current.unmatched += 1;
            return;
        }
        pending_ = false;
        current.compared += 1;
        if ((flown.flags & replayed_.flags & kVerticalHeightValid) != 0 && std::fabs(flown.heightPx) >= 2.0) {
            current.heightRatios.push_back(replayed_.heightPx / flown.heightPx);
        }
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

    struct SentAxis {
        HorizontalAxis axis;
        uint16_t stick = kAxisCenter;
        StickTilt tilt;
    };

    JournalReplay result_;
    PlantModel model_;
    MotionEstimator estimator_;
    SentAxis roll_{ HorizontalAxis::Sideways, kAxisCenter, {} };
    SentAxis pitch_{ HorizontalAxis::Forward, kAxisCenter, {} };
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
