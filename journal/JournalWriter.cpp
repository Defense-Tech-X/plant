#include "journal/JournalWriter.hpp"

#include <algorithm>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace {

uint8_t verticalFlags(const VisualChannelReport& report) {
    uint8_t flags = 0;
    flags |= report.heightValid ? kVerticalHeightValid : 0;
    flags |= report.speedValid ? kVerticalSpeedValid : 0;
    flags |= report.zeroMotion ? kVerticalZeroMotion : 0;
    flags |= report.rotationOrExtraneousMotion ? kVerticalRotation : 0;
    flags |= report.lowInformation ? kVerticalLowInformation : 0;
    return flags;
}

uint16_t clampCount(uint64_t value) {
    return static_cast<uint16_t>(std::min<uint64_t>(value, std::numeric_limits<uint16_t>::max()));
}

} // namespace

JournalVertical journalVertical(const VisualChannelReport& report) {
    JournalVertical record{};
    record.sequence = report.sequence;
    record.measurementTimestampUs = report.measurementTimestampUs;
    record.heightPx = report.visualHeightPx;
    record.speedPxPerSecond = report.visualVerticalSpeedPxPerSecond;
    record.quality = static_cast<float>(report.quality);
    record.throttle = report.throttle;
    record.heightPointsUsed = clampCount(report.heightPointsUsed);
    record.speedFramesUsed = clampCount(report.speedFramesUsed);
    record.speedPointsUsed = clampCount(report.speedPointsUsed);
    record.normalizationVersion = clampCount(static_cast<uint64_t>(std::max(0, report.normalizationVersion)));
    record.flags = verticalFlags(report);
    record.heightReason = static_cast<uint8_t>(report.heightReason);
    record.speedReason = static_cast<uint8_t>(report.speedReason);
    return record;
}

void JournalWriter::open(
    const std::string& directory,
    uint64_t sessionId,
    const std::string& experiment,
    const std::string& modelJson) {
    const std::string path = directory + "/" + kJournalFileName;
    out_.open(path, std::ios::binary | std::ios::trunc);
    if (!out_) {
        throw std::runtime_error("cannot create flight journal " + path);
    }
    JournalFileHeader header{};
    std::memcpy(header.magic, kJournalMagic, sizeof(header.magic));
    header.version = kJournalVersion;
    out_.write(reinterpret_cast<const char*>(&header), sizeof(header));

    put(&sessionId, sizeof(sessionId));
    putString(experiment);
    putString(modelJson);
    emit(JournalKind::Session, 0);
}

void JournalWriter::close() {
    if (out_.is_open()) {
        out_.close();
    }
}

void JournalWriter::flightStart(uint64_t tUs, uint64_t flightId) {
    put(&flightId, sizeof(flightId));
    emit(JournalKind::FlightStart, tUs);
}

void JournalWriter::phaseStart(uint64_t tUs, const std::string& name, const std::string& intent) {
    putString(name);
    putString(intent);
    emit(JournalKind::PhaseStart, tUs);
}

void JournalWriter::event(uint64_t tUs, const std::string& text) {
    putString(text);
    emit(JournalKind::Event, tUs);
}

void JournalWriter::cloud(uint64_t tUs, const PointCloud& cloud, uint16_t throttle) {
    JournalCloudHead head{};
    head.sequence = cloud.sequence;
    head.captureTimestampUs = cloud.captureTimestampUs;
    head.matrixWidth = clampCount(cloud.matrixWidth);
    head.matrixHeight = clampCount(cloud.matrixHeight);
    head.throttle = throttle;
    head.pointCount = clampCount(cloud.points.size());
    put(&head, sizeof(head));
    for (size_t index = 0; index < head.pointCount; ++index) {
        const TrackedPoint& source = cloud.points[index];
        const JournalPoint point{ source.id, source.x, source.y, source.trackError };
        put(&point, sizeof(point));
    }
    emit(JournalKind::Cloud, tUs);
}

void JournalWriter::vertical(uint64_t tUs, const VisualChannelReport& report) {
    const JournalVertical record = journalVertical(report);
    put(&record, sizeof(record));
    emit(JournalKind::Vertical, tUs);
}

void JournalWriter::verticalRestart(uint64_t tUs) {
    emit(JournalKind::VerticalRestart, tUs);
}

void JournalWriter::sceneAnchor(uint64_t tUs) {
    emit(JournalKind::SceneAnchor, tUs);
}

void JournalWriter::motion(uint64_t tUs, uint64_t sequence, const PictureMotion& motion) {
    JournalMotion record{};
    record.sequence = sequence;
    record.heightPx = motion.of(MotionChannel::Height);
    record.sidewaysPx = motion.of(MotionChannel::Sideways);
    record.forwardPx = motion.of(MotionChannel::Forward);
    record.rollDegrees = motion.of(MotionChannel::Roll);
    record.pitchDegrees = motion.of(MotionChannel::Pitch);
    record.yawDegrees = motion.of(MotionChannel::Yaw);
    record.residualPx = static_cast<float>(motion.residualPx);
    record.pointsUsed = clampCount(motion.pointsUsed);
    record.valid = motion.valid ? 1 : 0;
    put(&record, sizeof(record));
    emit(JournalKind::Motion, tUs);
}

void JournalWriter::stick(uint64_t tUs, const ControllerStick& stick) {
    const JournalStick record{ stick.throttle, stick.yaw, stick.pitch, stick.roll, stick.flightMode, 0 };
    put(&record, sizeof(record));
    emit(JournalKind::Stick, tUs);
}

void JournalWriter::flightEnd(
    uint64_t tUs,
    JournalOutcome outcome,
    const std::string& phase,
    const std::string& message,
    JournalEnding ending) {
    const uint8_t code = static_cast<uint8_t>(outcome);
    put(&code, sizeof(code));
    putString(phase);
    putString(message);
    const uint8_t endingCode = static_cast<uint8_t>(ending);
    put(&endingCode, sizeof(endingCode));
    emit(JournalKind::FlightEnd, tUs);
    out_.flush();
}

void JournalWriter::put(const void* data, size_t bytes) {
    const char* begin = static_cast<const char*>(data);
    payload_.insert(payload_.end(), begin, begin + bytes);
}

void JournalWriter::putString(const std::string& text) {
    const uint16_t length = clampCount(text.size());
    put(&length, sizeof(length));
    put(text.data(), length);
}

void JournalWriter::emit(JournalKind kind, uint64_t tUs) {
    JournalRecordHeader header{};
    header.kind = static_cast<uint16_t>(kind);
    header.bytes = static_cast<uint32_t>(payload_.size());
    header.tUs = tUs;
    if (out_.is_open()) {
        out_.write(reinterpret_cast<const char*>(&header), sizeof(header));
        out_.write(payload_.data(), static_cast<std::streamsize>(payload_.size()));
    }
    payload_.clear();
}
