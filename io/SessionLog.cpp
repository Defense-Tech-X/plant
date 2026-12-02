#include "io/SessionLog.hpp"

#include "common/IpcAtomics.hpp"

#include <cstdio>
#include <cstring>

namespace {

constexpr size_t kQueueCapacity = 512;

const char* statusName(uint32_t status) {
    switch (static_cast<ObservationStatus>(status)) {
    case ObservationStatus::Valid:
        return "valid";
    case ObservationStatus::Degraded:
        return "degraded";
    case ObservationStatus::Lost:
        return "lost";
    case ObservationStatus::Idle:
        break;
    }
    return "idle";
}

void appendReason(std::string& text, uint32_t reason, uint32_t bit, const char* name) {
    if ((reason & bit) == 0) {
        return;
    }
    if (!text.empty()) {
        text += ",";
    }
    text += name;
}

std::string reasonText(uint32_t reason) {
    std::string text;
    appendReason(text, reason, kReasonTooFewPoints, "too_few_points");
    appendReason(text, reason, kReasonLowCoverage, "low_coverage");
    appendReason(text, reason, kReasonLkFail, "lk_fail");
    appendReason(text, reason, kReasonHighFb, "high_fb");
    appendReason(text, reason, kReasonBadPatch, "bad_patch");
    appendReason(text, reason, kReasonAffineFail, "affine_fail");
    appendReason(text, reason, kReasonLowInliers, "low_inliers");
    appendReason(text, reason, kReasonHighResidual, "high_residual");
    appendReason(text, reason, kReasonStaleTimeout, "stale_timeout");
    appendReason(text, reason, kReasonGeometry, "geometry_changed");
    appendReason(text, reason, kReasonKeyframeIo, "keyframe_io");
    return text;
}

} // namespace

void SessionLog::open(uint64_t sessionId, const std::string& rootDir, const std::string& appTag) {
    sessionId_ = sessionId;
    appTag_ = appTag;
    CreateDirectoryA(rootDir.c_str(), nullptr);
    directory_ = rootDir + "/" + std::to_string(sessionId);
    keyframePath_ = directory_ + "/keyframe.png";
    logPath_ = directory_ + "/telemetry.jsonl";
    CreateDirectoryA(directory_.c_str(), nullptr);
    char absolutePath[MAX_PATH];
    const DWORD absoluteLength = GetFullPathNameA(keyframePath_.c_str(), MAX_PATH, absolutePath, nullptr);
    if (absoluteLength > 0 && absoluteLength < MAX_PATH) {
        keyframePath_ = absolutePath;
    }

    telemetryMapping_ = CreateFileMappingW(
        INVALID_HANDLE_VALUE,
        nullptr,
        PAGE_READWRITE,
        0,
        static_cast<DWORD>(sizeof(HoldTelemetrySnapshot)),
        kHoldTelemetryMappingName);
    if (telemetryMapping_) {
        telemetry_ = static_cast<HoldTelemetrySnapshot*>(MapViewOfFile(
            telemetryMapping_,
            FILE_MAP_ALL_ACCESS,
            0,
            0,
            sizeof(HoldTelemetrySnapshot)));
        if (telemetry_) {
            std::memset(telemetry_, 0, sizeof(HoldTelemetrySnapshot));
            telemetry_->schemaBytes = static_cast<uint32_t>(sizeof(HoldTelemetrySnapshot));
            telemetry_->sessionId = sessionId_;
        }
    }

    running_.store(true);
    writer_ = std::thread([this] { writerLoop(); });
}

void SessionLog::close() {
    if (!running_.exchange(false) && !writer_.joinable()) {
        return;
    }
    ready_.notify_all();
    if (writer_.joinable()) {
        writer_.join();
    }
    if (telemetry_) {
        UnmapViewOfFile(telemetry_);
        telemetry_ = nullptr;
    }
    if (telemetryMapping_) {
        CloseHandle(telemetryMapping_);
        telemetryMapping_ = nullptr;
    }
}

void SessionLog::noteKeyframe(const ObservationSample& sample) {
    std::lock_guard lock(keyframeMutex_);
    keyframeTimeUs_ = sample.captureTimestampUs;
    keyframePoints_.assign(sample.points, sample.points + sample.pointCount);
    Item item;
    item.kind = 1;
    {
        std::lock_guard queueLock(mutex_);
        if (queue_.size() < kQueueCapacity) {
            queue_.push_back(item);
            ready_.notify_one();
        } else {
            dropped_.fetch_add(1);
        }
    }
}

void SessionLog::publishSnapshot(const DiagnosticSample& sample) {
    if (telemetry_ == nullptr) {
        return;
    }
    HoldTelemetrySnapshot& slot = *telemetry_;
    const uint64_t odd = seqlockBegin(slot.seqlock);
    const uint64_t preserved = slot.seqlock;
    slot.schemaBytes = static_cast<uint32_t>(sizeof(HoldTelemetrySnapshot));
    slot.locked = 1;
    slot.status = sample.status;
    slot.stale = sample.stale;
    slot.reason = sample.reason;
    slot.sessionId = sessionId_;
    slot.frameSequence = sample.sequence;
    slot.captureTimestampUs = sample.captureTimestampUs;
    slot.commandTimestampUs = sample.commandTimestampUs;
    slot.staleAgeUs = sample.staleAgeUs;
    for (int index = 0; index < 4; ++index) {
        slot.y[index] = sample.y[index];
        slot.dyDt[index] = sample.dyDt[index];
    }
    slot.centerShiftX = sample.centerShiftX;
    slot.centerShiftY = sample.centerShiftY;
    slot.medianLkEigen = sample.medianLkEigen;
    slot.referenceCount = sample.referenceCount;
    slot.matchedCount = sample.matchedCount;
    slot.inlierCount = sample.inlierCount;
    slot.inlierRatio = sample.inlierRatio;
    slot.medianFbPx = sample.medianFbPx;
    slot.medianResidualPx = sample.medianResidualPx;
    slot.p95ResidualPx = sample.p95ResidualPx;
    slot.coverage = sample.coverage;
    slot.droppedLogs = dropped_.load();
    slot.throttle = sample.throttle;
    slot.yaw = sample.yaw;
    slot.pitch = sample.pitch;
    slot.roll = sample.roll;
    std::memcpy(slot.phase, sample.phase, sizeof(slot.phase));
    slot.seqlock = preserved;
    seqlockPublish(slot.seqlock, odd);
}

void SessionLog::noteSample(const DiagnosticSample& sample) {
    publishSnapshot(sample);
    std::lock_guard lock(mutex_);
    if (queue_.size() >= kQueueCapacity) {
        dropped_.fetch_add(1);
        return;
    }
    Item item;
    item.kind = 2;
    item.sample = sample;
    queue_.push_back(item);
    ready_.notify_one();
}

void SessionLog::writeSample(std::FILE* file, const DiagnosticSample& sample) {
    const std::string reason = reasonText(sample.reason);
    std::fprintf(
        file,
        "{\"type\":\"sample\",\"seq\":%llu,\"captureUs\":%llu,\"commandUs\":%llu,"
        "\"phase\":\"%s\",\"status\":\"%s\",\"reason\":\"%s\",\"stale\":%u,\"staleAgeUs\":%llu,"
        "\"y\":[%.6g,%.6g,%.6g,%.6g],\"dydt\":[%.6g,%.6g,%.6g,%.6g],"
        "\"centerPx\":[%.4f,%.4f],"
        "\"quality\":{\"reference\":%u,\"matched\":%u,\"inliers\":%u,\"inlierRatio\":%.4f,"
        "\"medianFb\":%.4f,\"medianResidual\":%.4f,\"p95Residual\":%.4f,\"coverage\":%.4f,\"medianLkEigen\":%.6g},"
        "\"stick\":{\"throttle\":%u,\"yaw\":%u,\"pitch\":%u,\"roll\":%u},\"dropped\":%u}\n",
        static_cast<unsigned long long>(sample.sequence),
        static_cast<unsigned long long>(sample.captureTimestampUs),
        static_cast<unsigned long long>(sample.commandTimestampUs),
        sample.phase,
        statusName(sample.status),
        reason.c_str(),
        sample.stale,
        static_cast<unsigned long long>(sample.staleAgeUs),
        sample.y[0],
        sample.y[1],
        sample.y[2],
        sample.y[3],
        sample.dyDt[0],
        sample.dyDt[1],
        sample.dyDt[2],
        sample.dyDt[3],
        sample.centerShiftX,
        sample.centerShiftY,
        sample.referenceCount,
        sample.matchedCount,
        sample.inlierCount,
        sample.inlierRatio,
        sample.medianFbPx,
        sample.medianResidualPx,
        sample.p95ResidualPx,
        sample.coverage,
        sample.medianLkEigen,
        sample.throttle,
        sample.yaw,
        sample.pitch,
        sample.roll,
        dropped_.load());
}

void SessionLog::writeKeyframe(std::FILE* file) {
    std::vector<ObservationPoint> points;
    uint64_t timeUs = 0;
    {
        std::lock_guard lock(keyframeMutex_);
        points = keyframePoints_;
        timeUs = keyframeTimeUs_;
    }
    std::fprintf(
        file,
        "{\"type\":\"keyframe\",\"captureUs\":%llu,\"path\":\"%s\",\"points\":[",
        static_cast<unsigned long long>(timeUs),
        keyframePath_.c_str());
    for (size_t index = 0; index < points.size(); ++index) {
        if (index != 0) {
            std::fputc(',', file);
        }
        std::fprintf(
            file,
            "{\"id\":%d,\"x\":%.3f,\"y\":%.3f}",
            points[index].id,
            points[index].x,
            points[index].y);
    }
    std::fprintf(file, "]}\n");
}

void SessionLog::writerLoop() {
    std::FILE* file = nullptr;
    if (fopen_s(&file, logPath_.c_str(), "wb") != 0 || file == nullptr) {
        return;
    }
    std::fprintf(
        file,
        "{\"type\":\"session\",\"sessionId\":%llu,\"app\":\"%s\",\"timeSource\":\"qpc-us\","
        "\"kFbRejectPx\":%.3f,\"kMinInlierRatio\":%.3f,\"kMaxMedianResidualPx\":%.3f,"
        "\"kMaxP95ResidualPx\":%.3f,\"kMinCoverage\":%.3f}\n",
        static_cast<unsigned long long>(sessionId_),
        appTag_.c_str(),
        kFbRejectPx,
        kMinInlierRatio,
        kMaxMedianResidualPx,
        kMaxP95ResidualPx,
        kMinCoverage);

    while (true) {
        Item item;
        {
            std::unique_lock lock(mutex_);
            ready_.wait(lock, [this] { return !queue_.empty() || !running_.load(); });
            if (queue_.empty()) {
                break;
            }
            item = queue_.front();
            queue_.erase(queue_.begin());
        }
        if (item.kind == 1) {
            writeKeyframe(file);
        } else {
            writeSample(file, item.sample);
        }
    }
    std::fflush(file);
    std::fclose(file);
}
