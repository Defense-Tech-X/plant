#pragma once

#include "io/ControllerChannel.hpp"
#include "common/Observation.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct DiagnosticSample {
    uint64_t sequence = 0;
    uint64_t captureTimestampUs = 0;
    uint64_t commandTimestampUs = 0;
    uint32_t status = 0;
    uint32_t stale = 0;
    uint32_t reason = 0;
    uint64_t staleAgeUs = 0;
    float y[4] = {};
    float dyDt[4] = {};
    float centerShiftX = 0.0f;
    float centerShiftY = 0.0f;
    float medianLkEigen = 0.0f;
    uint32_t referenceCount = 0;
    uint32_t matchedCount = 0;
    uint32_t inlierCount = 0;
    float inlierRatio = 0.0f;
    float medianFbPx = 0.0f;
    float medianResidualPx = 0.0f;
    float p95ResidualPx = 0.0f;
    float coverage = 0.0f;
    uint16_t throttle = 0;
    uint16_t yaw = 0;
    uint16_t pitch = 0;
    uint16_t roll = 0;
    char phase[16] = {};
};

class SessionLog {
public:
    void open(uint64_t sessionId, const std::string& rootDir = "sessions", const std::string& appTag = "session");
    void close();
    void noteKeyframe(const ObservationSample& sample);
    void noteSample(const DiagnosticSample& sample);
    const std::string& directory() const { return directory_; }
    const std::string& keyframePath() const { return keyframePath_; }
    const std::string& logPath() const { return logPath_; }
    uint32_t dropped() const { return dropped_.load(); }

private:
    struct Item {
        int kind = 0;
        DiagnosticSample sample;
    };

    void publishSnapshot(const DiagnosticSample& sample);
    void writerLoop();
    void writeSample(std::FILE* file, const DiagnosticSample& sample);
    void writeKeyframe(std::FILE* file);

    std::string directory_;
    std::string keyframePath_;
    std::string logPath_;
    std::string appTag_;
    uint64_t sessionId_ = 0;
    std::vector<ObservationPoint> keyframePoints_;
    uint64_t keyframeTimeUs_ = 0;
    std::mutex keyframeMutex_;

    std::mutex mutex_;
    std::condition_variable ready_;
    std::vector<Item> queue_;
    std::thread writer_;
    std::atomic<bool> running_{ false };
    std::atomic<uint32_t> dropped_{ 0 };

    HANDLE telemetryMapping_ = nullptr;
    HoldTelemetrySnapshot* telemetry_ = nullptr;
};
