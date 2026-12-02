#include "io/ObservationChannel.hpp"

#include "common/IpcAtomics.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

void ObservationChannel::setup() {
    mapping_ = OpenFileMappingW(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, kObservationMappingName);
    if (!mapping_) {
        throw std::runtime_error(
            "Shared memory Local\\VisionObservation is not available. Start vision-client.exe first.");
    }
    header_ = static_cast<ObservationMapping*>(MapViewOfFile(
        mapping_,
        FILE_MAP_READ | FILE_MAP_WRITE,
        0,
        0,
        sizeof(ObservationMapping)));
    if (!header_) {
        throw std::runtime_error("MapViewOfFile Local\\VisionObservation failed");
    }
    if (header_->magic != kObservationMagic || header_->version != kObservationVersion ||
        header_->schemaBytes != sizeof(ObservationMapping)) {
        throw std::runtime_error("vision observation schema mismatch");
    }
}

void ObservationChannel::shutdown() {
    if (header_) {
        UnmapViewOfFile(header_);
        header_ = nullptr;
    }
    if (mapping_) {
        CloseHandle(mapping_);
        mapping_ = nullptr;
    }
}

void ObservationChannel::requestLock(uint64_t sessionId, const std::string& keyframePath) {
    if (header_ == nullptr) {
        return;
    }
    ObservationCommand& command = header_->command;
    const uint64_t odd = seqlockBegin(command.seqlock);
    command.sessionId = sessionId;
    command.lockRequest = 1;
    command.pathLength = 0;
    std::memset(command.keyframePath, 0, kKeyframePathBytes);
    if (!keyframePath.empty()) {
        const size_t bytes = std::min(keyframePath.size(), static_cast<size_t>(kKeyframePathBytes - 1));
        std::memcpy(command.keyframePath, keyframePath.data(), bytes);
        command.pathLength = static_cast<uint32_t>(bytes);
    }
    seqlockPublish(command.seqlock, odd);
}

bool ObservationChannel::readLatest(ObservationSample& sample) const {
    if (header_ == nullptr) {
        return false;
    }
    for (int attempt = 0; attempt < 8; ++attempt) {
        const uint64_t first = loadU64(header_->latest.seqlock);
        if ((first & 1ull) != 0 || first == 0) {
            continue;
        }
        sample = header_->latest;
        const uint64_t second = loadU64(header_->latest.seqlock);
        if (first == second) {
            return sample.sequence != 0;
        }
    }
    return false;
}
