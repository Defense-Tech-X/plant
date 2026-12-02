#include "io/PointsReader.hpp"

#include "common/IpcAtomics.hpp"

#include <cstdio>
#include <cstring>
#include <stdexcept>

void PointsReader::fail(const char* message) {
    failed_ = true;
    std::fprintf(stderr, "PointsReader: %s\n", message);
}

void PointsReader::setup() {
    mapping_ = OpenFileMappingW(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, kPointsMappingName);
    if (!mapping_) {
        throw std::runtime_error(
            "Shared memory Local\\VisionPoints is not available. Start vision-client.exe first.");
    }

    header_ = static_cast<SharedPointsHeader*>(MapViewOfFile(
        mapping_,
        FILE_MAP_READ | FILE_MAP_WRITE,
        0,
        0,
        sizeof(SharedPointsHeader)));
    if (!header_) {
        throw std::runtime_error("MapViewOfFile Local\\VisionPoints failed");
    }
    if (header_->magic != kSharedPointsMagic || header_->version != kSharedPointsVersion) {
        throw std::runtime_error("shared points magic/version mismatch");
    }
    if (header_->maxPoints != kMaxTrackedPoints) {
        throw std::runtime_error("shared points capacity mismatch");
    }
}

bool PointsReader::tryCopyNew(PointCloud& out) {
    if (failed_ || !header_) {
        return false;
    }

    for (int attempt = 0; attempt < 8; ++attempt) {
        const uint64_t seqA = loadU64(header_->latestSequence);
        if (seqA == 0 || seqA == lastSequence_) {
            return false;
        }
        const uint32_t slotIndex = loadU32(header_->latestSlot);
        const uint64_t seqB = loadU64(header_->latestSequence);
        if (seqA != seqB) {
            continue;
        }
        if (slotIndex >= kPointSlotCount) {
            fail("latest points slot is out of range");
            return false;
        }

        PointSlot& slot = header_->slots[slotIndex];
        const uint64_t lock1 = loadU64(slot.seqlock);
        if ((lock1 & 1ull) != 0) {
            continue;
        }
        const uint64_t sequence = slot.sequence;
        const uint64_t timestamp = slot.captureTimestampUs;
        const uint32_t count = slot.count;
        if (count > kMaxTrackedPoints) {
            continue;
        }
        out.points.resize(count);
        if (count > 0) {
            std::memcpy(out.points.data(), slot.points, sizeof(TrackedPoint) * count);
        }
        const uint64_t lock2 = loadU64(slot.seqlock);
        const uint64_t seqC = loadU64(header_->latestSequence);
        if (lock1 != lock2 || sequence != seqA || seqC != seqA) {
            continue;
        }

        out.sequence = sequence;
        out.captureTimestampUs = timestamp;
        out.matrixWidth = header_->matrixWidth;
        out.matrixHeight = header_->matrixHeight;
        lastSequence_ = sequence;
        return true;
    }
    return false;
}

void PointsReader::shutdown() {
    if (header_) {
        UnmapViewOfFile(header_);
        header_ = nullptr;
    }
    if (mapping_) {
        CloseHandle(mapping_);
        mapping_ = nullptr;
    }
}
