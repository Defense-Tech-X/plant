#pragma once

#include "common/SharedPoints.hpp"

#include <cstdint>
#include <vector>

#include <windows.h>

struct PointCloud {
    uint64_t sequence = 0;
    uint64_t captureTimestampUs = 0;
    uint32_t matrixWidth = 0;
    uint32_t matrixHeight = 0;
    std::vector<TrackedPoint> points;
};

class PointsReader {
public:
    void setup();
    void shutdown();

    bool tryCopyNew(PointCloud& out);
    bool failed() const { return failed_; }

private:
    void fail(const char* message);

    HANDLE mapping_ = nullptr;
    SharedPointsHeader* header_ = nullptr;
    uint64_t lastSequence_ = 0;
    bool failed_ = false;
};
