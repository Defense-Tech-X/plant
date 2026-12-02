#pragma once

#include "common/SharedPoints.hpp"

#include <cstdint>
#include <vector>

// Median shift between two clouds matched by track id (image Y grows downward).
struct PointShift {
    bool valid = false;
    uint32_t matched = 0;
    float medianDx = 0.0f;
    float medianDy = 0.0f;
    bool still = false;
    bool climbing = false;
    bool descending = false;
    bool driftingRight = false;
    bool driftingLeft = false;
    bool forward = false;
    bool backward = false;
};

PointShift measureShift(
    const std::vector<TrackedPoint>& from,
    const std::vector<TrackedPoint>& to,
    uint32_t matrixWidth,
    uint32_t matrixHeight);
