#pragma once

#include <cstdint>

// Thresholds for measureShift (motion/PointShift).
// Image Y grows downward, X to the right.
// Feature points moving down (positive medianDy) means the camera/drone climbed.
// Matrix is ~320x180.
inline constexpr float kStillSpeedPx = 0.40f;
inline constexpr float kClimbMedianDyPx = 0.75f;
inline constexpr uint32_t kMinMatchedPoints = 8;
inline constexpr uint32_t kMinConfirmPoints = 3;
inline constexpr int kMinIntegerDy = 1;
inline constexpr int kMinIntegerDx = 1;
