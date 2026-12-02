#pragma once

#include <cstdint>

#include <windows.h>

// Monotonic microseconds from the performance counter; the time base of every plant tick.
inline uint64_t qpcNowUs() {
    static const LARGE_INTEGER freq = [] {
        LARGE_INTEGER value{};
        QueryPerformanceFrequency(&value);
        return value;
    }();
    LARGE_INTEGER now{};
    QueryPerformanceCounter(&now);
    return static_cast<uint64_t>((now.QuadPart * 1000000.0) / static_cast<double>(freq.QuadPart));
}
