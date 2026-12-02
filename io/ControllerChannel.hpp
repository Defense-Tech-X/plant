#pragma once

#include "io/ControllerProtocol.hpp"

#include <atomic>
#include <cstdint>

#include <windows.h>

struct ControllerStick {
    uint16_t throttle = kAxisMin;
    uint16_t yaw = kAxisCenter;
    uint16_t pitch = kAxisCenter;
    uint16_t roll = kAxisCenter;
    uint8_t flightMode = kFlightModeAngle;
};

class ControllerChannel {
public:
    void setup();
    void shutdown();

    bool read(ControllerStick& stick);
    bool write(const ControllerStick& stick);
    bool open() const { return device_ != INVALID_HANDLE_VALUE; }
    bool failed() const { return failed_.load(); }

private:
    void fail(const char* message);

    HANDLE device_ = INVALID_HANDLE_VALUE;
    uint16_t featureLength_ = 0;
    std::atomic<bool> failed_{ false };
};
