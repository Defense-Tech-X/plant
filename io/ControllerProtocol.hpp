#pragma once

#include <cstdint>

// Same 10-byte feeder feature report as control/driver/src/controller_protocol.h
// and control/feeder/src/protocol.js.

inline constexpr uint16_t kVendorId = 0xDEED;
inline constexpr uint16_t kProductId = 0xFEED;
inline constexpr uint16_t kFeederUsagePage = 0xFF00;
inline constexpr uint16_t kFeederUsage = 0x01;
inline constexpr uint8_t kFeederReportId = 2;

inline constexpr uint16_t kAxisMin = 0;
inline constexpr uint16_t kAxisCenter = 16384;
inline constexpr uint16_t kAxisMax = 32767;

inline constexpr uint8_t kFlightModeAngle = 0;
inline constexpr uint8_t kFlightModeAcro = 1;

#pragma pack(push, 1)
struct StateReport {
    uint8_t reportId;
    uint16_t throttle;
    uint16_t yaw;
    uint16_t pitch;
    uint16_t roll;
    uint8_t flightMode;
};
#pragma pack(pop)

static_assert(sizeof(StateReport) == 10);
