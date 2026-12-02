#include "io/ControllerChannel.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <hidsdi.h>
#include <hidpi.h>
#include <setupapi.h>

namespace {

std::string winError(const char* action) {
    return std::string(action) + " failed (win32=" + std::to_string(GetLastError()) + ")";
}

bool deviceReady(HANDLE device, uint16_t featureLength) {
    return device != INVALID_HANDLE_VALUE && featureLength >= sizeof(StateReport);
}

void encodeReport(StateReport* report, const ControllerStick& stick) {
    report->reportId = kFeederReportId;
    report->throttle = stick.throttle;
    report->yaw = stick.yaw;
    report->pitch = stick.pitch;
    report->roll = stick.roll;
    report->flightMode = stick.flightMode;
}

ControllerStick decodeReport(const StateReport* report) {
    ControllerStick stick;
    stick.throttle = report->throttle;
    stick.yaw = report->yaw;
    stick.pitch = report->pitch;
    stick.roll = report->roll;
    stick.flightMode = report->flightMode;
    return stick;
}

} // namespace

void ControllerChannel::fail(const char* message) {
    failed_.store(true);
    throw std::runtime_error(message);
}

void ControllerChannel::setup() {
    GUID hidGuid{};
    HidD_GetHidGuid(&hidGuid);
    HDEVINFO devices = SetupDiGetClassDevsW(
        &hidGuid,
        nullptr,
        nullptr,
        DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (devices == INVALID_HANDLE_VALUE) {
        throw std::runtime_error(winError("SetupDiGetClassDevsW"));
    }

    SP_DEVICE_INTERFACE_DATA interfaceData{};
    interfaceData.cbSize = sizeof(interfaceData);
    for (DWORD index = 0; SetupDiEnumDeviceInterfaces(devices, nullptr, &hidGuid, index, &interfaceData); ++index) {
        DWORD required = 0;
        SetupDiGetDeviceInterfaceDetailW(devices, &interfaceData, nullptr, 0, &required, nullptr);
        if (required < sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W)) {
            continue;
        }

        std::vector<uint8_t> storage(required);
        auto* detail = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA_W*>(storage.data());
        detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
        if (!SetupDiGetDeviceInterfaceDetailW(devices, &interfaceData, detail, required, nullptr, nullptr)) {
            continue;
        }

        HANDLE device = CreateFileW(
            detail->DevicePath,
            GENERIC_READ | GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            nullptr,
            OPEN_EXISTING,
            FILE_FLAG_OVERLAPPED,
            nullptr);
        if (device == INVALID_HANDLE_VALUE) {
            continue;
        }

        HIDD_ATTRIBUTES attributes{};
        attributes.Size = sizeof(attributes);
        if (!HidD_GetAttributes(device, &attributes) ||
            attributes.VendorID != kVendorId ||
            attributes.ProductID != kProductId) {
            CloseHandle(device);
            continue;
        }

        PHIDP_PREPARSED_DATA preparsed = nullptr;
        if (!HidD_GetPreparsedData(device, &preparsed)) {
            CloseHandle(device);
            continue;
        }
        HIDP_CAPS caps{};
        const NTSTATUS capsStatus = HidP_GetCaps(preparsed, &caps);
        HidD_FreePreparsedData(preparsed);
        if (capsStatus != HIDP_STATUS_SUCCESS ||
            caps.UsagePage != kFeederUsagePage ||
            caps.Usage != kFeederUsage) {
            CloseHandle(device);
            continue;
        }
        if (caps.FeatureReportByteLength < sizeof(StateReport)) {
            CloseHandle(device);
            SetupDiDestroyDeviceInfoList(devices);
            throw std::runtime_error("feeder feature report is shorter than 10 bytes");
        }

        featureLength_ = caps.FeatureReportByteLength;
        device_ = device;
        break;
    }

    SetupDiDestroyDeviceInfoList(devices);
    if (device_ == INVALID_HANDLE_VALUE) {
        throw std::runtime_error(
            "VirtualDroneController feeder channel not found. Install the driver and do not run feeder.");
    }
}

bool ControllerChannel::read(ControllerStick& stick) {
    if (!deviceReady(device_, featureLength_)) {
        return false;
    }

    std::vector<uint8_t> buffer(featureLength_, 0);
    buffer[0] = kFeederReportId;
    if (!HidD_GetFeature(device_, buffer.data(), featureLength_)) {
        fail(winError("HidD_GetFeature").c_str());
    }

    stick = decodeReport(reinterpret_cast<const StateReport*>(buffer.data()));
    return true;
}

bool ControllerChannel::write(const ControllerStick& stick) {
    if (!deviceReady(device_, featureLength_)) {
        return false;
    }

    std::vector<uint8_t> buffer(featureLength_, 0);
    encodeReport(reinterpret_cast<StateReport*>(buffer.data()), stick);
    if (!HidD_SetFeature(device_, buffer.data(), featureLength_)) {
        fail(winError("HidD_SetFeature").c_str());
    }
    return true;
}

void ControllerChannel::shutdown() {
    if (device_ != INVALID_HANDLE_VALUE) {
        CloseHandle(device_);
        device_ = INVALID_HANDLE_VALUE;
    }
}
