#include "io/FlightSignal.hpp"

#include "common/IpcAtomics.hpp"

#include <cstdio>
#include <cstring>

FlightSignal::~FlightSignal() {
    end();
    close();
}

void FlightSignal::begin(uint64_t flightId) {
    end();
    if (!header_) {
        SetLastError(0);
        mapping_ = CreateFileMappingW(
            INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
            static_cast<DWORD>(sizeof(FlightSignalMapping)), kFlightSignalMappingName);
        const bool alreadyExisted = GetLastError() == ERROR_ALREADY_EXISTS;
        header_ = mapping_ ? static_cast<FlightSignalMapping*>(MapViewOfFile(
            mapping_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(FlightSignalMapping))) : nullptr;
        if (!header_) {
            std::fprintf(stderr, "flight signal: shared memory is not available; flying without it\n");
            close();
            return;
        }
        if (!alreadyExisted || header_->magic != kFlightSignalMagic || header_->version != kFlightSignalVersion) {
            std::memset(header_, 0, sizeof(FlightSignalMapping));
            header_->magic = kFlightSignalMagic;
            header_->version = kFlightSignalVersion;
        }
    }
    // A writer that died mid-flight left started ahead of ended: that flight is over.
    storeU64(header_->ended, loadU64(header_->started));
    storeU64(header_->flightId, flightId);
    incrementU64(header_->started);
    underWay_ = true;
}

void FlightSignal::end() {
    if (!underWay_ || !header_) {
        return;
    }
    incrementU64(header_->ended);
    underWay_ = false;
}

void FlightSignal::close() {
    if (header_) {
        UnmapViewOfFile(header_);
        header_ = nullptr;
    }
    if (mapping_) {
        CloseHandle(mapping_);
        mapping_ = nullptr;
    }
}
