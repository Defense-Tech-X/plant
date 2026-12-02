#include "io/TrackResetRequest.hpp"

#include "common/IpcAtomics.hpp"

#include <stdexcept>

TrackResetRequest::~TrackResetRequest() {
    close();
}

void TrackResetRequest::send() {
    close();
    mapping_ = OpenFileMappingW(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, kTrackResetMappingName);
    if (!mapping_) {
        throw std::runtime_error("vision track reset is not available; start vision-client");
    }
    header_ = static_cast<TrackResetMapping*>(
        MapViewOfFile(mapping_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(TrackResetMapping)));
    if (!header_ || header_->magic != kTrackResetMagic || header_->version != kTrackResetVersion) {
        close();
        throw std::runtime_error("vision track reset mapping has the wrong schema");
    }
    ticket_ = incrementU64(header_->request);
}

bool TrackResetRequest::applied() const {
    return header_ != nullptr && loadU64(header_->applied) == ticket_;
}

void TrackResetRequest::close() {
    if (header_) {
        UnmapViewOfFile(header_);
        header_ = nullptr;
    }
    if (mapping_) {
        CloseHandle(mapping_);
        mapping_ = nullptr;
    }
}
