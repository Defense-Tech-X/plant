#include "io/TrackingRequest.hpp"

#include "common/IpcAtomics.hpp"

#include <stdexcept>

TrackingRequest::~TrackingRequest() {
    close();
}

void TrackingRequest::send() {
    close();
    mapping_ = OpenFileMappingW(FILE_MAP_READ | FILE_MAP_WRITE, FALSE, kTrackRequestsMappingName);
    if (!mapping_) {
        throw std::runtime_error("vision takes no tracking requests; start vision-client");
    }
    header_ = static_cast<TrackRequestsMapping*>(
        MapViewOfFile(mapping_, FILE_MAP_ALL_ACCESS, 0, 0, sizeof(TrackRequestsMapping)));
    if (!header_ || header_->magic != kTrackRequestsMagic || header_->version != kTrackRequestsVersion) {
        close();
        throw std::runtime_error("vision tracking requests have the wrong schema");
    }
    ticket_ = incrementU64(request().asked);
}

bool TrackingRequest::applied() const {
    return header_ != nullptr && loadU64(request().applied) == ticket_;
}

void TrackingRequest::close() {
    if (header_) {
        UnmapViewOfFile(header_);
        header_ = nullptr;
    }
    if (mapping_) {
        CloseHandle(mapping_);
        mapping_ = nullptr;
    }
}
