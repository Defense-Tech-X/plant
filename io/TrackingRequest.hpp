#pragma once

#include "common/TrackRequests.hpp"

#include <cstdint>

#include <windows.h>

// Asks vision-client to do something with its points and reports when it has done so.
class TrackingRequest {
public:
    enum class Kind {
        // Detect new points.
        Reset,
        // Take the present picture as the reference the points are placed against.
        Anchor,
    };

    explicit TrackingRequest(Kind kind) : kind_(kind) {}
    ~TrackingRequest();

    // Throws when vision-client has not created the mapping or its schema differs.
    void send();
    bool applied() const;

private:
    TrackRequest& request() const { return kind_ == Kind::Reset ? header_->reset : header_->anchor; }
    void close();

    Kind kind_;
    HANDLE mapping_ = nullptr;
    TrackRequestsMapping* header_ = nullptr;
    uint64_t ticket_ = 0;
};
