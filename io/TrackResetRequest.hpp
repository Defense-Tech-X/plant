#pragma once

#include "common/TrackReset.hpp"

#include <cstdint>

#include <windows.h>

// Asks vision-client to redetect its feature points and reports when it has done so.
class TrackResetRequest {
public:
    ~TrackResetRequest();

    // Throws when vision-client has not created the mapping or its schema differs.
    void send();
    bool applied() const;

private:
    void close();

    HANDLE mapping_ = nullptr;
    TrackResetMapping* header_ = nullptr;
    uint64_t ticket_ = 0;
};
