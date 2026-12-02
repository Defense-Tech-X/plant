#pragma once

#include "common/Observation.hpp"

#include <string>

#include <windows.h>

class ObservationChannel {
public:
    void setup();
    void shutdown();
    void requestLock(uint64_t sessionId, const std::string& keyframePath);
    bool readLatest(ObservationSample& sample) const;

private:
    HANDLE mapping_ = nullptr;
    ObservationMapping* header_ = nullptr;
};
