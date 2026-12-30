#pragma once

#include "common/FlightSignal.hpp"

#include <cstdint>

#include <windows.h>

// Announces the start and the end of a flight in shared memory, for observers such as the
// video recorder. Nobody has to listen: without the mapping the flight runs as before.
// The destructor ends a flight that began and did not end, also on an exception.
class FlightSignal {
public:
    ~FlightSignal();

    void begin(uint64_t flightId);
    void end();

private:
    void close();

    HANDLE mapping_ = nullptr;
    FlightSignalMapping* header_ = nullptr;
    bool underWay_ = false;
};
