#pragma once

#include "model/StickCalibration.hpp"
#include "model/VerticalDynamics.hpp"

#include <string>

inline constexpr const char* kPlantModelSchemaVersion = "3";

// Plant model file (plant/models/active.json): stick operating points and per-axis
// grey-box coefficients grown one calibrate experiment at a time.
// Only the vertical channel is identified so far; see ROADMAP.md.
// "basis" in the file records the scales the coefficients are expressed in: flight mode,
// each stick's range and neutral (ControllerProtocol), the visual step. It is written from
// the current constants and is not checked on load yet.
class PlantModel {
public:
    static std::string defaultActivePath();

    // Tolerant reader: unknown keys (older schemas) are ignored.
    // Returns false only when the file is missing or empty.
    bool load(const std::string& path);
    bool save(const std::string& path) const;
    std::string toJson() const;

    const StickCalibration& sticks() const { return sticks_; }
    void setSticks(const StickCalibration& sticks) { sticks_ = sticks; }

    const VerticalDynamics& vertical() const { return vertical_; }
    void setVertical(const VerticalDynamics& vertical) { vertical_ = vertical; }

private:
    StickCalibration sticks_{};
    VerticalDynamics vertical_{};
};
