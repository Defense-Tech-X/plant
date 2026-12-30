#pragma once

#include "model/StickCalibration.hpp"
#include "model/VerticalDynamics.hpp"

#include <string>

inline constexpr const char* kPlantModelSchemaVersion = "3";

// Plant model file (plant/models/active.json): stick operating points and per-axis
// grey-box coefficients. Read-only for the code that flies: the coefficients come from the offline
// analysis of accepted flights (analysis/model_check.py) and are written into the file by hand.
// Only the vertical channel is identified so far; see ROADMAP.md.
// "basis" in the file records the scales the coefficients are expressed in: flight mode,
// each stick's range and neutral (ControllerProtocol), the visual step. It is not checked on load
// yet; toJson writes the current constants.
class PlantModel {
public:
    static std::string defaultActivePath();

    // Tolerant reader: unknown keys (older schemas) are ignored.
    // Returns false only when the file is missing or empty.
    bool load(const std::string& path);
    std::string toJson() const;

    const StickCalibration& sticks() const { return sticks_; }

    const VerticalDynamics& vertical() const { return vertical_; }

private:
    StickCalibration sticks_{};
    VerticalDynamics vertical_{};
};
