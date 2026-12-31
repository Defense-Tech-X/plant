#pragma once

#include "model/HorizontalDynamics.hpp"
#include "model/StickCalibration.hpp"
#include "model/VerticalDynamics.hpp"

#include <string>

inline constexpr const char* kPlantModelSchemaVersion = "4";

// Plant model file (plant/models/active.json): stick operating points and per-axis
// grey-box coefficients. Read-only for the code that flies: the coefficients come from the offline
// analysis of accepted flights (analysis/model_check.py) and are written into the file by hand.
// An axis missing in the file is not known() and cannot be held; see ROADMAP.md for what is identified.
// "basis" in the file records the scales the coefficients are expressed in: flight mode,
// each stick's range and neutral (ControllerProtocol), the visual step. It is not checked on load
// yet; toJson writes the current constants.
class PlantModel {
public:
    static std::string defaultActivePath();

    // Tolerant reader: unknown keys (older schemas) are ignored.
    // Returns false only when the file is missing or empty.
    bool load(const std::string& path);
    // The same from the text of such a file, e.g. the model a journal starts with.
    bool read(const std::string& text);
    std::string toJson() const;

    const StickCalibration& sticks() const { return sticks_; }

    const VerticalDynamics& vertical() const { return vertical_; }

    const HorizontalDynamics& along(HorizontalAxis axis) const {
        return axis == HorizontalAxis::Sideways ? sideways_ : forward_;
    }

private:
    StickCalibration sticks_{};
    VerticalDynamics vertical_{};
    HorizontalDynamics sideways_{};
    HorizontalDynamics forward_{};
};
