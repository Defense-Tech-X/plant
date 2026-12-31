#include "model/PlantModel.hpp"
#include "io/ControllerProtocol.hpp"
#include "estimate/VisualVertical.hpp"

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace {

std::string readFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return {};
    }
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

bool isSpace(char c) {
    return c == ' ' || c == '\n' || c == '\r' || c == '\t';
}

// Position right after `"key":` and any whitespace, or npos.
size_t valueStart(const std::string& text, const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    const size_t keyPos = text.find(needle);
    if (keyPos == std::string::npos) {
        return std::string::npos;
    }
    const size_t colon = text.find(':', keyPos + needle.size());
    if (colon == std::string::npos) {
        return std::string::npos;
    }
    size_t pos = colon + 1;
    while (pos < text.size() && isSpace(text[pos])) {
        ++pos;
    }
    return pos;
}

bool extractNumber(const std::string& text, const std::string& key, double& value) {
    const size_t pos = valueStart(text, key);
    if (pos == std::string::npos) {
        return false;
    }
    char* end = nullptr;
    const double number = std::strtod(text.c_str() + pos, &end);
    if (end == text.c_str() + pos) {
        return false;
    }
    value = number;
    return true;
}

// Flat object `"key": { ... }` (no nested braces); empty when absent.
std::string extractBlock(const std::string& text, const std::string& key) {
    const size_t begin = valueStart(text, key);
    if (begin == std::string::npos || begin >= text.size() || text[begin] != '{') {
        return {};
    }
    const size_t end = text.find('}', begin + 1);
    if (end == std::string::npos) {
        return {};
    }
    return text.substr(begin, end - begin + 1);
}

// One stick of the HID report: the scale every stick coefficient is expressed in.
void writeInput(std::ostream& out, const char* name, uint16_t neutral, bool more) {
    out << "      \"" << name << "\": {\"min\": " << kAxisMin << ", \"max\": " << kAxisMax
        << ", \"neutral\": " << neutral << "}" << (more ? "," : "") << "\n";
}

void writeHorizontal(std::ostream& out, const char* name, const HorizontalDynamics& axis, bool more) {
    out << "  \"" << name << "\": {\n";
    out << "    \"deadZone\": " << axis.deadZone << ",\n";
    out << "    \"kTilt\": " << axis.kTilt << ",\n";
    out << "    \"delayS\": " << axis.delayS << ",\n";
    out << "    \"lagS\": " << axis.lagS << ",\n";
    out << "    \"kA\": " << axis.kA << ",\n";
    out << "    \"kX\": " << axis.kX << ",\n";
    out << "    \"trim\": " << axis.trim << ",\n";
    out << "    \"kPlace\": " << axis.kPlace << ",\n";
    out << "    \"kSpeed\": " << axis.kSpeed << "\n";
    out << "  }" << (more ? "," : "") << "\n";
}

void readHorizontal(const std::string& block, HorizontalDynamics& axis) {
    extractNumber(block, "deadZone", axis.deadZone);
    extractNumber(block, "kTilt", axis.kTilt);
    extractNumber(block, "delayS", axis.delayS);
    extractNumber(block, "lagS", axis.lagS);
    extractNumber(block, "kA", axis.kA);
    extractNumber(block, "kX", axis.kX);
    extractNumber(block, "trim", axis.trim);
    extractNumber(block, "kPlace", axis.kPlace);
    extractNumber(block, "kSpeed", axis.kSpeed);
}

} // namespace

std::string PlantModel::defaultActivePath() {
    return "plant/models/active.json";
}

std::string PlantModel::toJson() const {
    std::ostringstream out;
    out << "{\n";
    out << "  \"schemaVersion\": \"" << kPlantModelSchemaVersion << "\",\n";
    out << "  \"basis\": {\n";
    out << "    \"flightMode\": \"angle\",\n";
    out << "    \"inputs\": {\n";
    writeInput(out, "throttle", kAxisMin, true);
    writeInput(out, "yaw", kAxisCenter, true);
    writeInput(out, "pitch", kAxisCenter, true);
    writeInput(out, "roll", kAxisCenter, false);
    out << "    },\n";
    out << "    \"speedWindowUs\": " << kSpeedWindowUs << ",\n";
    out << "    \"motionThresholdPx\": " << kMotionThresholdPx << "\n";
    out << "  },\n";
    out << "  \"sticks\": {\n";
    out << "    \"liftoffThrottle\": " << sticks_.liftoffThrottle << ",\n";
    out << "    \"stopClimbThrottle\": " << sticks_.stopClimbThrottle << ",\n";
    out << "    \"climbOutThrottle\": " << sticks_.climbOutThrottle << "\n";
    out << "  },\n";
    out << "  \"vertical\": {\n";
    out << "    \"kU\": " << vertical_.kU << ",\n";
    out << "    \"kV\": " << vertical_.kV << ",\n";
    out << "    \"kH\": " << vertical_.kH << "\n";
    out << "  },\n";
    writeHorizontal(out, "sideways", sideways_, true);
    writeHorizontal(out, "forward", forward_, false);
    out << "}\n";
    return out.str();
}

bool PlantModel::load(const std::string& path) {
    return read(readFile(path));
}

bool PlantModel::read(const std::string& text) {
    *this = PlantModel{};
    if (text.empty()) {
        return false;
    }

    const std::string sticks = extractBlock(text, "sticks");
    if (!sticks.empty()) {
        extractNumber(sticks, "liftoffThrottle", sticks_.liftoffThrottle);
        extractNumber(sticks, "stopClimbThrottle", sticks_.stopClimbThrottle);
        extractNumber(sticks, "climbOutThrottle", sticks_.climbOutThrottle);
    }

    const std::string vertical = extractBlock(text, "vertical");
    if (!vertical.empty()) {
        extractNumber(vertical, "kU", vertical_.kU);
        extractNumber(vertical, "kV", vertical_.kV);
        extractNumber(vertical, "kH", vertical_.kH);
    }

    readHorizontal(extractBlock(text, "sideways"), sideways_);
    readHorizontal(extractBlock(text, "forward"), forward_);
    return true;
}
