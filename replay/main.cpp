#include "replay/VerticalReplay.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

inline constexpr int kExitDifferent = 3;

std::string journalPath(const std::filesystem::path& argument) {
    if (std::filesystem::is_directory(argument)) {
        return (argument / kJournalFileName).string();
    }
    return argument.string();
}

double secondsBetween(uint64_t fromUs, uint64_t toUs) {
    return toUs >= fromUs ? static_cast<double>(toUs - fromUs) / 1.0e6 : 0.0;
}

void printMismatch(const FlightReplay& flight, const VerticalMismatch& mismatch) {
    std::printf(
        "    t=%.2f s seq %llu: flown h=%.4f v=%.4f q=%.3f flags=%u | replay h=%.4f v=%.4f q=%.3f flags=%u\n",
        secondsBetween(flight.startUs, mismatch.tUs),
        static_cast<unsigned long long>(mismatch.flown.sequence),
        mismatch.flown.heightPx,
        mismatch.flown.speedPxPerSecond,
        mismatch.flown.quality,
        mismatch.flown.flags,
        mismatch.replayed.heightPx,
        mismatch.replayed.speedPxPerSecond,
        mismatch.replayed.quality,
        mismatch.replayed.flags);
}

double percentile(std::vector<double> values, double fraction) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    return values[static_cast<size_t>(fraction * static_cast<double>(values.size() - 1))];
}

void printObserveCost(const std::vector<double>& observeUs) {
    std::printf(
        "  observe: median %.2f ms, p99 %.2f ms, max %.2f ms over %zu clouds\n",
        percentile(observeUs, 0.5) / 1000.0,
        percentile(observeUs, 0.99) / 1000.0,
        percentile(observeUs, 1.0) / 1000.0,
        observeUs.size());
}

std::string detectionText(const FlightReplay& flight, const Detection& detection) {
    if (!detection.seen) {
        return "never";
    }
    char text[64];
    std::snprintf(
        text, sizeof(text), "t=%.2f s thr=%u", secondsBetween(flight.startUs, detection.tUs), detection.throttle);
    return text;
}

void printDetection(const FlightReplay& flight, const char* what, const DetectionPair& pair) {
    std::printf(
        "  %s: flown %s | replay %s\n",
        what,
        detectionText(flight, pair.flown).c_str(),
        detectionText(flight, pair.replayed).c_str());
}

void printFlight(const FlightReplay& flight) {
    const std::string outcome = flight.ended
        ? std::string(journalOutcomeName(flight.end.outcome)) +
            (flight.end.message.empty() ? "" : " (" + flight.end.phase + ": " + flight.end.message + ")") +
            ", " + journalEndingName(flight.end.ending)
        : "no flight end";
    std::printf(
        "flight %llu: %s, %.1f s, clouds %u (empty %u), vertical restarts %u\n",
        static_cast<unsigned long long>(flight.flightId),
        outcome.c_str(),
        flight.ended ? secondsBetween(flight.startUs, flight.endUs) : 0.0,
        flight.clouds,
        flight.emptyClouds,
        flight.restarts);
    std::printf(
        "  vertical: %u of %u reports identical, unmatched %u; max |dh| %.6g px, max |dv| %.6g px/s, validity mismatches %u\n",
        flight.identical,
        flight.compared,
        flight.unmatched,
        flight.maxHeightDiffPx,
        flight.maxSpeedDiffPxPerSecond,
        flight.validityMismatches);
    for (const VerticalMismatch& mismatch : flight.firstMismatches) {
        printMismatch(flight, mismatch);
    }
    printObserveCost(flight.observeUs);
    printDetection(flight, "first height", flight.firstHeight);
    printDetection(flight, "first clean climb", flight.firstClimb);
    printDetection(flight, "first clean descent", flight.firstDescent);
    std::printf(
        "  max height: flown %.2f px | replay %.2f px; replay/flown height: median %.3f over %zu reports\n",
        flight.maxHeightFlownPx,
        flight.maxHeightReplayedPx,
        percentile(flight.heightRatios, 0.5),
        flight.heightRatios.size());
}

// Replays a flight journal through the plant estimators without the simulator and prints a
// short report: does the estimator give the same h and v as in flight?
void writeMotions(const JournalReplay& replay, const std::string& path) {
    std::ofstream out(path, std::ios::binary);
    out << "t_s,height_px,sideways_px,forward_px,roll_deg,pitch_deg,yaw_deg,residual_px,points,sideways_variance,forward_variance\n";
    for (const FlightReplay& flight : replay.flights) {
        for (const ReplayedMotion& at : flight.motions) {
            out << secondsBetween(flight.startUs, at.tUs);
            for (const double value : at.motion.values) {
                out << ',' << value;
            }
            out << ',' << at.motion.residualPx << ',' << at.motion.pointsUsed << ',' << at.motion.varianceOf(MotionChannel::Sideways) << ','
                << at.motion.varianceOf(MotionChannel::Forward) << '\n';
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2 && argc != 3) {
        std::printf(
            "Usage: replay <session directory | journal.bin> [motions.csv]\n"
            "The second argument takes the replayed motion of the drone, for the offline analysis.\n");
        return 1;
    }
    try {
        const std::string path = journalPath(argv[1]);
        const JournalReplay replay = replayVertical(path);
        std::printf(
            "replay %s: session %llu %s\n",
            path.c_str(),
            static_cast<unsigned long long>(replay.session.sessionId),
            replay.session.experiment.c_str());
        for (const FlightReplay& flight : replay.flights) {
            printFlight(flight);
        }
        if (replay.truncated) {
            std::printf("journal ends with a cut record\n");
        }
        if (argc == 3) {
            writeMotions(replay, argv[2]);
        }
        const bool identical = replay.identical();
        std::printf("result: %s\n", identical ? "identical" : "DIFFERENT");
        return identical ? 0 : kExitDifferent;
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "replay: %s\n", ex.what());
        return 1;
    }
}
