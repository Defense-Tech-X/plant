#include "replay/VerticalReplay.hpp"

#include <cstdio>
#include <exception>
#include <filesystem>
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

void printFlight(const FlightReplay& flight) {
    const std::string outcome = flight.ended
        ? std::string(journalOutcomeName(flight.end.outcome)) +
            (flight.end.message.empty() ? "" : " (" + flight.end.phase + ": " + flight.end.message + ")")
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
}

} // namespace

// Replays a flight journal through the plant estimators without the simulator and prints a
// short report: does the estimator give the same h and v as in flight?
int main(int argc, char** argv) {
    if (argc != 2) {
        std::printf("Usage: replay <session directory | journal.bin>\n");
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
        const bool identical = replay.identical();
        std::printf("result: %s\n", identical ? "identical" : "DIFFERENT");
        return identical ? 0 : kExitDifferent;
    } catch (const std::exception& ex) {
        std::fprintf(stderr, "replay: %s\n", ex.what());
        return 1;
    }
}
