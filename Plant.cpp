#include "Plant.hpp"

#include "control/AltitudeHold.hpp"
#include "control/StickCommand.hpp"
#include "io/Clock.hpp"

#include <cstdio>
#include <exception>
#include <stdexcept>

#include <timeapi.h>

namespace {

Plant* gPlant = nullptr;

BOOL WINAPI onConsoleCtrl(DWORD) {
    if (gPlant != nullptr) {
        gPlant->park();
    }
    return TRUE;
}

DiagnosticSample diagnosticFrom(
    const ObservationSample& observed,
    uint64_t nowUs,
    const ControllerStick& stick,
    const std::string& phase) {
    DiagnosticSample record{};
    record.sequence = observed.sequence;
    record.captureTimestampUs = observed.captureTimestampUs;
    record.commandTimestampUs = nowUs;
    record.status = observed.status;
    record.stale = observed.stale;
    record.reason = observed.reason;
    record.staleAgeUs = observed.staleAgeUs;
    for (int index = 0; index < 4; ++index) {
        record.y[index] = observed.y[index];
        record.dyDt[index] = observed.dyDt[index];
    }
    record.centerShiftX = observed.centerShiftX;
    record.centerShiftY = observed.centerShiftY;
    record.medianLkEigen = observed.medianLkEigen;
    record.referenceCount = observed.referenceCount;
    record.matchedCount = observed.matchedCount;
    record.inlierCount = observed.inlierCount;
    record.inlierRatio = observed.inlierRatio;
    record.medianFbPx = observed.medianFbPx;
    record.medianResidualPx = observed.medianResidualPx;
    record.p95ResidualPx = observed.p95ResidualPx;
    record.coverage = observed.coverage;
    record.throttle = stick.throttle;
    record.yaw = stick.yaw;
    record.pitch = stick.pitch;
    record.roll = stick.roll;
    std::snprintf(record.phase, sizeof(record.phase), "%s", phase.c_str());
    return record;
}

bool sameStick(const ControllerStick& a, const ControllerStick& b) {
    return a.throttle == b.throttle && a.yaw == b.yaw && a.pitch == b.pitch && a.roll == b.roll &&
        a.flightMode == b.flightMode;
}

} // namespace

Plant::Plant(const PlantModel& model) : model_(model) {
    gPlant = this;
    timeBeginPeriod(1);
    SetConsoleCtrlHandler(onConsoleCtrl, TRUE);
}

Plant::~Plant() {
    close();
    SetConsoleCtrlHandler(onConsoleCtrl, FALSE);
    timeEndPeriod(1);
    if (gPlant == this) {
        gPlant = nullptr;
    }
}

void Plant::open() {
    points_.setup();
    observation_.setup();
    controller_.setup();
}

void Plant::close() {
    park();
    controller_.shutdown();
    points_.shutdown();
    observation_.shutdown();
}

void Plant::attachSession(SessionLog* session, uint64_t flightId) {
    session_ = session;
    flightId_ = flightId;
    lastObservationSequence_ = 0;
    keyframeNoted_ = false;
}

void Plant::setPhaseTag(const char* phase) {
    phaseTag_ = phase;
}

void Plant::attachJournal(JournalWriter* journal) {
    journal_ = journal;
}

void Plant::restartVertical() {
    vertical_ = VisualVerticalChannel{};
    observer_.reset();
    haveVertical_ = false;
    previousPoints_.clear();
    if (journal_ != nullptr) {
        journal_->verticalRestart(qpcNowUs());
    }
}

void Plant::run(const Step& step) {
    while (!stop_.load() && !points_.failed() && !controller_.failed()) {
        PlantState state;
        state.nowUs = qpcNowUs();
        if (!readStick(state.stick)) {
            break;
        }

        PointCloud cloud;
        PointShift shift;
        if (points_.tryCopyNew(cloud)) {
            state.cloud = &cloud;
            if (journal_ != nullptr) {
                journal_->cloud(state.nowUs, cloud, throttle_);
            }
            if (!previousPoints_.empty()) {
                shift = measureShift(previousPoints_, cloud.points, cloud.matrixWidth, cloud.matrixHeight);
                state.sincePrevious = &shift;
            }
            previousPoints_ = cloud.points;
            if (!cloud.points.empty()) {
                VisualFrameInput input;
                input.flightId = flightId_;
                input.sequence = cloud.sequence;
                input.timestampUs = cloud.captureTimestampUs;
                input.throttle = throttle_;
                input.points = &cloud.points;
                vertical_.observe(input);
                const VisualChannelReport& report = vertical_.latest();
                observer_.update(
                    report.measurementTimestampUs,
                    report.heightValid,
                    report.visualHeightPx,
                    throttle_,
                    model_.sticks(),
                    model_.vertical());
                if (journal_ != nullptr) {
                    journal_->vertical(state.nowUs, vertical_.latest());
                }
                haveVertical_ = true;
                state.verticalUpdated = true;
            }
        }
        if (haveVertical_) {
            state.vertical = &vertical_.latest();
        }
        logObservation(state.nowUs, state.stick);

        PlantCommand command;
        command.vertical.throttle = throttle_;
        if (!step(state, command)) {
            break;
        }
        throttle_ = resolveThrottle(command.vertical, state.verticalUpdated);
        const ControllerStick next = composeStick(throttle_);
        if (!sameStick(next, state.stick) && writeStick(next) && journal_ != nullptr) {
            journal_->stick(state.nowUs, next);
        }
        Sleep(1);
    }
}

uint16_t Plant::resolveThrottle(const VerticalCommand& command, bool verticalUpdated) const {
    if (command.mode == VerticalCommand::Mode::Throttle) {
        return command.throttle;
    }
    if (!(model_.vertical().kU > 0.0)) {
        throw std::logic_error("height hold needs vertical.kU > 0 in the model");
    }
    const VerticalEstimate& estimate = observer_.estimate();
    if (!verticalUpdated || !estimate.valid) {
        return throttle_;
    }
    return holdThrottle(
        model_.sticks(),
        model_.vertical(),
        estimate.heightPx,
        command.hRefPx,
        estimate.speedPxPerSecond,
        command.vRefPxPerSecond);
}

void Plant::logObservation(uint64_t nowUs, const ControllerStick& stick) {
    ObservationSample observed;
    if (session_ == nullptr || !observation_.readLatest(observed) ||
        observed.sequence == lastObservationSequence_) {
        return;
    }
    session_->noteSample(diagnosticFrom(observed, nowUs, stick, phaseTag_));
    if (!keyframeNoted_ && observed.locked != 0) {
        session_->noteKeyframe(observed);
        keyframeNoted_ = true;
    }
    lastObservationSequence_ = observed.sequence;
}

bool Plant::readStick(ControllerStick& stick) {
    std::lock_guard lock(io_);
    if (stop_.load()) {
        return false;
    }
    return controller_.read(stick);
}

bool Plant::writeStick(const ControllerStick& stick) {
    std::lock_guard lock(io_);
    if (stop_.load()) {
        return false;
    }
    return controller_.write(stick);
}

void Plant::park() {
    std::lock_guard lock(io_);
    stop_.store(true);
    if (parked_ || !controller_.open()) {
        return;
    }
    try {
        ControllerStick stick;
        if (!controller_.read(stick)) {
            return;
        }
        stick.throttle = kAxisMin;
        if (controller_.write(stick)) {
            parked_ = true;
        }
    } catch (const std::exception& ex) {
        // Runs from the console control thread too, where nothing else would report it.
        std::fprintf(stderr, "%s\n", ex.what());
    }
}
