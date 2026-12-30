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
    estimator_ = MotionEstimator{};
    observer_.reset();
    sideways_.restart();
    forward_.restart();
    haveVertical_ = false;
    previousPoints_.clear();
    if (journal_ != nullptr) {
        journal_->verticalRestart(qpcNowUs());
    }
}

bool Plant::anchorScene() {
    if (!estimator_.anchor()) {
        return false;
    }
    sideways_.restart();
    forward_.restart();
    if (journal_ != nullptr) {
        journal_->sceneAnchor(qpcNowUs());
    }
    return true;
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
                input.matrixWidth = cloud.matrixWidth;
                input.matrixHeight = cloud.matrixHeight;
                input.points = &cloud.points;
                estimator_.observe(input);
                const VisualChannelReport& report = estimator_.vertical();
                observer_.update(
                    report.measurementTimestampUs,
                    report.heightValid,
                    report.visualHeightPx,
                    report.speedValid ? report.visualVerticalSpeedPxPerSecond : 0.0,
                    throttle_,
                    model_.sticks(),
                    model_.vertical());
                if (const PictureMotion* motion = estimator_.motion(); motion != nullptr) {
                    observeAlong(sideways_, state.nowUs, *motion);
                    observeAlong(forward_, state.nowUs, *motion);
                }
                if (journal_ != nullptr) {
                    journal_->vertical(state.nowUs, report);
                    if (estimator_.motion() != nullptr) {
                        journal_->motion(state.nowUs, cloud.sequence, *estimator_.motion());
                    }
                }
                haveVertical_ = true;
                state.verticalUpdated = true;
            }
        }
        if (haveVertical_) {
            state.vertical = &estimator_.vertical();
            state.motion = estimator_.motion();
        }
        logObservation(state.nowUs, state.stick);

        PlantCommand command;
        command.vertical.throttle = throttle_;
        if (!step(state, command)) {
            break;
        }
        throttle_ = resolveThrottle(command.vertical, state.verticalUpdated);
        sideways_.stick = resolveTiltStick(sideways_, command.sideways, state.verticalUpdated);
        forward_.stick = resolveTiltStick(forward_, command.forward, state.verticalUpdated);
        const ControllerStick next = composeStick(throttle_, forward_.stick, sideways_.stick);
        if (!sameStick(next, state.stick) && writeStick(next) && journal_ != nullptr) {
            journal_->stick(state.nowUs, next);
        }
        Sleep(1);
    }
}

HorizontalDynamics Plant::learnt(HorizontalAxis axis) const {
    return learntAlong(axis == HorizontalAxis::Sideways ? sideways_ : forward_);
}

HorizontalDynamics Plant::learntAlong(const AxisState& along) const {
    HorizontalDynamics dynamics = model_.along(along.axis);
    if (dynamics.known()) {
        dynamics.kA = along.learner.push(dynamics);
    }
    return dynamics;
}

void Plant::observeAlong(AxisState& along, uint64_t nowUs, const PictureMotion& motion) const {
    const HorizontalDynamics dynamics = learntAlong(along);
    if (!dynamics.known()) {
        return;
    }
    along.observer.update(nowUs, motion.valid, motion.of(along.place), along.stick, dynamics);
    const HorizontalEstimate& estimate = along.observer.estimate();
    if (motion.valid && estimate.valid) {
        along.learner.update(nowUs, motion.of(along.place), estimate.tiltDegrees, model_.along(along.axis));
    }
}

uint16_t Plant::resolveTiltStick(const AxisState& along, const HorizontalCommand& command, bool pictureUpdated) const {
    if (command.mode == HorizontalCommand::Mode::Stick) {
        return command.stick;
    }
    const HorizontalDynamics dynamics = learntAlong(along);
    if (!dynamics.known()) {
        throw std::logic_error("place hold needs the coefficients of the axis in the model");
    }
    if (command.mode == HorizontalCommand::Mode::Forecast) {
        return stickOfPush(pushAlong(dynamics, command.ahead), dynamics);
    }
    const HorizontalEstimate& estimate = along.observer.estimate();
    if (!pictureUpdated || !estimate.valid) {
        return along.stick;
    }
    return holdTiltStick(dynamics, estimate, command.now, command.ahead);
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
        model_.sticks(), model_.vertical(), estimate, command.hRefPx, command.vRefPxPerSecond);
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
        stick.pitch = kAxisCenter;
        stick.roll = kAxisCenter;
        if (controller_.write(stick)) {
            parked_ = true;
        }
    } catch (const std::exception& ex) {
        // Runs from the console control thread too, where nothing else would report it.
        std::fprintf(stderr, "%s\n", ex.what());
    }
}
