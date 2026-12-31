#pragma once

#include "control/PlaceHold.hpp"
#include "estimate/HorizontalObserver.hpp"
#include "estimate/MotionEstimator.hpp"
#include "estimate/PointShift.hpp"
#include "estimate/PushLearner.hpp"
#include "estimate/StickTilt.hpp"
#include "estimate/VerticalObserver.hpp"
#include "io/ControllerChannel.hpp"
#include "io/ObservationChannel.hpp"
#include "io/PointsReader.hpp"
#include "io/SessionLog.hpp"
#include "journal/JournalWriter.hpp"
#include "model/PlantModel.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

// What the drone looks like this tick.
struct PlantState {
    uint64_t nowUs = 0;
    // The stick as the controller holds it before this tick's command.
    ControllerStick stick;
    // New point cloud this tick, or nullptr.
    const PointCloud* cloud = nullptr;
    // Shift of the new cloud against the previous one, or nullptr.
    const PointShift* sincePrevious = nullptr;
    // Latest vertical channel report; nullptr until the first cloud after a (re)start.
    const VisualChannelReport* vertical = nullptr;
    // All motion channels of the same cloud; nullptr until the way of the drone is seen, soon after
    // the liftoff.
    const PictureMotion* motion = nullptr;
    // vertical and motion are of this tick's cloud.
    bool verticalUpdated = false;
};

struct VerticalCommand {
    enum class Mode { Throttle, HoldHeight };
    Mode mode = Mode::Throttle;
    // Mode::Throttle: the raw stick value.
    uint16_t throttle = kAxisMin;
    // Mode::HoldHeight: target visual height and its rate (a moving target); the model's hold law
    // produces the throttle.
    double hRefPx = 0.0;
    double vRefPxPerSecond = 0.0;
};

// One horizontal axis: sideways on the roll stick or ahead on the pitch stick.
struct HorizontalCommand {
    enum class Mode {
        // The raw stick.
        Stick,
        // The model's hold law keeps the drone at the reference, once its way is seen; neutral before.
        HoldPlace,
        // The model alone moves the drone along the reference: where the drone really is, and the
        // disturbance seen before, do not matter.
        Forecast,
    };
    Mode mode = Mode::Stick;
    uint16_t stick = kAxisCenter;
    // The reference HorizontalDynamics::delayS from now, when the stick acts, and responseS() from
    // now, when the push comes.
    HorizontalReference soon;
    HorizontalReference ahead;
};

// What the drone should do next tick. Yaw stays neutral in Angle mode. The roll and pitch sticks
// are neutral in every tick that does not set their axis.
struct PlantCommand {
    VerticalCommand vertical;
    HorizontalCommand sideways;
    HorizontalCommand forward;

    HorizontalCommand& along(HorizontalAxis axis) { return axis == HorizontalAxis::Sideways ? sideways : forward; }
};

// The drone as a set of coefficients behind a narrow state()/command() loop.
// Owns the HID controller, vision IPC and the vertical estimate; Ctrl+C cuts the throttle and
// levels the drone.
class Plant {
public:
    // Returns false to leave the loop.
    using Step = std::function<bool(const PlantState& state, PlantCommand& command)>;

    explicit Plant(const PlantModel& model);
    ~Plant();
    Plant(const Plant&) = delete;
    Plant& operator=(const Plant&) = delete;

    void open();
    void close();
    bool stopped() const { return stop_.load(); }

    // Telemetry goes to this session, tagged with the current phase name.
    void attachSession(SessionLog* session, uint64_t flightId);
    void setPhaseTag(const char* phase);
    uint64_t flightId() const { return flightId_; }

    // Clouds, the estimator reports, restarts and sent sticks go to this journal; nullptr stops it.
    void attachJournal(JournalWriter* journal);

    // Starts a new vertical scale, e.g. after vision redetected its points.
    void restartVertical();
    // The picture the drone now hovers at becomes the reference of all motion channels. False when
    // the scene cannot be measured on it.
    bool anchorScene();
    const PlantModel& model() const { return model_; }
    // The model of the axis with kA in the px of this flight, as far as its moves have shown it.
    HorizontalDynamics learnt(HorizontalAxis axis) const;

    void run(const Step& step);
    void park();

private:
    bool readStick(ControllerStick& stick);
    bool writeStick(const ControllerStick& stick);
    uint16_t resolveThrottle(const VerticalCommand& command, bool verticalUpdated) const;
    // Counts the present tilt takes from the lift.
    double throttleForPresentTilt() const;
    void logObservation(uint64_t nowUs, const ControllerStick& stick);

    // What the plant keeps for each horizontal axis.
    struct AxisState {
        HorizontalAxis axis;
        MotionChannel place;
        StickTilt tilt;
        HorizontalObserver observer;
        PushLearner learner;
        uint16_t stick = kAxisCenter;

        void restart() {
            tilt.reset();
            observer.reset();
            learner.reset();
        }
    };

    HorizontalDynamics learntAlong(const AxisState& along) const;

    // Where the sticks put the drone's tilt by the picture at nowUs.
    SentTilt sentTilt(uint64_t nowUs);
    void observeAlong(AxisState& along, uint64_t nowUs, const PictureMotion& motion) const;
    uint16_t resolveTiltStick(
        const AxisState& along, uint64_t nowUs, const HorizontalCommand& command, bool pictureUpdated) const;

    PlantModel model_;
    std::mutex io_;
    std::atomic<bool> stop_{ false };
    bool parked_ = false;
    ControllerChannel controller_;
    PointsReader points_;
    ObservationChannel observation_;

    MotionEstimator estimator_;
    VerticalObserver observer_;
    AxisState sideways_{ HorizontalAxis::Sideways, MotionChannel::Sideways, {}, {}, {} };
    AxisState forward_{ HorizontalAxis::Forward, MotionChannel::Forward, {}, {}, {} };
    bool haveVertical_ = false;
    std::vector<TrackedPoint> previousPoints_;
    uint16_t throttle_ = kAxisMin;

    SessionLog* session_ = nullptr;
    JournalWriter* journal_ = nullptr;
    uint64_t flightId_ = 0;
    std::string phaseTag_ = "idle";
    uint64_t lastObservationSequence_ = 0;
    bool keyframeNoted_ = false;
};
