#include "estimate/VisualVertical.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace {

// Frames kept besides the reference: those no older than this. Heights are measured from the
// reference frame, so older frames add cost to the scale fit, not information about the scale.
inline constexpr uint64_t kScaleHistoryUs = 1000000;

struct Obs {
    int point = 0;
    int frame = 0;
    double d = 0.0;
    double w0 = 1.0;
};

double medianOf(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }
    const size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
    if ((values.size() % 2) == 1) {
        return values[mid];
    }
    const double upper = values[mid];
    std::nth_element(
        values.begin(),
        values.begin() + static_cast<std::ptrdiff_t>(mid - 1),
        values.begin() + static_cast<std::ptrdiff_t>(mid));
    return 0.5 * (values[mid - 1] + upper);
}

double madSigma(const std::vector<double>& values) {
    if (values.empty()) {
        return 0.0;
    }
    const double center = medianOf(values);
    std::vector<double> absDev;
    absDev.reserve(values.size());
    for (double value : values) {
        absDev.push_back(std::fabs(value - center));
    }
    return 1.4826 * medianOf(std::move(absDev));
}

double percentile95(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const size_t index = static_cast<size_t>(std::floor(0.95 * static_cast<double>(values.size() - 1)));
    return values[index];
}

double trackWeight(float trackError) {
    const double error = std::isfinite(trackError) ? std::max(0.0, static_cast<double>(trackError)) : 0.0;
    return 1.0 / (1.0 + error);
}

void solveHeights(
    const std::vector<Obs>& obs,
    const std::vector<double>& k,
    const std::vector<double>& weight,
    const std::vector<char>& keepPoint,
    std::vector<double>& height) {
    const int frames = static_cast<int>(height.size());
    std::vector<double> num(static_cast<size_t>(frames), 0.0);
    std::vector<double> den(static_cast<size_t>(frames), 0.0);
    for (size_t index = 0; index < obs.size(); ++index) {
        const Obs& sample = obs[index];
        if (keepPoint[static_cast<size_t>(sample.point)] == 0) {
            continue;
        }
        const double kk = k[static_cast<size_t>(sample.point)];
        const double w = weight[index];
        num[static_cast<size_t>(sample.frame)] += w * kk * sample.d;
        den[static_cast<size_t>(sample.frame)] += w * kk * kk;
    }
    height[0] = 0.0;
    for (int frame = 1; frame < frames; ++frame) {
        const double denom = den[static_cast<size_t>(frame)];
        height[static_cast<size_t>(frame)] = denom > 1.0e-12 ? num[static_cast<size_t>(frame)] / denom : 0.0;
    }
}

void solveSensitivities(
    const std::vector<Obs>& obs,
    const std::vector<double>& height,
    const std::vector<double>& weight,
    const std::vector<char>& keepPoint,
    std::vector<double>& k) {
    const int points = static_cast<int>(k.size());
    std::vector<double> num(static_cast<size_t>(points), 0.0);
    std::vector<double> den(static_cast<size_t>(points), 0.0);
    for (size_t index = 0; index < obs.size(); ++index) {
        const Obs& sample = obs[index];
        if (keepPoint[static_cast<size_t>(sample.point)] == 0) {
            continue;
        }
        const double hh = height[static_cast<size_t>(sample.frame)];
        const double w = weight[index];
        num[static_cast<size_t>(sample.point)] += w * hh * sample.d;
        den[static_cast<size_t>(sample.point)] += w * hh * hh;
    }
    for (int point = 0; point < points; ++point) {
        if (keepPoint[static_cast<size_t>(point)] == 0) {
            k[static_cast<size_t>(point)] = 0.0;
            continue;
        }
        const double denom = den[static_cast<size_t>(point)];
        k[static_cast<size_t>(point)] = denom > 1.0e-12 ? num[static_cast<size_t>(point)] / denom : 0.0;
    }
}

// Scale follows the moving half of the points. A median over every point
// collapses onto the static screen marks, which correctly have k near 0.
bool normalizeMovingHalf(std::vector<double>& k, std::vector<double>& height, const std::vector<char>& keepPoint) {
    std::vector<double> magnitude;
    magnitude.reserve(k.size());
    for (size_t index = 0; index < k.size(); ++index) {
        if (keepPoint[index] != 0) {
            magnitude.push_back(std::fabs(k[index]));
        }
    }
    if (magnitude.empty()) {
        return false;
    }
    const double gate = medianOf(magnitude);
    std::vector<double> moving;
    for (size_t index = 0; index < k.size(); ++index) {
        if (keepPoint[index] != 0 && std::fabs(k[index]) >= gate && std::fabs(k[index]) > 1.0e-8) {
            moving.push_back(k[index]);
        }
    }
    if (moving.empty()) {
        return false;
    }
    const double scale = medianOf(std::move(moving));
    if (std::fabs(scale) < 1.0e-8) {
        return false;
    }
    for (double& value : k) {
        value /= scale;
    }
    for (double& value : height) {
        value *= scale;
    }
    return true;
}

void applyHuber(
    const std::vector<Obs>& obs,
    const std::vector<double>& k,
    const std::vector<double>& height,
    const std::vector<char>& keepPoint,
    std::vector<double>& weight) {
    std::vector<double> residual;
    residual.reserve(obs.size());
    for (size_t index = 0; index < obs.size(); ++index) {
        const Obs& sample = obs[index];
        if (keepPoint[static_cast<size_t>(sample.point)] == 0) {
            continue;
        }
        residual.push_back(sample.d - k[static_cast<size_t>(sample.point)] * height[static_cast<size_t>(sample.frame)]);
    }
    const double sigma = madSigma(residual);
    const double delta = std::max(1.345 * sigma, 1.0e-3);
    for (size_t index = 0; index < obs.size(); ++index) {
        const Obs& sample = obs[index];
        if (keepPoint[static_cast<size_t>(sample.point)] == 0) {
            weight[index] = 0.0;
            continue;
        }
        const double r = sample.d - k[static_cast<size_t>(sample.point)] * height[static_cast<size_t>(sample.frame)];
        const double huber = std::fabs(r) <= delta ? 1.0 : delta / std::fabs(r);
        weight[index] = sample.w0 * huber;
    }
}

bool iterateFit(
    const std::vector<Obs>& obs,
    std::vector<double>& k,
    std::vector<double>& height,
    const std::vector<char>& keepPoint) {
    std::vector<double> weight(obs.size(), 1.0);
    for (size_t index = 0; index < obs.size(); ++index) {
        weight[index] = obs[index].w0;
    }
    for (int iter = 0; iter < 12; ++iter) {
        solveHeights(obs, k, weight, keepPoint, height);
        solveSensitivities(obs, height, weight, keepPoint, k);
        if (!normalizeMovingHalf(k, height, keepPoint)) {
            return false;
        }
        applyHuber(obs, k, height, keepPoint, weight);
    }
    solveHeights(obs, k, weight, keepPoint, height);
    solveSensitivities(obs, height, weight, keepPoint, k);
    return normalizeMovingHalf(k, height, keepPoint);
}

void normalizeKeptMedian(std::vector<double>& k, std::vector<double>& height, const std::vector<char>& keepPoint) {
    std::vector<double> kept;
    for (size_t index = 0; index < k.size(); ++index) {
        if (keepPoint[index] != 0) {
            kept.push_back(k[index]);
        }
    }
    const double scale = medianOf(std::move(kept));
    if (std::fabs(scale) < 1.0e-8) {
        return;
    }
    for (size_t index = 0; index < k.size(); ++index) {
        if (keepPoint[index] != 0) {
            k[index] /= scale;
        }
    }
    for (double& value : height) {
        value *= scale;
    }
}

const char* reasonToken(VisualInvalidReason reason) {
    switch (reason) {
    case VisualInvalidReason::None:
        return "none";
    case VisualInvalidReason::ScaleUnlocked:
        return "scale_unlocked";
    case VisualInvalidReason::TooFewPoints:
        return "too_few_points";
    case VisualInvalidReason::TooFewFrames:
        return "too_few_frames";
    case VisualInvalidReason::TimeGap:
        return "time_gap";
    case VisualInvalidReason::NonPositiveDt:
        return "non_positive_dt";
    }
    return "none";
}

void writeDouble(std::ostream& out, double value) {
    if (!std::isfinite(value)) {
        out << "null";
        return;
    }
    out << value;
}

} // namespace

const char* visualInvalidReasonName(VisualInvalidReason reason) {
    return reasonToken(reason);
}

void VisualVerticalChannel::observe(const VisualFrameInput& frame) {
    latest_ = VisualChannelReport{};
    if (frame.points == nullptr || frame.points->empty() || frame.timestampUs == 0) {
        latest_.flightId = flightId_;
        latest_.heightReason = VisualInvalidReason::TooFewPoints;
        latest_.speedReason = VisualInvalidReason::TooFewPoints;
        latest_.lowInformation = true;
        return;
    }
    if (flightId_ == 0) {
        flightId_ = frame.flightId;
    }

    StoredFrame stored;
    stored.sequence = frame.sequence;
    stored.timestampUs = frame.timestampUs;
    stored.throttle = frame.throttle;
    stored.points.reserve(frame.points->size());
    for (const TrackedPoint& point : *frame.points) {
        if (point.id == 0) {
            continue;
        }
        if (stored.index.find(point.id) != stored.index.end()) {
            continue;
        }
        stored.index.emplace(point.id, stored.points.size());
        stored.points.push_back(point);
    }
    if (stored.points.empty()) {
        latest_.flightId = flightId_;
        latest_.heightReason = VisualInvalidReason::TooFewPoints;
        latest_.speedReason = VisualInvalidReason::TooFewPoints;
        latest_.lowInformation = true;
        return;
    }

    frames_.push_back(std::move(stored));
    forgetOldFrames();
    if (!scaleLocked_) {
        tryLockScale();
    }
    buildReport();
}

void VisualVerticalChannel::forgetOldFrames() {
    const uint64_t latest = frames_.back().timestampUs;
    while (frames_.size() > 2 && latest > frames_[1].timestampUs && latest - frames_[1].timestampUs > kScaleHistoryUs) {
        frames_.erase(frames_.begin() + 1);
    }
}

const TrackedPoint* VisualVerticalChannel::findPoint(const StoredFrame& frame, TrackId id) const {
    const auto found = frame.index.find(id);
    if (found == frame.index.end()) {
        return nullptr;
    }
    return &frame.points[found->second];
}

bool VisualVerticalChannel::tryLockScale() {
    if (frames_.size() < 2) {
        return false;
    }

    struct Candidate {
        TrackId id = 0;
        double xRef = 0.0;
        double yRef = 0.0;
        int framesSeen = 0;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(frames_.front().points.size());
    for (const TrackedPoint& point : frames_.front().points) {
        Candidate candidate;
        candidate.id = point.id;
        candidate.xRef = point.x;
        candidate.yRef = point.y;
        candidate.framesSeen = 1;
        candidates.push_back(candidate);
    }

    std::vector<Obs> obs;
    for (int frame = 1; frame < static_cast<int>(frames_.size()); ++frame) {
        for (int point = 0; point < static_cast<int>(candidates.size()); ++point) {
            const TrackedPoint* sample = findPoint(frames_[static_cast<size_t>(frame)], candidates[static_cast<size_t>(point)].id);
            if (sample == nullptr) {
                continue;
            }
            candidates[static_cast<size_t>(point)].framesSeen += 1;
            Obs item;
            item.point = point;
            item.frame = frame;
            item.d = static_cast<double>(sample->y) - candidates[static_cast<size_t>(point)].yRef;
            item.w0 = trackWeight(sample->trackError);
            obs.push_back(item);
        }
    }
    if (candidates.empty() || obs.empty()) {
        return false;
    }

    std::vector<double> maxDown(static_cast<size_t>(candidates.size()), -1.0e9);
    for (const Obs& sample : obs) {
        maxDown[static_cast<size_t>(sample.point)] = std::max(maxDown[static_cast<size_t>(sample.point)], sample.d);
    }
    int coherent = 0;
    for (double down : maxDown) {
        if (down >= kMotionThresholdPx) {
            ++coherent;
        }
    }
    if (coherent < 1) {
        return false;
    }

    const int pointCount = static_cast<int>(candidates.size());
    const int frameCount = static_cast<int>(frames_.size());
    std::vector<char> keep(static_cast<size_t>(pointCount), 1);
    std::vector<double> k(static_cast<size_t>(pointCount), 1.0);
    std::vector<double> height(static_cast<size_t>(frameCount), 0.0);
    if (!iterateFit(obs, k, height, keep)) {
        return false;
    }

    std::vector<double> residual;
    residual.reserve(obs.size());
    for (const Obs& sample : obs) {
        residual.push_back(sample.d - k[static_cast<size_t>(sample.point)] * height[static_cast<size_t>(sample.frame)]);
    }
    const double sigma = std::max(madSigma(residual), 1.0e-6);
    double hMin = 0.0;
    double hMax = 0.0;
    for (double value : height) {
        hMin = std::min(hMin, value);
        hMax = std::max(hMax, value);
    }
    const double hSpan = hMax - hMin;

    std::vector<double> pointResidual(static_cast<size_t>(pointCount), 0.0);
    std::vector<int> pointResidualCount(static_cast<size_t>(pointCount), 0);
    for (const Obs& sample : obs) {
        const double r = sample.d - k[static_cast<size_t>(sample.point)] * height[static_cast<size_t>(sample.frame)];
        pointResidual[static_cast<size_t>(sample.point)] += r * r;
        pointResidualCount[static_cast<size_t>(sample.point)] += 1;
    }

    for (int point = 0; point < pointCount; ++point) {
        const int seen = candidates[static_cast<size_t>(point)].framesSeen;
        const int count = pointResidualCount[static_cast<size_t>(point)];
        const double rms = count > 0 ? std::sqrt(pointResidual[static_cast<size_t>(point)] / static_cast<double>(count)) : 0.0;
        const bool consistent = rms <= 3.0 * sigma;
        const bool sensitive = std::fabs(k[static_cast<size_t>(point)]) * hSpan >= 3.0 * sigma;
        const bool supported = seen >= 2;
        const bool climbed = k[static_cast<size_t>(point)] > 0.0 && maxDown[static_cast<size_t>(point)] >= kMotionThresholdPx;
        if (!consistent || !sensitive || !supported || !climbed || hSpan < kMotionThresholdPx) {
            keep[static_cast<size_t>(point)] = 0;
        }
    }

    int kept = 0;
    for (char flag : keep) {
        kept += flag != 0 ? 1 : 0;
    }
    if (kept < 1) {
        return false;
    }

    std::fill(k.begin(), k.end(), 1.0);
    std::fill(height.begin(), height.end(), 0.0);
    if (!iterateFit(obs, k, height, keep)) {
        return false;
    }
    normalizeKeptMedian(k, height, keep);
    for (int point = 0; point < pointCount; ++point) {
        if (keep[static_cast<size_t>(point)] != 0 && k[static_cast<size_t>(point)] <= 0.0) {
            keep[static_cast<size_t>(point)] = 0;
        }
    }
    kept = 0;
    for (char flag : keep) {
        kept += flag != 0 ? 1 : 0;
    }
    if (kept < 1) {
        return false;
    }

    locked_.clear();
    passport_ = VisualScalePassport{};
    passport_.flightId = flightId_;
    passport_.referenceSequence = frames_.front().sequence;
    passport_.referenceTimestampUs = frames_.front().timestampUs;
    passport_.normalizationVersion = 1;
    passport_.residualSigmaPx = sigma;
    for (int point = 0; point < pointCount; ++point) {
        if (keep[static_cast<size_t>(point)] == 0) {
            continue;
        }
        LockedPoint locked;
        locked.id = candidates[static_cast<size_t>(point)].id;
        locked.xRef = candidates[static_cast<size_t>(point)].xRef;
        locked.yRef = candidates[static_cast<size_t>(point)].yRef;
        locked.k = k[static_cast<size_t>(point)];
        locked_.push_back(locked);
        passport_.pointIds.push_back(locked.id);
        passport_.sensitivity.push_back(locked.k);
    }
    sigmaPx_ = sigma;
    scaleLocked_ = !locked_.empty();
    return scaleLocked_;
}

bool VisualVerticalChannel::admitAgreedPoints(double heightPx) {
    if (!scaleLocked_ || std::fabs(heightPx) < kMotionThresholdPx || frames_.size() < 2) {
        return false;
    }
    // Heights of the speed window's frames by the points locked so far, beyond the motion
    // threshold and on the same side as the current height.
    struct WindowHeight {
        const StoredFrame* frame = nullptr;
        double h = 0.0;
    };
    std::vector<WindowHeight> window;
    const uint64_t latest = frames_.back().timestampUs;
    for (int index = static_cast<int>(frames_.size()) - 1; index >= 1; --index) {
        const StoredFrame& frame = frames_[static_cast<size_t>(index)];
        if (latest > frame.timestampUs && latest - frame.timestampUs > kSpeedWindowUs) {
            break;
        }
        double hNum = 0.0;
        double hDen = 0.0;
        for (const LockedPoint& point : locked_) {
            const TrackedPoint* tracked = findPoint(frame, point.id);
            if (tracked == nullptr) {
                continue;
            }
            const double d = static_cast<double>(tracked->y) - point.yRef;
            const double w = trackWeight(tracked->trackError);
            hNum += w * point.k * d;
            hDen += w * point.k * point.k;
        }
        if (hDen <= 1.0e-12) {
            continue;
        }
        const double h = hNum / hDen;
        if (std::fabs(h) < kMotionThresholdPx || (h > 0.0) != (heightPx > 0.0)) {
            continue;
        }
        window.push_back({ &frame, h });
    }
    if (window.size() < 2) {
        return false;
    }

    bool grew = false;
    const size_t lockedBefore = locked_.size();
    for (const TrackedPoint& ref : frames_.front().points) {
        bool already = false;
        for (size_t index = 0; index < lockedBefore; ++index) {
            if (locked_[index].id == ref.id) {
                already = true;
                break;
            }
        }
        if (already) {
            continue;
        }
        std::vector<double> ratios;
        for (const WindowHeight& item : window) {
            const TrackedPoint* sample = findPoint(*item.frame, ref.id);
            if (sample == nullptr) {
                continue;
            }
            ratios.push_back((static_cast<double>(sample->y) - static_cast<double>(ref.y)) / item.h);
        }
        if (ratios.size() < 2) {
            continue;
        }
        const double kEst = medianOf(ratios);
        if (kEst <= 0.0) {
            continue;
        }
        double energy = 0.0;
        for (double ratio : ratios) {
            energy += (ratio - kEst) * (ratio - kEst);
        }
        const double relativeRms = std::sqrt(energy / static_cast<double>(ratios.size()));
        if (relativeRms > 0.25) {
            continue;
        }
        LockedPoint locked;
        locked.id = ref.id;
        locked.xRef = ref.x;
        locked.yRef = ref.y;
        locked.k = kEst;
        locked_.push_back(locked);
        passport_.pointIds.push_back(locked.id);
        passport_.sensitivity.push_back(locked.k);
        grew = true;
    }
    return grew;
}

void VisualVerticalChannel::buildReport() {
    const StoredFrame& frame = frames_.back();
    VisualChannelReport report;
    report.flightId = flightId_;
    report.sequence = frame.sequence;
    report.measurementTimestampUs = frame.timestampUs;
    report.throttle = frame.throttle;
    report.referenceSequence = frames_.front().sequence;
    report.referenceTimestampUs = frames_.front().timestampUs;
    report.normalizationVersion = scaleLocked_ ? passport_.normalizationVersion : 0;

    std::vector<double> trackErrors;
    trackErrors.reserve(frame.points.size());
    for (const TrackedPoint& point : frame.points) {
        trackErrors.push_back(static_cast<double>(point.trackError));
    }
    report.trackingErrorMedian = medianOf(trackErrors);
    report.trackingErrorP95 = percentile95(trackErrors);

    if (!scaleLocked_) {
        report.heightReason = VisualInvalidReason::ScaleUnlocked;
        report.speedReason = VisualInvalidReason::ScaleUnlocked;
        report.lowInformation = true;
        latest_ = report;
        return;
    }

    struct Used {
        double d = 0.0;
        double dx = 0.0;
        double k = 0.0;
        double w = 1.0;
    };
    std::vector<Used> used;
    used.reserve(locked_.size());
    for (const LockedPoint& point : locked_) {
        const TrackedPoint* sample = findPoint(frame, point.id);
        if (sample == nullptr) {
            continue;
        }
        Used item;
        item.d = static_cast<double>(sample->y) - point.yRef;
        item.dx = static_cast<double>(sample->x) - point.xRef;
        item.k = point.k;
        item.w = trackWeight(sample->trackError);
        used.push_back(item);
    }
    report.heightPointsUsed = static_cast<uint32_t>(used.size());
    report.lowInformation = used.size() <= 1;

    if (used.empty()) {
        report.heightReason = VisualInvalidReason::TooFewPoints;
        report.speedReason = VisualInvalidReason::TooFewPoints;
        latest_ = report;
        return;
    }

    double num = 0.0;
    double den = 0.0;
    for (const Used& item : used) {
        num += item.w * item.k * item.d;
        den += item.w * item.k * item.k;
    }
    report.heightValid = den > 1.0e-12;
    report.visualHeightPx = report.heightValid ? num / den : 0.0;
    report.heightReason = report.heightValid ? VisualInvalidReason::None : VisualInvalidReason::TooFewPoints;
    if (report.heightValid && admitAgreedPoints(report.visualHeightPx)) {
        used.clear();
        for (const LockedPoint& point : locked_) {
            const TrackedPoint* sample = findPoint(frame, point.id);
            if (sample == nullptr) {
                continue;
            }
            Used item;
            item.d = static_cast<double>(sample->y) - point.yRef;
            item.dx = static_cast<double>(sample->x) - point.xRef;
            item.k = point.k;
            item.w = trackWeight(sample->trackError);
            used.push_back(item);
        }
        report.heightPointsUsed = static_cast<uint32_t>(used.size());
        num = 0.0;
        den = 0.0;
        for (const Used& item : used) {
            num += item.w * item.k * item.d;
            den += item.w * item.k * item.k;
        }
        report.heightValid = den > 1.0e-12;
        report.visualHeightPx = report.heightValid ? num / den : 0.0;
    }

    double residualEnergy = 0.0;
    double residualWeight = 0.0;
    std::vector<double> absDx;
    std::vector<double> absDy;
    absDx.reserve(used.size());
    absDy.reserve(used.size());
    for (const Used& item : used) {
        const double r = item.d - item.k * report.visualHeightPx;
        residualEnergy += item.w * r * r;
        residualWeight += item.w;
        absDx.push_back(std::fabs(item.dx));
        absDy.push_back(std::fabs(item.d));
    }
    report.agreementResidualRms = residualWeight > 0.0 ? std::sqrt(residualEnergy / residualWeight) : 0.0;
    const double gate = std::max(sigmaPx_, 0.25);
    const double medianAbsDx = medianOf(std::move(absDx));
    const double medianAbsDy = medianOf(std::move(absDy));
    report.rotationOrExtraneousMotion = medianAbsDx >= medianAbsDy && medianAbsDx > gate;

    std::vector<int> window;
    window.push_back(static_cast<int>(frames_.size()) - 1);
    VisualInvalidReason stopReason = VisualInvalidReason::TooFewFrames;
    for (int index = static_cast<int>(frames_.size()) - 2; index >= 0; --index) {
        const uint64_t earlier = frames_[static_cast<size_t>(index)].timestampUs;
        const uint64_t later = frames_[static_cast<size_t>(index + 1)].timestampUs;
        if (later <= earlier) {
            stopReason = VisualInvalidReason::NonPositiveDt;
            break;
        }
        const double dt = static_cast<double>(later - earlier);
        if (dt > static_cast<double>(kSpeedWindowUs)) {
            stopReason = VisualInvalidReason::TimeGap;
            break;
        }
        if (frames_.back().timestampUs - earlier > kSpeedWindowUs) {
            break;
        }
        window.push_back(index);
    }
    std::reverse(window.begin(), window.end());

    std::vector<int> chosen;
    std::vector<const LockedPoint*> common;
    for (size_t begin = 0; begin < window.size(); ++begin) {
        if (window.size() - begin < 2) {
            break;
        }
        std::vector<const LockedPoint*> shared;
        for (const LockedPoint& point : locked_) {
            bool present = true;
            for (size_t slot = begin; slot < window.size(); ++slot) {
                if (findPoint(frames_[static_cast<size_t>(window[slot])], point.id) == nullptr) {
                    present = false;
                    break;
                }
            }
            if (present) {
                shared.push_back(&point);
            }
        }
        if (!shared.empty()) {
            chosen.assign(window.begin() + static_cast<std::ptrdiff_t>(begin), window.end());
            common = std::move(shared);
            break;
        }
    }

    if (chosen.size() < 2 || common.empty()) {
        report.speedReason = chosen.size() < 2 && window.size() < 2
            ? stopReason
            : (common.empty() && window.size() >= 2
                ? VisualInvalidReason::TooFewPoints
                : VisualInvalidReason::TooFewFrames);
        report.speedFramesUsed = static_cast<uint32_t>(chosen.size());
        report.speedPointsUsed = static_cast<uint32_t>(common.size());
    } else {
        std::vector<double> windowHeight(chosen.size(), 0.0);
        std::vector<double> windowQuality(chosen.size(), 1.0);
        for (size_t slot = 0; slot < chosen.size(); ++slot) {
            const StoredFrame& sampleFrame = frames_[static_cast<size_t>(chosen[slot])];
            double hNum = 0.0;
            double hDen = 0.0;
            for (size_t index = 0; index < common.size(); ++index) {
                const LockedPoint* point = common[index];
                const TrackedPoint* sample = findPoint(sampleFrame, point->id);
                const double d = static_cast<double>(sample->y) - point->yRef;
                const double w = trackWeight(sample->trackError);
                hNum += w * point->k * d;
                hDen += w * point->k * point->k;
            }
            const double h = hDen > 1.0e-12 ? hNum / hDen : 0.0;
            windowHeight[slot] = h;
            double energy = 0.0;
            double weightSum = 0.0;
            for (size_t index = 0; index < common.size(); ++index) {
                const LockedPoint* point = common[index];
                const TrackedPoint* sample = findPoint(sampleFrame, point->id);
                const double d = static_cast<double>(sample->y) - point->yRef;
                const double w = trackWeight(sample->trackError);
                const double r = d - point->k * h;
                energy += w * r * r;
                weightSum += w;
            }
            const double rms = weightSum > 0.0 ? std::sqrt(energy / weightSum) : 0.0;
            const double motion = std::max(std::fabs(h), kMotionThresholdPx);
            windowQuality[slot] = 1.0 / (1.0 + rms / motion);
        }

        const double t0 = static_cast<double>(frames_[static_cast<size_t>(chosen.front())].timestampUs);
        double sumQ = 0.0;
        double sumQt = 0.0;
        double sumQt2 = 0.0;
        double sumQh = 0.0;
        double sumQht = 0.0;
        for (size_t slot = 0; slot < chosen.size(); ++slot) {
            const double tauSec = (static_cast<double>(frames_[static_cast<size_t>(chosen[slot])].timestampUs) - t0) / 1.0e6;
            const double q = windowQuality[slot];
            const double h = windowHeight[slot];
            sumQ += q;
            sumQt += q * tauSec;
            sumQt2 += q * tauSec * tauSec;
            sumQh += q * h;
            sumQht += q * h * tauSec;
        }
        const double det = sumQ * sumQt2 - sumQt * sumQt;
        if (std::fabs(det) < 1.0e-18) {
            report.speedReason = VisualInvalidReason::NonPositiveDt;
        } else {
            const double slope = (sumQ * sumQht - sumQt * sumQh) / det;
            double fitEnergy = 0.0;
            for (size_t slot = 0; slot < chosen.size(); ++slot) {
                const double tauSec = (static_cast<double>(frames_[static_cast<size_t>(chosen[slot])].timestampUs) - t0) / 1.0e6;
                const double intercept = (sumQh * sumQt2 - sumQt * sumQht) / det;
                const double predicted = intercept + slope * tauSec;
                const double r = windowHeight[slot] - predicted;
                fitEnergy += windowQuality[slot] * r * r;
            }
            report.speedValid = true;
            report.speedReason = VisualInvalidReason::None;
            report.visualVerticalSpeedPxPerSecond = slope;
            report.speedFitResidualRms = sumQ > 0.0 ? std::sqrt(fitEnergy / sumQ) : 0.0;
            report.speedFramesUsed = static_cast<uint32_t>(chosen.size());
            report.speedPointsUsed = static_cast<uint32_t>(common.size());
            report.windowStartUs = frames_[static_cast<size_t>(chosen.front())].timestampUs;
            report.windowEndUs = frames_[static_cast<size_t>(chosen.back())].timestampUs;
            report.windowDurationSeconds = static_cast<double>(report.windowEndUs - report.windowStartUs) / 1.0e6;
            const double heightChange = std::fabs(slope) * report.windowDurationSeconds;
            report.zeroMotion = heightChange <= std::max(report.speedFitResidualRms, sigmaPx_);
            if (chosen.size() <= 2) {
                report.lowInformation = true;
            }
        }
    }

    const double heightScale = std::max(std::fabs(report.visualHeightPx), kMotionThresholdPx);
    const double speedScale = std::max(
        std::fabs(report.visualVerticalSpeedPxPerSecond) * std::max(report.windowDurationSeconds, 1.0e-6),
        kMotionThresholdPx);
    const double trackingFactor = 1.0 / (1.0 + report.trackingErrorMedian);
    const double agreementFactor = 1.0 / (1.0 + report.agreementResidualRms / heightScale);
    const double speedFactor = report.speedValid
        ? 1.0 / (1.0 + report.speedFitResidualRms / speedScale)
        : 1.0;
    const double pointSupport = report.heightPointsUsed > 0 ? 1.0 : 0.0;
    const double frameSupport = !report.speedValid || report.speedFramesUsed >= 2 ? 1.0 : 0.0;
    report.quality = report.heightValid ? trackingFactor * agreementFactor * speedFactor * pointSupport * frameSupport : 0.0;
    latest_ = report;
}

std::string VisualVerticalChannel::reportJson() const {
    const VisualChannelReport& report = latest_;
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(6);
    out << "{";
    out << "\"flightId\": " << report.flightId;
    out << ", \"sequence\": " << report.sequence;
    out << ", \"measurementTimestampUs\": " << report.measurementTimestampUs;
    out << ", \"referenceSequence\": " << report.referenceSequence;
    out << ", \"referenceTimestampUs\": " << report.referenceTimestampUs;
    out << ", \"normalizationVersion\": " << report.normalizationVersion;
    out << ", \"throttle\": " << report.throttle;
    out << ", \"visualHeightPx\": ";
    if (report.heightValid) {
        writeDouble(out, report.visualHeightPx);
    } else {
        out << "null";
    }
    out << ", \"heightValid\": " << (report.heightValid ? "true" : "false");
    out << ", \"heightReason\": \"" << reasonToken(report.heightReason) << "\"";
    out << ", \"heightPointsUsed\": " << report.heightPointsUsed;
    out << ", \"visualVerticalSpeedPxPerSecond\": ";
    if (report.speedValid) {
        writeDouble(out, report.visualVerticalSpeedPxPerSecond);
    } else {
        out << "null";
    }
    out << ", \"speedValid\": " << (report.speedValid ? "true" : "false");
    out << ", \"speedReason\": \"" << reasonToken(report.speedReason) << "\"";
    out << ", \"zeroMotion\": " << (report.zeroMotion ? "true" : "false");
    out << ", \"speedFramesUsed\": " << report.speedFramesUsed;
    out << ", \"speedPointsUsed\": " << report.speedPointsUsed;
    out << ", \"windowStartUs\": " << report.windowStartUs;
    out << ", \"windowEndUs\": " << report.windowEndUs;
    out << ", \"windowDurationSeconds\": ";
    writeDouble(out, report.windowDurationSeconds);
    out << ", \"trackingErrorMedian\": ";
    writeDouble(out, report.trackingErrorMedian);
    out << ", \"trackingErrorP95\": ";
    writeDouble(out, report.trackingErrorP95);
    out << ", \"agreementResidualRms\": ";
    if (report.heightValid) {
        writeDouble(out, report.agreementResidualRms);
    } else {
        out << "null";
    }
    out << ", \"speedFitResidualRms\": ";
    if (report.speedValid) {
        writeDouble(out, report.speedFitResidualRms);
    } else {
        out << "null";
    }
    out << ", \"quality\": ";
    writeDouble(out, report.quality);
    out << ", \"limitations\": [";
    bool wroteLimit = false;
    if (report.rotationOrExtraneousMotion) {
        out << "\"rotation_or_extraneous_motion\"";
        wroteLimit = true;
    }
    if (report.lowInformation) {
        if (wroteLimit) {
            out << ", ";
        }
        out << "\"low_information\"";
    }
    out << "]}";
    return out.str();
}

std::string VisualVerticalChannel::passportJson() const {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(6);
    out << "{\n";
    out << "  \"flightId\": " << passport_.flightId << ",\n";
    out << "  \"referenceSequence\": " << passport_.referenceSequence << ",\n";
    out << "  \"referenceTimestampUs\": " << passport_.referenceTimestampUs << ",\n";
    out << "  \"normalizationVersion\": " << passport_.normalizationVersion << ",\n";
    out << "  \"residualSigmaPx\": ";
    writeDouble(out, passport_.residualSigmaPx);
    out << ",\n";
    out << "  \"basis\": {\n";
    out << "    \"speedWindowUs\": " << kSpeedWindowUs << ",\n";
    out << "    \"motionThresholdPx\": " << kMotionThresholdPx << "\n";
    out << "  },\n";
    out << "  \"sign\": \"image y down is positive visual height\",\n";
    out << "  \"rejection\": \"lock when a track moves down by motionThresholdPx; keep k > 0; speed is the step between adjacent frames over speedWindowUs; huber irls\",\n";
    out << "  \"gap\": \"adjacent dt <= 0, or dt > speedWindowUs\",\n";
    out << "  \"qualityRule\": \"residuals are taken relative to |h| and to the speed-window height change; a non-empty group and a frame pair are full support\",\n";
    out << "  \"points\": [\n";
    for (size_t index = 0; index < passport_.pointIds.size(); ++index) {
        if (index != 0) {
            out << ",\n";
        }
        out << "    {\"id\": " << passport_.pointIds[index] << ", \"k\": ";
        writeDouble(out, passport_.sensitivity[index]);
        out << "}";
    }
    out << "\n  ]\n";
    out << "}\n";
    return out.str();
}
