#include "estimate/PointShift.hpp"

#include "estimate/PerceptionParams.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace {

struct StepSample {
    float dx = 0.0f;
    float dy = 0.0f;
    int dX = 0;
    int dY = 0;
    float placeX = 0.0f;
    float placeY = 0.0f;
};

float medianOf(std::vector<float>& values) {
    const size_t count = values.size();
    const size_t mid = count / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(mid), values.end());
    if ((count % 2) == 1) {
        return values[mid];
    }
    const float upper = values[mid];
    std::nth_element(
        values.begin(),
        values.begin() + static_cast<std::ptrdiff_t>(mid - 1),
        values.begin() + static_cast<std::ptrdiff_t>(mid));
    return 0.5f * (values[mid - 1] + upper);
}

PointShift finishShift(std::vector<StepSample>& samples, uint32_t matrixWidth, uint32_t matrixHeight) {
    PointShift shift;
    if (samples.empty()) {
        return shift;
    }

    std::vector<float> stepDx;
    std::vector<float> stepDy;
    stepDx.reserve(samples.size());
    stepDy.reserve(samples.size());
    uint32_t rightCount = 0;
    uint32_t leftCount = 0;
    uint32_t downCount = 0;
    uint32_t upCount = 0;
    uint32_t leftGoingLeft = 0;
    uint32_t leftGoingRight = 0;
    uint32_t rightGoingLeft = 0;
    uint32_t rightGoingRight = 0;
    uint32_t lowerGoingDown = 0;
    uint32_t lowerGoingUp = 0;
    uint32_t upperGoingDown = 0;
    uint32_t upperGoingUp = 0;
    const float halfX = static_cast<float>(matrixWidth) * 0.5f;
    const float halfY = static_cast<float>(matrixHeight) * 0.5f;

    for (const StepSample& sample : samples) {
        stepDx.push_back(sample.dx);
        stepDy.push_back(sample.dy);
        if (sample.dX >= kMinIntegerDx) {
            ++rightCount;
        } else if (sample.dX <= -kMinIntegerDx) {
            ++leftCount;
        }
        if (sample.dY >= kMinIntegerDy) {
            ++downCount;
        } else if (sample.dY <= -kMinIntegerDy) {
            ++upCount;
        }
        if (matrixWidth > 0 && sample.placeX < halfX) {
            if (sample.dX >= kMinIntegerDx) {
                ++leftGoingRight;
            } else if (sample.dX <= -kMinIntegerDx) {
                ++leftGoingLeft;
            }
        } else if (matrixWidth > 0) {
            if (sample.dX >= kMinIntegerDx) {
                ++rightGoingRight;
            } else if (sample.dX <= -kMinIntegerDx) {
                ++rightGoingLeft;
            }
        }
        if (matrixHeight > 0 && sample.placeY >= halfY) {
            if (sample.dY >= kMinIntegerDy) {
                ++lowerGoingDown;
            } else if (sample.dY <= -kMinIntegerDy) {
                ++lowerGoingUp;
            }
        } else if (matrixHeight > 0) {
            if (sample.dY >= kMinIntegerDy) {
                ++upperGoingDown;
            } else if (sample.dY <= -kMinIntegerDy) {
                ++upperGoingUp;
            }
        }
    }

    shift.valid = true;
    shift.matched = static_cast<uint32_t>(samples.size());
    shift.medianDx = medianOf(stepDx);
    shift.medianDy = medianOf(stepDy);

    // Image Y grows downward: feature points moving down => camera/drone climbing.
    shift.climbing = shift.matched >= kMinMatchedPoints &&
        shift.medianDy >= kClimbMedianDyPx &&
        downCount >= kMinConfirmPoints &&
        downCount > upCount;
    shift.descending = shift.matched >= kMinMatchedPoints &&
        shift.medianDy <= -kClimbMedianDyPx &&
        upCount >= kMinConfirmPoints &&
        upCount > downCount;

    const bool verticalForward = lowerGoingDown >= kMinConfirmPoints && upperGoingUp >= kMinConfirmPoints;
    const bool verticalBackward = lowerGoingUp >= kMinConfirmPoints && upperGoingDown >= kMinConfirmPoints;
    const bool horizontalForward = leftGoingLeft >= kMinConfirmPoints && rightGoingRight >= kMinConfirmPoints;
    const bool horizontalBackward = leftGoingRight >= kMinConfirmPoints && rightGoingLeft >= kMinConfirmPoints;
    const uint32_t forwardVotes =
        (verticalForward ? std::min(lowerGoingDown, upperGoingUp) : 0u) +
        (horizontalForward ? std::min(leftGoingLeft, rightGoingRight) : 0u);
    const uint32_t backwardVotes =
        (verticalBackward ? std::min(lowerGoingUp, upperGoingDown) : 0u) +
        (horizontalBackward ? std::min(leftGoingRight, rightGoingLeft) : 0u);

    shift.driftingRight = rightCount >= kMinConfirmPoints && leftCount == 0;
    shift.driftingLeft = leftCount >= kMinConfirmPoints && rightCount == 0;
    shift.forward = forwardVotes > backwardVotes;
    shift.backward = backwardVotes > forwardVotes;
    shift.still = shift.matched >= kMinMatchedPoints &&
        std::fabs(shift.medianDx) <= kStillSpeedPx &&
        std::fabs(shift.medianDy) <= kStillSpeedPx &&
        !shift.climbing &&
        !shift.descending;
    return shift;
}

StepSample sampleBetween(const TrackedPoint& from, const TrackedPoint& to, float placeX, float placeY) {
    StepSample sample;
    sample.dx = to.x - from.x;
    sample.dy = to.y - from.y;
    sample.dX = static_cast<int>(to.x) - static_cast<int>(from.x);
    sample.dY = static_cast<int>(to.y) - static_cast<int>(from.y);
    sample.placeX = placeX;
    sample.placeY = placeY;
    return sample;
}

// Correspondence is the track id assigned by vision. A point with id 0 has no identity.
std::vector<StepSample> matchByTrackId(
    const std::vector<TrackedPoint>& from,
    const std::vector<TrackedPoint>& to) {
    std::vector<StepSample> samples;
    if (from.empty() || to.empty()) {
        return samples;
    }

    std::unordered_map<TrackId, size_t> toById;
    toById.reserve(to.size() * 2);
    for (size_t toIndex = 0; toIndex < to.size(); ++toIndex) {
        if (to[toIndex].id == 0) {
            continue;
        }
        toById.emplace(to[toIndex].id, toIndex);
    }

    samples.reserve(std::min(from.size(), to.size()));
    for (const TrackedPoint& a : from) {
        if (a.id == 0) {
            continue;
        }
        const auto found = toById.find(a.id);
        if (found == toById.end()) {
            continue;
        }
        samples.push_back(sampleBetween(a, to[found->second], a.x, a.y));
    }
    return samples;
}

} // namespace

PointShift measureShift(
    const std::vector<TrackedPoint>& from,
    const std::vector<TrackedPoint>& to,
    uint32_t matrixWidth,
    uint32_t matrixHeight) {
    std::vector<StepSample> samples = matchByTrackId(from, to);
    return finishShift(samples, matrixWidth, matrixHeight);
}
