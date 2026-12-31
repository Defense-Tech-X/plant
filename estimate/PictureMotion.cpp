#include "estimate/PictureMotion.hpp"

#include "estimate/SymmetricSystem.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <unordered_map>

namespace {

inline constexpr size_t kChannels = kMotionChannels.size();
// Errors up to this are the noise of the points; beyond it a point counts less and less.
inline constexpr double kTrustedErrorPx = 0.3;
inline constexpr int kMaxIterations = 20;
// The search ends when no channel moves farther than this in a step, px or degrees.
inline constexpr double kSettledStep = 1.0e-4;
inline constexpr double kDifferenceStep = 1.0e-3;
// Weight of the expected heading, 1/degree^2: it leaves the points a correction
// with a time constant of one to four seconds, the faster the more far points there are.
inline constexpr double kHeadingTrust = 5.0e5;
inline constexpr double kRadian = std::numbers::pi / 180.0;

struct Sighting {
    const ScenePoint* point = nullptr;
    PicturePlace seen;
};

std::vector<Sighting> sightingsOf(const Scene& scene, const std::vector<TrackedPoint>& cloud) {
    std::unordered_map<TrackId, const TrackedPoint*> seen;
    seen.reserve(cloud.size());
    for (const TrackedPoint& point : cloud) {
        seen.emplace(point.id, &point);
    }
    std::vector<Sighting> sightings;
    sightings.reserve(scene.points.size());
    for (const ScenePoint& point : scene.points) {
        if (const auto found = seen.find(point.id); found != seen.end()) {
            sightings.push_back({ &point, { found->second->x - scene.center.x, found->second->y - scene.center.y } });
        }
    }
    return sightings;
}

double trustIn(double errorPx) {
    return errorPx <= kTrustedErrorPx ? 1.0 : kTrustedErrorPx / errorPx;
}

// Weighted normal equations of a step from the present motion.
struct Normal {
    std::array<std::array<double, kChannels + 1>, kChannels> rows{};
    double energy = 0.0;
    double weights = 0.0;

    void add(const std::array<double, kChannels>& perUnit, double error, double weight) {
        for (size_t row = 0; row < kChannels; ++row) {
            for (size_t column = 0; column < kChannels; ++column) {
                rows[row][column] += weight * perUnit[row] * perUnit[column];
            }
            rows[row][kChannels] += weight * perUnit[row] * error;
        }
        energy += weight * error * error;
        weights += weight;
    }
};

Normal normalAt(
    const std::vector<Sighting>& sightings, const MotionValues& origin, const MotionValues& motion, const MotionValues& before) {
    const CameraPose pose(motion, origin);
    std::vector<CameraPose> nudged;
    nudged.reserve(kChannels);
    for (size_t index = 0; index < kChannels; ++index) {
        MotionValues moved = motion;
        moved[index] += kDifferenceStep;
        nudged.emplace_back(moved, origin);
    }
    Normal normal;
    for (const Sighting& sighting : sightings) {
        const PicturePlace expected = pose.see(sighting.point->ray, sighting.point->inverseDepth);
        std::array<double, kChannels> across{};
        std::array<double, kChannels> down{};
        for (size_t index = 0; index < kChannels; ++index) {
            const PicturePlace place = nudged[index].see(sighting.point->ray, sighting.point->inverseDepth);
            across[index] = (place.x - expected.x) / kDifferenceStep;
            down[index] = (place.y - expected.y) / kDifferenceStep;
        }
        const double errorX = sighting.seen.x - expected.x;
        const double errorY = sighting.seen.y - expected.y;
        const double weight = sighting.point->noise.trust() * trustIn(std::hypot(errorX, errorY));
        normal.add(across, errorX, weight);
        normal.add(down, errorY, weight);
    }
    constexpr size_t yaw = static_cast<size_t>(MotionChannel::Yaw);
    normal.rows[yaw][yaw] += kHeadingTrust;
    normal.rows[yaw][kChannels] += kHeadingTrust * (headingAfter(before, motion) - motion[yaw]);
    return normal;
}

// The step to the least error and the variances of the values there. False when the points do not tell
// the channels apart.
bool solve(const Normal& normal, MotionValues& step, MotionValues& variance) {
    std::vector<double> factor(kChannels * kChannels);
    std::vector<double> right(kChannels);
    for (size_t row = 0; row < kChannels; ++row) {
        for (size_t column = 0; column < kChannels; ++column) {
            factor[row * kChannels + column] = normal.rows[row][column];
        }
        right[row] = normal.rows[row][kChannels];
    }
    if (!factorSymmetric(factor, kChannels)) {
        return false;
    }
    solveLower(factor, kChannels, right, 1);
    solveUpper(factor, kChannels, right);
    for (size_t channel = 0; channel < kChannels; ++channel) {
        step[channel] = right[channel];
        variance[channel] = inverseAt(factor, kChannels, channel);
    }
    return true;
}

} // namespace

double headingAfter(const MotionValues& before, const MotionValues& now) {
    const double roll = (valueOf(before, MotionChannel::Roll) + valueOf(now, MotionChannel::Roll)) / 2.0;
    const double noseUp = valueOf(before, MotionChannel::Pitch) - valueOf(now, MotionChannel::Pitch);
    return valueOf(before, MotionChannel::Yaw) + std::sin(roll * kRadian) * noseUp;
}

PictureMotion solveMotion(const Scene& scene, const std::vector<TrackedPoint>& cloud, const MotionValues& before) {
    PictureMotion motion;
    motion.values = before;
    const std::vector<Sighting> sightings = sightingsOf(scene, cloud);
    motion.pointsUsed = static_cast<uint32_t>(sightings.size());
    if (motion.pointsUsed < kMinScenePoints) {
        return motion;
    }
    for (int iteration = 0; iteration < kMaxIterations; ++iteration) {
        const Normal normal = normalAt(sightings, scene.origin, motion.values, before);
        MotionValues step{};
        motion.residualPx = std::sqrt(normal.energy / normal.weights);
        if (!solve(normal, step, motion.variance)) {
            return motion;
        }
        double farthest = 0.0;
        for (size_t index = 0; index < kChannels; ++index) {
            motion.values[index] += step[index];
            farthest = std::max(farthest, std::fabs(step[index]));
        }
        if (!std::isfinite(farthest)) {
            motion.values = before;
            return motion;
        }
        if (farthest < kSettledStep) {
            break;
        }
    }
    motion.valid = true;
    return motion;
}

void learnNoise(Scene& scene, const std::vector<TrackedPoint>& cloud, const PictureMotion& motion, double seconds) {
    const CameraPose pose(motion.values, scene.origin);
    std::unordered_map<TrackId, ScenePoint*> known;
    known.reserve(scene.points.size());
    for (ScenePoint& point : scene.points) {
        known.emplace(point.id, &point);
    }
    for (const TrackedPoint& seen : cloud) {
        if (const auto found = known.find(seen.id); found != known.end()) {
            const PicturePlace expected = pose.see(found->second->ray, found->second->inverseDepth);
            found->second->noise.add(
                std::hypot(seen.x - scene.center.x - expected.x, seen.y - scene.center.y - expected.y), seconds);
        }
    }
}
